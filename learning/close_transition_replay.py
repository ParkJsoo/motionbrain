"""저장된 V2 촬영 하나의 마지막 접근 판단 또는 단독 닫기 제출 직전을 원본에서 재판독한다."""
from collections import Counter
from pathlib import Path

from learning.action_execution import SEQUENCE_V2
from learning.action_journal import journal_snapshot
from learning.approach_feedback import replay_feedback
from learning.artifacts import _decode_json
from learning.close_goal import CORRECTABLE, approach_menu, projection_blocker, select_after_approach
from learning.close_transition import evaluate_window
from learning.close_transition_evidence import verify_outputs
from learning.dual_view_capture import load_policy, verified
from learning.dual_view_policy import Catalog, settled_after_off
from learning.perception_replay import images, key, read, require
from learning.pick_approach_audit import policy_digest
from learning.table_cycle_audit import _frames
from learning.table_grip import CLOSE, TableGripPolicy
from learning.sequence_approach import SequenceApproachPolicy
from learning.side_visibility import compare_visibility, visibility_sample, visibility_start
from learning.visual_servo import VisualServo


def _window(rows, actions, closing):
    # 접근은 끝 두 판단만 사용한다. 마지막 보류를 건너뛰어 과거의 좋은 창을 찾지 않는다.
    if not actions:
        return rows[-2:], rows[-1]['decidedAt'], None
    last = actions[-1]
    if closing:
        require(len(actions) == 1 and last['actionLabel'] == CLOSE, 'single_close_required')
        selected = [r for r in rows if list(key(r)) in last['admissionPairs']]
        require(len(selected) == 2 and [list(key(r)) for r in selected] == last['admissionPairs']
                and key(selected[1]['previousPair']) == key(selected[0])
                and all(r['candidateVerifiedOffAt'] == last['offConfirmedAt'] for r in selected),
                'close_admission_changed')
        return selected, last['action']['startHostBounds']['earliest'], None
    require(all(a['actionLabel'] != CLOSE and a['action']['record']['state'] == 'completed'
                and not a.get('cancelAttempted') for a in actions), 'approach_not_completed')
    off = last['action']['outputOffHostBounds']['latest']
    require(all(r['candidateVerifiedOffAt'] > off for r in rows[-2:]), 'missing_final_off_pair')
    return rows[-2:], rows[-1]['decidedAt'], settled_after_off(off, last['action']['request']['motor'])


def _capture(folder, journal, before, after, *, expected=None, policy_loader=None):
    def raw(name):
        return verified(folder/name, expected[name]) if expected is not None else (folder/name).read_bytes()

    plan = _decode_json(raw('plan.json'))
    require(plan['controllerProfile'] == SEQUENCE_V2 and not any(
        k in plan for k in ('phase1M3Pilot', 'm3Agreement', 'lateralOnlyTrial')), 'unsupported_profile')
    policy = (load_policy if policy_loader is None else policy_loader)(plan)
    closing = type(policy) is TableGripPolicy and policy.label == CLOSE
    require(closing or type(policy) in (SequenceApproachPolicy, VisualServo), 'unsupported_policy')
    rows = [_decode_json(line) for line in raw('decisions.jsonl').splitlines()]
    require(len(rows) >= 2, 'insufficient_observations')
    _frames(rows, folder.name, plan['gripperBootId'])
    log = folder/'actions.jsonl'
    actions = []
    if log.exists():
        require(all(p is not None for p in (journal, before, after)), 'execution_evidence_required')
        actions = [_decode_json(line) for line in raw('actions.jsonl').splitlines()]
        require(actions, 'execution_evidence_required')
        snapshots = [read(path) if expected is None else _decode_json(verified(path, expected[name]))
                     for name, path in (('before', before), ('after', after))]
        with journal_snapshot(journal) as (records, _, exists):
            require(exists, 'journal_missing')
            verify_outputs(plan, rows, actions, {r['commandId']: r for r in records}, *snapshots)
    else:
        require(all(p is None for p in (journal, before, after)) and
                all(not r.get('activeCommandId') and not r.get('closeCommandId') for r in rows),
                'missing_action_log')
    bindings = {}
    for path in folder.glob('gripper*/capture-*/source-binding.json'):
        binding = read(path)
        frame = binding['record']['frame']['frameId']
        require(frame not in bindings, 'duplicate_binding')
        bindings[frame] = path.parent, binding
    return plan, policy, rows, actions, bindings, closing


def _evaluate(folder, plan, policy, bindings, window, seen):
    frames = [images(folder, plan, bindings, row) for row in window[0]]
    hashes = {h for _, _, pair in frames for h in pair.values()}
    require(seen.isdisjoint(hashes), 'reused_image')
    seen.update(hashes)
    return _assess(plan, policy, window, frames)


def _assess(plan, policy, window, frames):
    selected, decision_at, settled_after = window
    image_pairs = [(side, near) for side, near, _ in frames]
    sources = [hashes for _, _, hashes in frames]
    require(all(sources[0][k] != sources[1][k] for k in ('side', 'near')), 'duplicate_image')
    return evaluate_window(policy, selected, image_pairs, decision_at=decision_at,
                           max_age=plan['maxAge'], max_skew=plan['maxSkew'],
                           dispatch_reserve=plan['minDispatchVisualReserve'], settled_after=settled_after)


def _support_state(projection):
    """단일 영상의 관측 범위만 구분한다. 파지·접촉의 정답으로 쓰지 않는다."""
    side = (projection or {}).get('side', {})
    profile = side.get('profile')
    if not profile:
        return 'unmeasured'
    if side['faceSupported']:
        return 'supported'
    widths = profile['widthPx']
    if max(widths) == 0:
        return 'no_continuous_width'
    return 'narrow' if max(widths) < 3 else 'unverified_face'


def audit_observed_approach(folder, *, plan_sha256, decisions_sha256):
    """일반 접근 관측의 연속 창을 전부 센다. 서로 겹치는 창은 독립 시행이 아니다."""
    folder = Path(folder)
    expected = {'plan.json': plan_sha256, 'decisions.jsonl': decisions_sha256}
    plan, policy, rows, actions, bindings, closing = _capture(folder, None, None, None, expected=expected)
    require(not actions and not closing, 'approach_observation_required')
    previous = images(folder, plan, bindings, rows[0])
    seen = set(previous[2].values())
    blockers = Counter()
    projections = Counter()
    choices = Counter()
    reasons = Counter()
    support, visibility, unavailable = Counter(), Counter(), Counter()
    ready = [r.get('action') == 'hold' and r.get('reason') == 'preclose_ready' for r in rows]
    passed = ready_windows = ready_passed = 0
    for index, row in enumerate(rows[1:], 1):
        current = images(folder, plan, bindings, row)
        # 두 인접 창이 공유하는 한 쌍 외에 앞선 영상의 재사용을 허용하지 않는다.
        require(seen.isdisjoint(current[2].values()), 'reused_image')
        seen.update(current[2].values())
        window = rows[index-1:index+1], row['decidedAt'], None
        report, features = _assess(plan, policy, window, (previous, current))
        comparison = select_after_approach(policy, plan['profiles'], window[0], report, features, {})
        choices[comparison['nextChoice']['action']] += 1
        reasons[comparison['nextChoice']['reason']] += 1
        blockers.update(report['blockers'])
        projection = report['openProjection']
        projections[projection['state']] += 1
        # 인접 창이 공유하는 영상은 한 번 센다. 시간 검사에서 탈락해도 단면 판독 분모에 남긴다.
        first, last = projection['pairs']
        if index == 1:
            support[_support_state(first)] += 1
        support[_support_state(last)] += 1
        if projection['state'] == 'side_unobserved':
            check = compare_visibility(policy, plan['profiles'], window[0], report, features, {})
            report['visibilityComparison'] = check
            visibility[check['reason']] += 1
            if check['reason'] == 'no_nearby_pulse':
                unavailable[check['referenceAdmission']['reason']] += 1
        aligned = report['state'] == 'geometry_only'
        passed += aligned
        if ready[index-1] and ready[index]:
            ready_windows += 1
            ready_passed += aligned
        previous = current
    report['approachComparison'] = comparison
    report.update(source='observation', commandCount=0, terminal=None, approachToCloseVerified=False,
                  physicalSuccess=None, sideSupportPairs=dict(support), visibilityReasonsByWindow=dict(visibility),
                  noNearbyPulseReasons=dict(unavailable),
                  planSha256=plan_sha256, decisionsSha256=decisions_sha256,
                  decisionRows=[len(rows)-1, len(rows)], observationPairs=len(rows),
                  recordedPrecloseHolds=sum(ready), recordedPrecloseWindows=ready_windows,
                  recordedPrecloseGeometryWindows=ready_passed,
                  adjacentWindows=len(rows)-1, geometryOnlyWindows=passed, blockerWindows=dict(blockers),
                  projectionWindows=dict(projections), choiceWindows=dict(choices), choiceReasons=dict(reasons))
    return report


def _references(plan, folder, setup, references, journal, seen, first_row, query_actions, *, visibility=False):
    """한 배치·명령당 한 회차의 마지막 펄스만 사용한다. 지정한 자료 하나라도 불명확하면 중단한다."""
    require(setup and setup.strip() == setup and journal is not None, 'reference_context_required')
    sessions, groups = {folder.name}, set()
    commands = {a['commandId'] for a in query_actions}
    first_frame = int(first_row['nearFrameId'].rsplit(':', 1)[1])
    samples = {}
    for group, path, before, after in references:
        path = Path(path)
        require(group and group.strip() == group and group != setup and path.name not in sessions,
                'reference_not_independent')
        source, policy, rows, actions, bindings, closing = _capture(path, journal, Path(before), Path(after))
        require(not closing and actions and policy_digest(source) == policy_digest(plan), 'reference_policy_mismatch')
        # _frames가 부팅별 연속 증가를 검사한다. 다른 부팅의 단조 시각끼리는 비교하지 않는다.
        require(source['gripperBootId'] == plan['gripperBootId']
                and int(rows[-1]['nearFrameId'].rsplit(':', 1)[1]) < first_frame
                and all(a['commandId'] not in commands for a in actions), 'reference_not_prior')
        if query_actions and source['controllerBootId'] == plan['controllerBootId']:
            require(actions[-1]['action']['record']['ordinal'] < query_actions[0]['action']['record']['ordinal'],
                    'reference_not_prior')
        last = actions[-1]
        label = last['actionLabel']
        require((group, label) not in groups
                and last['action']['request']['motor'] in (2, 3), 'unsupported_reference')
        sessions.add(path.name)
        commands.update(a['commandId'] for a in actions)
        groups.add((group, label))
        # verify_outputs에서 원장, 명령, 연속한 제출 두 쌍과 정지 경계를 확인했다.
        admission = [r for r in rows if list(key(r)) in last['admissionPairs']]
        start = last['action']['startHostBounds']['earliest']
        settled = None
        if len(actions) > 1:
            previous = actions[-2]['action']
            settled = settled_after_off(previous['outputOffHostBounds']['latest'], previous['request']['motor'])
        windows = ((admission, start, settled), _window(rows, actions, False))
        if visibility:
            angle = last['startPoseChecks'][-1]['shoulderDeg']
            require(label in Catalog(source['profiles']).eligible_at(angle), 'invalid_visibility_pose')
            before_report, initial = _evaluate(path, source, policy, bindings, windows[0], seen)
            require(visibility_start(before_report, initial, admission=True)
                    and all(r['action'] == label and r.get('motionDecision', 'continue') == 'continue'
                            and label in approach_menu(source['profiles'], r)
                            for r in admission), 'invalid_visibility_admission')
            end_report, final = _evaluate(path, source, policy, bindings, windows[1], seen)
            # 시각이나 원본 대조 오류는 비교 자체를 중단한다. 정상 판독의 결측은 분모에 남긴다.
            for row in windows[1][0]:
                approach_menu(source['profiles'], row)
                require(row.get('motionDecision', 'continue') == 'continue', 'invalid_visibility_endpoint')
            require(set(end_report['blockers']) <= CORRECTABLE | {
                'approach_not_ready', 'direct_edge_overlap', 'near_clearance', 'jaw_visibility',
                'approach_profile_changed', 'unstable_close_geometry', 'observation_unavailable',
                'direct_geometry_unavailable', 'missing_geometry'}, 'invalid_visibility_endpoint')
            samples.setdefault(label, []).append(visibility_sample(label, initial, end_report, final))
            continue
        pair = []
        for window in windows:
            report, features = _evaluate(path, source, policy, bindings, window, seen)
            require(set(report['blockers']) <= CORRECTABLE | {'approach_not_ready'}
                    and projection_blocker(report['openProjection']) is None, 'invalid_reference_window')
            pair.append(features)
        samples.setdefault(label, []).append(pair)
    return samples


def replay_close_transition(folder, *, journal=None, before=None, after=None, compare_approach=False, feedback=False,
                            setup=None, references=(), reference_journal=None):
    """구동 기록은 동일 부팅의 전후 정지 조회와 읽기 전용 원장을 함께 요구한다."""
    folder = Path(folder)
    plan, policy, rows, actions, bindings, closing = _capture(folder, journal, before, after)
    window = _window(rows, actions, closing)
    selected, seen = window[0], set()
    report, features = _evaluate(folder, plan, policy, bindings, window, seen)
    if feedback:
        require(actions and not closing, 'executed_approach_required')
        data = replay_feedback(folder, plan, policy, rows, actions, bindings)
        for sample in data['samples']:
            # 닫기 판정은 마지막 창을 유지하고, 각 동작의 피드백만 정착 당시의 원본으로 대조한다.
            index = sample['commandIndex']
            endpoint = report
            ids = sample['terminal']['settledPairs']
            if ids:
                pair = [r for r in rows if list(key(r)) in ids]
                action = actions[index-1]['action']
                settled = settled_after_off(action['outputOffHostBounds']['latest'], action['request']['motor'])
                at = sample['terminal']['selectedAt']
                endpoint, _ = _evaluate(folder, plan, policy, bindings, (pair, at, settled), set())
            elif index < len(actions):
                following = actions[index]
                pair = [r for r in rows if list(key(r)) in following['admissionPairs']]
                start = following['action']['startHostBounds']['earliest']
                action = actions[index-1]['action']
                settled = settled_after_off(action['outputOffHostBounds']['latest'], action['request']['motor'])
                endpoint, _ = _evaluate(folder, plan, policy, bindings, (pair, start, settled), set())
            sample['terminal'].update(blockers=endpoint['blockers'], measurements=endpoint['measurements'])
        report['feedback'] = data
    if references or setup is not None or reference_journal is not None:
        require(compare_approach and references and not closing, 'unexpected_references')
    if compare_approach:
        visibility = report.get('openProjection', {}).get('state') == 'side_unobserved'
        samples = _references(plan, folder, setup, references, reference_journal, seen, rows[0], actions,
                              visibility=visibility) if references else {}
        if visibility:
            report['visibilityComparison'] = compare_visibility(policy, plan['profiles'], selected, report,
                                                                 features, samples)
        report['approachComparison'] = select_after_approach(policy, plan['profiles'], selected, report, features,
                                                             {} if visibility else samples)
    # 취소·완료는 사후 사실이다. 사전 형상 판정에 넣거나 다음 명령을 만들지 않는다.
    report.update(source='observation' if not actions else 'close' if closing else 'approach',
                  commandCount=len(actions), terminal=actions[-1]['action']['record']['state'] if actions else None,
                  decisionRows=[rows.index(r)+1 for r in selected],
                  approachToCloseVerified=False)
    return report

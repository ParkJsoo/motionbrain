"""저장된 V2 촬영 하나의 마지막 접근 판단 또는 단독 닫기 제출 직전을 원본에서 재판독한다."""
from pathlib import Path

from learning.action_execution import SEQUENCE_V2
from learning.action_journal import journal_snapshot
from learning.approach_feedback import replay_feedback
from learning.artifacts import _decode_json
from learning.close_goal import CORRECTABLE, compare_goal
from learning.close_transition import evaluate_window
from learning.close_transition_evidence import verify_outputs
from learning.dual_view_capture import load_policy
from learning.perception_replay import images, key, read, require
from learning.pick_approach_audit import policy_digest
from learning.postclose_cycle import M4_SETTLE_SECONDS
from learning.table_cycle_audit import _frames
from learning.table_grip import CLOSE, TableGripPolicy
from learning.sequence_approach import SequenceApproachPolicy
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
    delay = M4_SETTLE_SECONDS if last['action']['request']['motor'] == 4 else .6
    return rows[-2:], rows[-1]['decidedAt'], off + delay


def _capture(folder, journal, before, after):
    plan = read(folder/'plan.json')
    require(plan['controllerProfile'] == SEQUENCE_V2 and not any(
        k in plan for k in ('phase1M3Pilot', 'm3Agreement', 'lateralOnlyTrial')), 'unsupported_profile')
    policy = load_policy(plan)
    closing = type(policy) is TableGripPolicy and policy.label == CLOSE
    require(closing or type(policy) in (SequenceApproachPolicy, VisualServo), 'unsupported_policy')
    rows = [_decode_json(line) for line in (folder/'decisions.jsonl').read_bytes().splitlines()]
    require(len(rows) >= 2, 'insufficient_observations')
    _frames(rows, folder.name, plan['gripperBootId'])
    log = folder/'actions.jsonl'
    actions = []
    if log.exists():
        actions = [_decode_json(line) for line in log.read_bytes().splitlines()]
        require(actions and all(p is not None for p in (journal, before, after)), 'execution_evidence_required')
        with journal_snapshot(journal) as (records, _, exists):
            require(exists, 'journal_missing')
            verify_outputs(plan, rows, actions, {r['commandId']: r for r in records}, read(before), read(after))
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
    selected, decision_at, settled_after = window
    image_pairs, sources = [], []
    for row in selected:
        side, near, hashes = images(folder, plan, bindings, row)
        sources.append(hashes)
        image_pairs.append((side, near))
    require(all(sources[0][k] != sources[1][k] for k in ('side', 'near')), 'duplicate_image')
    hashes = {h for pair in sources for h in pair.values()}
    require(seen.isdisjoint(hashes), 'reused_image')
    seen.update(hashes)
    return evaluate_window(policy, selected, image_pairs, decision_at=decision_at,
                           max_age=plan['maxAge'], max_skew=plan['maxSkew'],
                           dispatch_reserve=plan['minDispatchVisualReserve'], settled_after=settled_after)


def _references(plan, folder, setup, references, journal, seen, first_row, query_actions):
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
            delay = M4_SETTLE_SECONDS if previous['request']['motor'] == 4 else .6
            settled = previous['outputOffHostBounds']['latest'] + delay
        windows = ((admission, start, settled), _window(rows, actions, False))
        pair = []
        for window in windows:
            report, features = _evaluate(path, source, policy, bindings, window, seen)
            require(set(report['blockers']) <= CORRECTABLE | {'approach_not_ready'}, 'invalid_reference_window')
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
            # 중간 펄스는 다음 명령의 제출 두 쌍에서 끝낸다. 촬영 끝까지 건너뛰지 않는다.
            index = sample['commandIndex']
            endpoint = report
            if index < len(actions):
                following = actions[index]
                pair = [r for r in rows if list(key(r)) in following['admissionPairs']]
                start = following['action']['startHostBounds']['earliest']
                settled = actions[index-1]['action']['outputOffHostBounds']['latest'] + .6
                endpoint, _ = _evaluate(folder, plan, policy, bindings, (pair, start, settled), set())
            sample['terminal'].update(blockers=endpoint['blockers'], measurements=endpoint['measurements'])
        report['feedback'] = data
    if references or setup is not None or reference_journal is not None:
        require(compare_approach and references and not closing, 'unexpected_references')
    if compare_approach:
        samples = _references(plan, folder, setup, references, reference_journal, seen, rows[0], actions) if references else {}
        report['approachComparison'] = compare_goal(policy, plan['profiles'], selected[-1], report, features, samples)
    # 취소·완료는 사후 사실이다. 사전 형상 판정에 넣거나 다음 명령을 만들지 않는다.
    report.update(source='observation' if not actions else 'close' if closing else 'approach',
                  commandCount=len(actions), terminal=actions[-1]['action']['record']['state'] if actions else None,
                  decisionRows=[rows.index(r)+1 for r in selected],
                  approachToCloseVerified=False)
    return report

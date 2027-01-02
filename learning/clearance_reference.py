"""V10의 비교 자료를 기존 V2 원장·원본에서 다시 읽는다. 현재 촬영은 참조하지 않는다."""
from pathlib import Path
import re

from learning.action_execution import canonical_request, finite
from learning.action_journal import digest
from learning.approach_feedback import _settled_windows, feedback_vote, replay_feedback
from learning.artifacts import _decode_json
from learning.close_transition_replay import _capture
from learning.dual_view_capture import verified as verified_file
from learning.dual_view_policy import VisualControl, stable_sequence_pair, usable
from learning.joint_timing import PREEMPTIVE_PROFILE, SIDE_PROFILE, check_joint_timing
from learning.perception_replay import images, key, require
from learning.preemptive_clearance import DOWN, END_REASONS, UP, stable_support
from learning.postclose_cycle import M4_MIN_DELTA
from learning.sequence_approach import PLANNED
from learning.shoulder_route_data import idle_angle


def _check_feedback(plan, policy, action, rows, start, decode, *, strict=False):
    """동일 원본·시각에서 V10도 같은 순간에 계속 또는 계획 정지를 선택해야 한다."""
    admitted = rows[tuple(action['admissionPairs'][-1])]
    sample, now = admitted, action['action']['startHostBounds']['earliest']
    ack = action['action']['startHostBounds']['latest']
    label, cid = action['actionLabel'], action['commandId']
    # 제어기 조회 사이와 정지 확인 중에 도착한 위험 판정도 다음 쌍으로 지우지 않는다.
    for row in rows.values():
        if row.get('activeCommandId') != cid:
            continue
        vote = feedback_vote(policy, decode(row), row, label=label, start=start, cid=cid, ack=ack)
        if strict:
            require(digest(vote['features']) == digest(row['features']) and row['action'] == row['modelAction']
                    and 'motionEstimate' not in row, 'clearance_active_features_changed')
        require(not row.get('fault') and not row.get('unsafeMotionCommandId')
                and usable(row, ack, row['decidedAt'], plan['maxAge'], plan['maxSkew'])
                and all(vote.get(k) == row.get(k) for k in ('action', 'motionDecision', 'reason'))
                and (vote['action'] == label and vote['motionDecision'] == 'continue'
                     or vote['action'] == 'hold' and vote['motionDecision'] == 'planned_stop'
                     and vote['reason'] in PLANNED), 'clearance_motion_changed')
    trace = []
    control = VisualControl(lambda: sample, plan['maxAge'], plan['maxSkew'], clock=lambda: now)
    timing = policy.timings[label]
    check = control.feedback(label, action['offConfirmedAt'], trace, admitted_pair=admitted,
                             sequence_v2=True, edge_review=label == UP,
                             near_review_ms=timing['clearanceReviewMs' if label == UP else 'nearReviewMs'])
    for poll in action['motionFeedback']:
        sample, now = rows[tuple(poll['frames'])], poll['at']
        result = check(action['action']['request'], ack)
        require(result == poll['decision'] and trace[-1]['reason'] == poll['reason']
                and (not strict or digest(trace[-1]) == digest(poll)),
                'clearance_stop_changed')


def _round_trip_source(plan, policy, ref):
    """V4 원본·원장·정착·제동을 한 번 검증한다. 과거의 예측 참조는 따라가지 않는다."""
    from learning.approach_references import _source
    from learning.v2_stream_maintenance import check_stream_plan

    data = _source(plan, ref)
    folder, source, original, _, actions, _, starts, _ = data
    require(plan.get('jointTiming') == PREEMPTIVE_PROFILE and source.get('jointTiming') == SIDE_PROFILE
            and 'motionReferences' not in source
            and type(source.get('maxActions')) is int and source['maxActions'] >= 2
            and type(plan.get('v2ReadStream', False)) is bool
            and source.get('v2ReadStream', False) is plan.get('v2ReadStream', False),
            'clearance_motion_context_changed')
    for p in (source, plan):
        check_stream_plan(p, p['profiles'])
        require(p.get('useDevicePoseLimits') is True, 'clearance_motion_context_changed')
    timings = check_joint_timing(source, source['profiles'])
    target = check_joint_timing(plan, plan['profiles'])
    require(timings[UP] == original.timings[UP] and dict(timings[UP], preemptiveClearance=True)
            == policy.timings[UP] == target[UP]
            and timings[DOWN] == original.timings[DOWN] == policy.timings[DOWN] == target[DOWN],
            'clearance_brake_changed')
    require(len(actions) == len(starts) == 2, 'clearance_round_trip_required')
    for label, action in zip((UP, DOWN), actions):
        command = source['profiles'][label]['command']
        request = canonical_request(action['action']['request'])
        require(request == dict(command, bootId=source['controllerBootId'], commandId=action['commandId'])
                and action['motionFeedback'][-1]['decision'] == 'planned_stop',
                'clearance_command_changed')
    require(actions[0].get('clearanceReviewMs') == actions[0].get('earlyReviewMs')
            == timings[UP]['clearanceReviewMs'] and 'clearanceReviewMs' not in actions[1]
            and actions[1].get('earlyReviewMs') == timings[DOWN]['nearReviewMs'], 'clearance_brake_changed')
    return data


def load_trials(plan, policy, *, verified=False):
    """참조마다 folder, journal 사본, before, after 경로를 지정한다.

    hashes에는 plan.json, decisions.jsonl, actions.jsonl, settled-pairs.jsonl,
    before, after의 SHA256과 images[frameId] = {side, near} 원본 SHA256을 둔다.
    검증 모드에서는 원장 사본 해시도 필요하다. V4 왕복은 V10 예측 전이로 변환하지 않는다.
    """
    refs = plan.get('preemptiveReferences', [])
    require(type(refs) is list, 'invalid_clearance_references')
    require(type(verified) is bool, 'invalid_clearance_verification')
    sessions, frames = set(), set()
    trials, seen, commands, angles = [], set(), set(), []
    for ref in refs:
        hashes = ref['hashes']
        if verified:
            folder, source, original, lookup, actions, bindings, starts, windows = _round_trip_source(plan, policy, ref)
            require(folder.name not in sessions, 'duplicate_clearance_session')
            sessions.add(folder.name)
            angles.extend(starts)
        else:
            folder = Path(ref['folder'])
            source = _decode_json(verified_file(folder/'plan.json', hashes['plan.json']))
        # 참조가 다른 참조를 읽거나 현재 실행기의 원장을 점유하지 않게 한다.
        require(source.get('jointTiming') == SIDE_PROFILE and 'preemptiveReferences' not in source
                and 'motionReferences' not in source
                and ('referenceCollection' not in source or source['referenceCollection'] is True
                     and 'approachSelection' in source)
                and all(source[k] == plan[k] for k in ('external', 'scene', 'gripperBootId'))
                and 'gripperSerial' not in source and 'gripperSerial' not in plan
                and source['responsePolicy']['sha256'] == plan['responsePolicy']['sha256']
                and all(source['profiles'][label] == plan['profiles'][label] for label in (UP, DOWN)),
                'clearance_context_changed')
        if not verified:
            _, original, rows, actions, bindings, closing = _capture(
                folder, Path(ref['journal']), Path(ref['before']), Path(ref['after']), expected=hashes)
            require(not closing, 'clearance_round_trip_required')
            lookup = {key(r): r for r in rows}
        require([a['actionLabel'] for a in actions] == [UP, DOWN]
                and all(a['plannedStopConfirmed'] is True and not a.get('cancelAttempted')
                        and a['action']['record']['state'] == 'completed'
                        and a['action']['record']['reason'] == 'planned_stop' for a in actions),
                'clearance_round_trip_required')
        for name in ('before', 'after'):
            sample = _decode_json(verified_file(Path(ref[name]), hashes[name]))
            angles.append(idle_angle(sample['state']))
        for action in actions:
            cid = action['commandId']
            require(cid not in commands, 'duplicate_clearance_command')
            commands.add(cid)
            angles.extend(check['shoulderDeg'] for check in action['startPoseChecks'])
        if verified and source.get('referenceCollection') is True:
            # 단일 시험 안의 허용 폭과 다른 시험·현재 V10 자세를 합친 허용 폭을 각각 확인한다.
            angles.extend(r.get('candidateShoulderDeg') for pair, _ in windows.values() for r in pair)
        require(all(finite(v) for v in angles) and max(angles)-min(angles) <= (.4 if verified else M4_MIN_DELTA),
                'clearance_pose_changed')
        if not verified:
            windows = _settled_windows(folder, source, original, rows, actions, expected=hashes)
            feedback = replay_feedback(folder, source, original, rows, actions, bindings)
            require(feedback['matchingPairs'] == feedback['observedPairs'] > 0,
                    'clearance_feedback_changed')
        require(set(windows) == {0, 1}, 'missing_clearance_settlement')

        def decode(row):
            side, near, fingerprints = images(folder, source, bindings, row)
            require(fingerprints == hashes['images'].get(row['frameId']), 'clearance_image_changed')
            if verified:
                require(set(fingerprints) == {'side', 'near'} and len(set(fingerprints.values())) == 2
                        and all(re.fullmatch('[0-9a-f]{64}', h) for h in fingerprints.values())
                        and frames.isdisjoint(key(row)), 'clearance_image_changed')
                frames.update(key(row))
            require(seen.isdisjoint(fingerprints.values()), 'duplicate_clearance_image')
            seen.update(fingerprints.values())
            return side, near

        def observe(pair, shared=None):
            if verified:
                from learning.close_gate import stationary
                require(len(pair) == 2 and stable_sequence_pair(original, *pair)
                        and pair[0]['eligibleActions'] == pair[1]['eligibleActions']
                        and all(stationary(r) and r['action'] == r['modelAction'] for r in pair),
                        'unstable_clearance_reference')
            result = []
            for row in pair:
                if shared and key(row) in shared:
                    result.append(shared[key(row)])
                else:
                    raw = decode(row)
                    vote = original.predict(*raw, eligible=row['eligibleActions'])
                    require(all(vote[k] == row[k] for k in ('features', 'action', 'reason')),
                            'clearance_endpoint_changed')
                    result.append(policy.observe(*raw))
            require(len(result) == 2 and stable_support(*result), 'unstable_clearance_reference')
            return result

        before = [lookup[tuple(ids)] for ids in actions[0]['admissionPairs']]
        start = observe(before)
        _check_feedback(plan, policy, actions[0], lookup, start[-1], decode)
        high = observe(windows[0][0])
        # 정착 선택과 다음 제출이 같은 정지 쌍을 공유할 수 있다.
        shared = dict(zip(map(key, windows[0][0]), high))
        reentry = observe([lookup[tuple(ids)] for ids in actions[1]['admissionPairs']], shared)
        down_start = lookup[tuple(actions[1]['admissionPairs'][-1])]['features']
        _check_feedback(source, original, actions[1], lookup, down_start, decode)
        end = observe(windows[1][0])
        require(all(stable_support(a, b) for a in high for b in reentry),
                'clearance_reentry_changed')
        trial = (start, high + [f for ids, f in zip(actions[1]['admissionPairs'], reentry)
                                if tuple(ids) not in shared], end)
        trials.append(trial)
        if verified:
            require(all(r['action'] == UP and r['reason'] == 'clear_before_descent'
                        and r.get('candidateShoulderDeg', starts[0]) == starts[0] for r in before),
                    'clearance_admission_changed')
    if verified:
        # V10 직접 전이와 왕복 검증의 중복을 자료를 다시 열지 않고 대조한다.
        policy.clearance_digest = digest(refs)
        policy.clearance_commands = frozenset(commands)
        policy.clearance_frames = frozenset(frames)
        policy.clearance_images = frozenset(seen)
    return trials, angles


def verify_v10_transition(plan, policy, source, lookup, actions, starts, windows, decode):
    """이미 고정한 V4 왕복만 사용해 V10 기준 시험의 상승과 정지 관측을 재생한다.

    공통 자료 검사가 원본·원장·정착 영수증과 출력을 대조한다. 여기서 참조를
    다시 열거나 상승 이득이 큰 전이만 고르지 않는다.
    """
    from learning.close_gate import stationary

    require(source.get('referenceCollection') is True and 'motionReferences' not in source
            and plan.get('jointTiming') == source.get('jointTiming') == PREEMPTIVE_PROFILE
            and source.get('approachSelection') == plan.get('approachSelection') is not None
            and source.get('preemptiveReferences')
            and digest(source['preemptiveReferences']) == digest(plan.get('preemptiveReferences'))
            and getattr(policy, 'motion', None) is None and policy.clearance_trials
            and len(actions) == len(starts) == 1 and set(windows) == {0}, 'v10_reference_required')
    action, angle = actions[0], starts[0]
    timing = check_joint_timing(source, source['profiles'])[UP]
    request = canonical_request(action['action']['request'])
    trace = action['motionFeedback']
    require(action['actionLabel'] == UP and action['plannedStopConfirmed'] is True
            and not action.get('cancelAttempted') and action['action']['record']['reason'] == 'planned_stop'
            and timing == policy.timings[UP] == check_joint_timing(plan, plan['profiles'])[UP]
            and action.get('earlyReviewMs') == action.get('clearanceReviewMs') == timing['clearanceReviewMs']
            and request == dict(plan['profiles'][UP]['command'], bootId=source['controllerBootId'],
                                commandId=action['commandId'])
            and trace and trace[-1]['decision'] == 'planned_stop' and trace[-1]['postAckPair'] is True
            and all(p['decision'] == 'continue' for p in trace[:-1]), 'v10_brake_changed')

    before = [lookup[tuple(ids)] for ids in action['admissionPairs']]
    after, _ = windows[0]
    menu = set(source['profiles']) - set(source['approachSelection']['excluded'])
    for pair in (before, after):
        require(len(pair) == 2 and VisualControl._independent(*pair) and stable_sequence_pair(policy, *pair)
                and pair[0]['eligibleActions'] == pair[1]['eligibleActions']
                and len(pair[0]['eligibleActions']) == len(menu) and set(pair[0]['eligibleActions']) == menu,
                'v10_unstable_window')
        for row in pair:
            require(stationary(row) and row['modelAction'] == row['action'] and 'motionEstimate' not in row,
                    'v10_endpoint_changed')
            vote = policy.predict(*decode(row), eligible=row['eligibleActions'])
            require(all(digest(vote.get(k)) == digest(row.get(k)) for k in (
                'action', 'reason', 'features', 'clearanceEstimate', 'directionSlopes', 'descentSideRoomPx')),
                'v10_endpoint_changed')
    require(all(v['action'] == UP and v['reason'] == 'clear_before_descent' for v in before)
            and all(v['reason'] in END_REASONS for v in after)
            and stable_support(*(v['features'] for v in after)), 'v10_end_unverified')
    angles = [angle, action.get('candidateShoulderDeg'), *policy.clearance_angles,
              *(p['shoulderDeg'] for p in action['startPoseChecks']),
              *(v.get('candidateShoulderDeg') for v in before + after)]
    require(all(finite(a) and 0 < a < 360 for a in angles) and max(angles)-min(angles) <= .4
            and angle == action['candidateShoulderDeg'] == before[0]['candidateShoulderDeg']
            == before[1]['candidateShoulderDeg']
            and after[0]['candidateShoulderDeg'] == after[1]['candidateShoulderDeg'], 'v10_pose_changed')
    _check_feedback(source, policy, action, lookup, before[-1]['features'], decode, strict=True)

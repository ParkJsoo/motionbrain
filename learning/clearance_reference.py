"""V10의 비교 자료를 기존 V2 원장·원본에서 다시 읽는다. 현재 촬영은 참조하지 않는다."""
from pathlib import Path

from learning.action_execution import finite
from learning.approach_feedback import _settled_windows, feedback_vote, replay_feedback
from learning.artifacts import _decode_json
from learning.close_transition_replay import _capture
from learning.dual_view_capture import verified
from learning.dual_view_policy import VisualControl, usable
from learning.joint_timing import SIDE_PROFILE
from learning.perception_replay import images, key, require
from learning.preemptive_clearance import UP, DOWN, stable_support
from learning.postclose_cycle import M4_MIN_DELTA
from learning.sequence_approach import PLANNED
from learning.shoulder_route_data import idle_angle


def _check_feedback(plan, policy, action, rows, start, decode):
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
        require(result == poll['decision'] and trace[-1]['reason'] == poll['reason'],
                'clearance_stop_changed')


def load_trials(plan, policy):
    """참조마다 folder, journal 사본, before, after 경로를 지정한다.

    hashes에는 plan.json, decisions.jsonl, actions.jsonl, settled-pairs.jsonl,
    before, after의 SHA256과 images[frameId] = {side, near} 원본 SHA256을 둔다.
    """
    refs = plan.get('preemptiveReferences', [])
    require(type(refs) is list, 'invalid_clearance_references')
    trials, seen, commands, angles = [], set(), set(), []
    for ref in refs:
        folder = Path(ref['folder'])
        hashes = ref['hashes']
        source = _decode_json(verified(folder/'plan.json', hashes['plan.json']))
        # 참조가 다른 참조를 읽거나 현재 실행기의 원장을 점유하지 않게 한다.
        require(source.get('jointTiming') == SIDE_PROFILE and 'preemptiveReferences' not in source
                and all(source[k] == plan[k] for k in ('external', 'scene', 'gripperBootId'))
                and 'gripperSerial' not in source and 'gripperSerial' not in plan
                and source['responsePolicy']['sha256'] == plan['responsePolicy']['sha256']
                and all(source['profiles'][label] == plan['profiles'][label] for label in (UP, DOWN)),
                'clearance_context_changed')
        _, original, rows, actions, bindings, closing = _capture(
            folder, Path(ref['journal']), Path(ref['before']), Path(ref['after']), expected=hashes)
        require(not closing and [a['actionLabel'] for a in actions] == [UP, DOWN]
                and all(a['plannedStopConfirmed'] is True and not a.get('cancelAttempted')
                        and a['action']['record']['state'] == 'completed'
                        and a['action']['record']['reason'] == 'planned_stop' for a in actions),
                'clearance_round_trip_required')
        for name in ('before', 'after'):
            sample = _decode_json(verified(Path(ref[name]), hashes[name]))
            angles.append(idle_angle(sample['state']))
        for action in actions:
            cid = action['commandId']
            require(cid not in commands, 'duplicate_clearance_command')
            commands.add(cid)
            angles.extend(check['shoulderDeg'] for check in action['startPoseChecks'])
        require(all(finite(v) for v in angles) and max(angles)-min(angles) <= M4_MIN_DELTA,
                'clearance_pose_changed')
        windows = _settled_windows(folder, source, original, rows, actions, expected=hashes)
        require(set(windows) == {0, 1}, 'missing_clearance_settlement')
        feedback = replay_feedback(folder, source, original, rows, actions, bindings)
        require(feedback['matchingPairs'] == feedback['observedPairs'] > 0,
                'clearance_feedback_changed')

        def decode(row):
            side, near, fingerprints = images(folder, source, bindings, row)
            require(fingerprints == hashes['images'].get(row['frameId']), 'clearance_image_changed')
            require(seen.isdisjoint(fingerprints.values()), 'duplicate_clearance_image')
            seen.update(fingerprints.values())
            return side, near

        def observe(pair, shared=None):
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

        lookup = {key(r): r for r in rows}
        start = observe([lookup[tuple(ids)] for ids in actions[0]['admissionPairs']])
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
    return trials, angles

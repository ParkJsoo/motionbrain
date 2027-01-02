"""구동 중 두 영상의 V2 판단을 재생한다. 정착 후 행동 결과와 중간 관측은 분리한다."""
import hashlib

from learning.action_execution import finite
from learning.artifacts import _decode_json
from learning.close_gate import stationary
from learning.dual_view_capture import response_vote
from learning.dual_view_policy import VisualControl, settled_after_off, stable_sequence_pair, usable
from learning.perception_replay import images, key, require
from learning.postclose_cycle import CLOCKS
from learning.sequence_approach import PLANNED
from learning.visual_servo import VisualServo, updated_limits

PULSES = ('wrist/up', 'wrist/down', 'elbow/up', 'elbow/down')


def feedback_vote(policy, pair, row, *, label, start, cid, ack, limits=None):
    """시작 관측·선택된 행동·ACK 이후 원본으로 판독한다. 종료 사실이나 로그의 투표를 입력하지 않는다."""
    earliest = min(row[k]['sourceEarliest'] for k in CLOCKS)
    require(label in PULSES and earliest > ack and row['activeCommandId'] == cid
            and row['activeAcknowledgedAt'] == ack, 'unbound_active_pair')
    action = dict(label=label, startFeatures=start)
    if limits is not None:
        action['descentLimits'] = limits
    return response_vote(policy, *pair, earliest, dict(commandId=cid, after=ack, action=action), None)


def _read(folder, plan, bindings, row, seen):
    side, near, hashes = images(folder, plan, bindings, row)
    require(seen.isdisjoint(hashes.values()), 'duplicate_feedback_image')
    seen.update(hashes.values())
    return side, near


def _decision(vote):
    return dict(action=vote['action'], reason=vote['reason'], motionDecision=vote.get('motionDecision'))


def _settled_windows(folder, plan, policy, rows, actions, *, expected=None):
    """실행기가 소비한 정지 관측만 연결한다. 새 기록 누락을 마지막 영상으로 메우지 않는다."""
    path = folder/'settled-pairs.jsonl' if folder is not None else None
    marked = any('settledCaptureUntil' in a for a in actions)
    if not marked and (path is None or not path.exists()):
        return {}
    require(marked and path is not None and path.is_file() and not path.is_symlink(), 'missing_settled_receipt')
    digest = folder/'settled-pairs.sha256'
    raw = path.read_bytes()
    checksum = hashlib.sha256(raw).hexdigest()
    require(digest.is_file() and not digest.is_symlink() and digest.read_text() == checksum
            and (expected is None or expected['settled-pairs.jsonl'] == checksum), 'settled_receipt_changed')
    receipts = [_decode_json(line) for line in raw.splitlines()]
    all_axes = 'motionReferences' in plan or plan.get('referenceCollection') is True
    expected = [(i, a) for i, a in enumerate(actions) if a['actionLabel'] in PULSES or all_axes]
    require([r['commandId'] for r in receipts] == [a['commandId'] for _, a in expected],
            'settled_command_mismatch')
    windows = {}
    for receipt, (i, result) in zip(receipts, expected):
        action = result['action']
        off = action['outputOffHostBounds']['latest']
        boundary = receipt['verifiedOffAt']
        until = result.get('settledCaptureUntil')
        at = receipt['selectedAt']
        pair = [r for r in rows if list(key(r)) in receipt['pairs']]
        require(len(pair) == 2 and [list(key(r)) for r in pair] == receipt['pairs']
                and key(pair[1]['previousPair']) == key(pair[0])
                and receipt['outputSequence'] == action['outputSequenceBounds']['last']
                and receipt['offLatest'] == off and finite(boundary) and finite(until)
                and boundary >= settled_after_off(off, action['request']['motor'])
                and finite(at) and pair[0]['decidedAt'] < pair[1]['decidedAt'] <= at < until
                and (i+1 == len(actions) or at <= actions[i+1]['startPoseChecks'][0]['offConfirmedAt'])
                and stable_sequence_pair(policy, *pair)
                and VisualControl._independent(*pair) and pair[0]['action'] == pair[1]['action']
                and all(r['candidateVerifiedOffAt'] == boundary and stationary(r)
                        and usable(r, boundary, at, plan['maxAge'], plan['maxSkew'])
                        for r in pair), 'invalid_settled_window')
        windows[i] = pair, at
    return windows


def replay_feedback(folder, plan, policy, rows, actions, bindings, *, admission_vote=None):
    """호출자가 원장·제출·종료·출력을 검증한 동일 촬영에서 실제 제어기가 읽은 M2/M3 쌍만 추출한다."""
    lookup = {key(r): r for r in rows}
    windows = _settled_windows(folder, plan, policy, rows, actions)
    samples = []
    prior = None
    for i, result in enumerate(actions):
        label = result['actionLabel']
        if label not in PULSES and not isinstance(policy, VisualServo):
            continue
        seen, admission = set(), []
        for ids in result['admissionPairs']:
            row = lookup[tuple(ids)]
            pair = _read(folder, plan, bindings, row, seen)
            extra = {}
            if getattr(policy, 'predictive_approach', False) is True:
                extra['motion_pose'] = dict(session=folder.name, angle=row['candidateShoulderDeg'])
            vote = policy.predict(*pair, eligible=row['eligibleActions'], **extra)
            if admission_vote is not None:
                vote = admission_vote(policy, vote, row)
            require(vote['action'] == row['modelAction'] == row['action'] == label
                    and vote['reason'] == row['reason'] and vote['features'] == row['features'],
                    'admission_vote_changed')
            admission.append(vote['features'])
        limits = None
        if isinstance(policy, VisualServo):
            limits = updated_limits(prior, [dict(features=f) for f in admission], policy.descent_limits)
            require(result.get('descentLimits') == list(limits), 'feedback_limits_changed')
            prior = dict(label=label, starts=admission, limits=limits)
        if label not in PULSES:
            continue
        action = result['action']
        ack = action['startHostBounds']['latest']
        observed = []
        last = None
        for poll in result['motionFeedback']:
            if not poll['postAckPair']:
                continue
            ids = tuple(poll['frames'])
            row = lookup[ids]
            require(row['reason'] == poll['modelReason'] and row['action'] == poll['effectiveAction']
                    and row['modelAction'] == poll['modelAction'] and poll['activeAcknowledgedAt'] == ack,
                    'feedback_trace_changed')
            # 제어기가 검토 시한에 먼저 멈춘 경우에도 당시 모델은 지속을 선택할 수 있다.
            review = 'side_clearance_review' if label.endswith('/up') else 'near_descent_review'
            require((row['motionDecision'] == 'continue' and row['action'] == row['modelAction'] == label
                     and (poll['decision'], poll['reason']) in (('continue', 'visual_continue'), ('planned_stop', review)))
                    or (row['motionDecision'] == poll['decision'] == 'planned_stop'
                        and row['action'] == row['modelAction'] == 'hold'
                        and row['reason'] == poll['reason'] and row['reason'] in PLANNED),
                    'feedback_decision_changed')
            if ids == last:
                continue
            last = ids
            pair = _read(folder, plan, bindings, row, seen)
            vote = feedback_vote(policy, pair, row, label=label, start=admission[-1], cid=result['commandId'],
                                 ack=ack, limits=limits)
            delay_ms = int((min(row[k]['sourceEarliest'] for k in CLOCKS)-ack)*1000)
            require(vote['features'] == row['features'] and row.get('observedAfterAckMs', delay_ms) == delay_ms,
                    'feedback_features_changed')
            recorded = _decision(dict(row, action=row['modelAction']))
            current = _decision(vote)
            observed.append(dict(features=vote['features'], sourceAfterAckMs=delay_ms,
                                 recorded=recorded, current=current, agrees=current == recorded))
        require(len(observed) == result['observedRunningPairs'] > 0, 'feedback_count_changed')
        # 영상 입력과 예정 명령을 사후 결과와 분리한다. 정착 시각은 사후 확인에만 사용한다.
        following = actions[i+1] if i+1 < len(actions) else None
        endpoint, selected_at = windows.get(i, (None, None))
        if endpoint is None:
            endpoint = [lookup[tuple(ids)] for ids in following['admissionPairs']] if following else rows[-2:]
        off = action['outputOffHostBounds']['latest']
        earliest = min(r[k]['sourceEarliest'] for r in endpoint for k in CLOCKS)
        samples.append(dict(commandIndex=i+1,
                            inputs=dict(label=label, command=plan['profiles'][label]['command'],
                                        timing=policy.timings.get(label), features=admission),
                            observations=observed, terminal=dict(state=action['record']['state'],
                            reason=action['record']['reason'], review=result['motionFeedback'][-1]['reason'],
                            settledPairs=[list(key(r)) for r in endpoint] if i in windows else None,
                            selectedAt=selected_at,
                            settledTimeMet=earliest > off+.6, earliestEndpointAfterOffMs=round((earliest-off)*1000, 3))))
    return dict(samples=samples, commandCount=len(samples), observedPairs=sum(len(s['observations']) for s in samples),
                matchingPairs=sum(o['agrees'] for s in samples for o in s['observations']),
                controlEligible=False, trainingEligible=False, evaluationEligible=False)

"""V2 탁상 한 세션의 출력과 들기 전 판정 대조. 물리적 파지나 실행 자격을 부여하지 않는다."""
from pathlib import Path

from learning.action_execution import (SEQUENCE_V2, V2_SERVO_IDS, canonical_request, checked_record,
                                       check_v2_shoulder, finite, selected_outputs, timer_won_planned_stop)
from learning.artifacts import _decode_json
from learning.dual_view_capture import verified_close_receipt
from learning.dual_view_policy import VisualControl, transition_output, usable
from learning.joint_timing import ONSET_MS, descent_timing
from learning.postclose_cycle import DISPATCH_RESERVE, LABELS, STAGES
from learning.pre_lift import MAX_STOP_DRIFT_DEG, stability
from learning.sequence_approach import JITTER, _same_scene
from learning.stationary_pick_policy import UNRESOLVED_PX
from learning.table_grip import CLOSE, OPEN, REGRIP, _table_object, overlap, stable, stationary_object


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _frames(rows, session, camera):
    pairs = {}
    last = [-1, -1]
    previous = None
    for row in rows:
        ids = row['frameId'], row['nearFrameId']
        for i, (key, source) in enumerate(zip(ids, (session, camera))):
            prefix, _, number = key.rpartition(':')
            _require(prefix == source and number.isdecimal() and int(number) > last[i],
                     'unordered_or_foreign_frame')
            last[i] = int(number)
        prior = row['previousPair']
        if previous is None:
            _require(prior is None, 'missing_observation_start')
        else:
            _require(prior and all(prior[k] == previous[k] for k in
                     ('frameId', 'nearFrameId', 'extClock', 'nearClock', 'action'))
                     and all(prior[k] == previous.get(k) for k in
                             ('features', 'reason', 'closeCommandId', 'activeCommandId', 'candidateVerifiedOffAt',
                              'preLiftDissent', 'decidedAt') if k in prior)
                     and row['decidedAt'] > previous['decidedAt'], 'broken_observation_history')
        pairs[ids] = row
        previous = row
    return pairs


class _ReviewMismatch(ValueError):
    """저장된 계속 판단이 현 정책의 계획 정지와 다르다."""


def _feedback(plan, result, pairs, admitted, start, end, control):
    """저장 시각에 실시간 이견·만료 검사를 다시 적용한다. 과거 검토 시점을 새 실행에 쓰지 않는다."""
    label = result['actionLabel']
    ack = start['latest']
    at, sample = start['earliest'], admitted
    replay = VisualControl(lambda: sample, control.age, control.skew, clock=lambda: at)
    options = {}
    if label == 'wrist/up':
        review = result['clearanceReviewMs']
        _require(review in (500, ONSET_MS[label]), 'invalid_clearance_review')
        options.update(near_review_ms=review)
    elif label == 'elbow/down':
        options.update(near_review_ms=470 if plan['tableGrip'].get('depthRoute') else ONSET_MS[label])
    elif label == 'shoulder/down':
        timing = descent_timing()
        settled = plan['tableGrip']['depthRoute'].get('settledDescent')
        if settled:
            timing.update(nearReviewMs=350, quietReviewMs=350)
            if 'settledOnset' in settled:
                timing.update(quietReviewMs=430, stopReserveMs=120, tableOnset=True)
        options.update(near_review_ms=timing['nearReviewMs'], shoulder_timing=timing)
        # 전송 직전 검사는 HTTP 제출 시각보다 이르다. 저장된 연장 기한으로 당시 검사 시각을
        # 복원할 때에도 마지막 정지 확인과 실제 제출 사이만 허용한다.
        wake = next((v['shoulderReviewBy'] for v in result['motionFeedback']
                     if v['reason'] == 'shoulder_onset_review'), None)
        if wake is not None and wake < ack + timing['quietReviewMs']/1000:
            checked = wake - (timing['cutoffMs']-timing['stopReserveMs'])/1000
            _require(max(result['startPoseChecks'][-1]['offConfirmedAt'], admitted['decidedAt'])
                     <= checked <= at, 'unbound_shoulder_review')
            at = checked
    trace, seen = [], set()
    feedback = replay.feedback(label, result['offConfirmedAt'], trace, sequence_v2=True, **options)
    for poll in result['motionFeedback']:
        ids = tuple(poll['frames'])
        _require(ids in pairs and max(at, ack) <= poll['at'] <= end
                 and sample['decidedAt'] <= pairs[ids]['decidedAt'] <= poll['at']
                 and (not trace or trace[-1]['decision'] == 'continue'), 'invalid_motion_feedback')
        at, sample = poll['at'], pairs[ids]
        decision = feedback(result['action']['request'], ack)
        if (decision == 'planned_stop' and trace[-1]['reason'] == 'near_descent_review'
                and poll == dict(trace[-1], decision='continue', reason='visual_continue')):
            raise _ReviewMismatch('descent_review_mismatch')
        _require(decision != 'cancel' and trace[-1] == poll, 'changed_motion_feedback')
        if poll['postAckPair']:
            _require(not sample.get('unsafeMotionCommandId')
                     and usable(sample, ack, sample['decidedAt'], control.age, control.skew),
                     'unbound_motion_feedback')
            seen.add(ids)
    planned = result['action']['record']['reason'] == 'planned_stop'
    requested = planned or timer_won_planned_stop(result)
    _require(seen and len(seen) == result['observedRunningPairs'] and end < trace[-1]['visualDeadline']
             and requested == (trace[-1]['decision'] == 'planned_stop')
             and requested == (result.get('plannedStopAttempted') is True)
             and planned == (result.get('plannedStopConfirmed') is True), 'visual_termination_unverified')


def _output(plan, result, pairs, previous, control):
    label, cid = result['actionLabel'], result['commandId']
    a = result['action']
    req = canonical_request(a['request'])
    rec = checked_record(a['record'], req)
    cursor = result['transitionOffSequence']
    _require(req['bootId'] == plan['controllerBootId'] and req['commandId'] == cid
             and result['dispatchAttempted'] is True and not result.get('automaticRetry')
             and rec['state'] == 'completed' and rec['outputOff'] is True
             and type(cursor) is int and cursor >= 0
             and not any(k in result for k in ('transitionOutputError', 'observationExpiredAt',
                                                'closeTransitionBlocked')), 'unverified_terminal')
    command = plan['profiles'][label]['command']
    if label == 'shoulder/down' and cid.startswith(V2_SERVO_IDS):
        # 시각 하강 목표는 시작각에 따라 달라진다. 여기서는 출력 방향과 기록만 대조한다.
        _require(command['targetDegrees'] <= req['targetDegrees'] < result['startPoseChecks'][-1]['shoulderDeg'],
                 'invalid_descent_target')
        command = dict(command, targetDegrees=req['targetDegrees'])
    _require(req == dict(command, bootId=plan['controllerBootId'], commandId=cid), 'profile_mismatch')
    baseline = dict(bootId=req['bootId'], entries=[dict(sequence=cursor)], dropped=0)
    log = a['outputLog']
    _require(selected_outputs(log, rec, baseline)['entries'] == log['entries'], 'foreign_output')
    check_v2_shoulder(rec, log['entries'])
    epoch = transition_output(result, label, req, cursor, previous)
    start = a['startHostBounds']
    when = start['earliest']
    boundary = result['offConfirmedAt']
    first, last = (pairs[tuple(ids)] for ids in result['admissionPairs'])
    settle = 1.2 if previous and previous['label'] == 'shoulder/down' else .6
    _require((not previous or previous['off'] + settle <= boundary) and when <= start['latest']
             and first['decidedAt'] < last['decidedAt']
             and last['previousPair']['frameId'] == first['frameId']
             and VisualControl._independent(first, last)
             and first['reason'] == last['reason']
             and stable(first['features'], last['features'], last['reason'])
             and all(not v.get('fault') and v['action'] == v['modelAction'] == label and not v.get('closeCommandId')
                     and usable(v, boundary, v['decidedAt'], control.age, control.skew)
                     and v['candidateVerifiedOffAt'] == boundary and v['decidedAt'] <= when
                     and usable(v, boundary, when, control.age, control.skew) for v in (first, last)),
             'unbound_dispatch')
    control.require_dispatch_reserve(last, when)
    end = a['outputOffHostBounds']
    pose_at = result['startPoseChecks'][-1]['offConfirmedAt']
    _require(all(finite(t[k]) for t in (start, end) for k in ('earliest', 'latest'))
             and finite(pose_at) and boundary <= pose_at <= when
             and when <= end['earliest'] <= end['latest']
             and end['latest'] - when + .001 >= rec['elapsedMs']/1000, 'unverified_command_time')
    _feedback(plan, result, pairs, last, start, epoch['off'], control)
    if label == CLOSE:
        verified_close_receipt(plan['controllerBootId'], result)
    return dict(epoch, label=label), last


def _pre_lift(check, boot, cid, epoch, admitted, pairs, control):
    """저장된 후보의 출처와 정지 구간을 대조한다. 원본 픽셀 재판독은 별도다."""
    _require(check['bootId'] == boot and check['commandId'] == cid and check['cursor'] == epoch['last']
             and check['controlEligible'] is False, 'unbound_pre_lift')
    frame_ids = [tuple(ids) for ids in check['frames']]
    _require(len(frame_ids) in (0, 2) and len(set(frame_ids)) == len(frame_ids)
             and all(ids in pairs and pairs[ids].get('closeCommandId') == cid
                     and pairs[ids]['decidedAt'] > epoch['off'] for ids in frame_ids), 'foreign_pre_lift_frames')
    if check['state'] == 'hold':
        _require(isinstance(check['reason'], str) and check['reason'], 'missing_hold_reason')
        return check['reason']
    _require(check['state'] == 'lift_candidate' and check['reason'] == 'grasp_candidate',
             'invalid_pre_lift_state')
    first, last = (pairs[tuple(ids)] for ids in check['frames'])
    boundary, at = check['offAt']
    a, b = check['stoppedDegrees']
    _require(finite(a) and finite(b) and round(abs(a-b), 10) <= MAX_STOP_DRIFT_DEG
             and epoch['off'] + .6 <= boundary < first['decidedAt'] < last['decidedAt'] <= at
             and VisualControl._independent(first, last)
             and last['previousPair']['frameId'] == first['frameId']
             and all(first[k]['sourceLatest'] < last[k]['sourceEarliest'] for k in ('extClock', 'nearClock')),
             'invalid_grasp_epoch')
    for v in pairs.values():
        if (boundary < v['decidedAt'] <= at and v.get('candidateVerifiedOffAt') == boundary
                and v.get('preLiftDissent') is True):
            raise ValueError('grip_not_continuous')
        if last['decidedAt'] < v['decidedAt'] <= at:
            _require(not v.get('fault') and not v.get('activeCommandId')
                     and v.get('closeCommandId') == cid and v.get('candidateVerifiedOffAt') == boundary
                     and v.get('preLiftDissent') is False and v.get('reason') == 'grasp_candidate',
                     'grip_not_continuous')
    for v in (first, last):
        _require(not v.get('fault') and v['closeCommandId'] == cid and v['candidateVerifiedOffAt'] == boundary
                 and v['preLiftDissent'] is False and not v.get('unsafeMotionCommandId')
                 and v['reason'] == 'grasp_candidate' and v['action'] == v['modelAction'] == 'hold'
                 and usable(v, boundary, v['decidedAt'], control.age, control.skew)
                 and usable(v, boundary, at, control.age, control.skew), 'unbound_grasp_vote')
        f = v['features']
        _require(f['bothVisible'] is True and max(f['contourDistances']) <= UNRESOLVED_PX
                 and overlap(f['sideOverlapDepth'], f['height']) and f['gap'] <= f['objectWidth'] + 20
                 and _same_scene(admitted['features'], f) and admitted['features']['gap'] - f['gap'] > JITTER, 'unverified_grasp_geometry')
    features = [v['features'] for v in (first, last)]
    _require(stable(*features, 'grasp_candidate') and stationary_object(*features), 'unstable_grasp')
    raw = [f.get('rawNear', f) for f in features]
    metrics = stability(_table_object(admitted['features']), [_table_object(f) for f in features],
                        [[f['nx'], f['ny'], f['gap']] for f in raw])
    _require(all(check[k] == value for k, value in metrics.items()), 'changed_grasp_metrics')
    return None


def audit_table_session(folder):
    """한 촬영 디렉터리 안에서만 대조한다. 첫 증거 공백에서 끝내고 후속 단계는 미확인으로 둔다."""
    folder = Path(folder)

    def records(name):
        return [_decode_json(line) for line in (folder/name).read_bytes().splitlines()]

    plan = _decode_json((folder/'plan.json').read_bytes())
    _require(plan['controllerProfile'] == SEQUENCE_V2 and plan['tableGrip']['action'] in (CLOSE, REGRIP),
             'table_pick_session_required')
    control = VisualControl(None, plan['maxAge'], plan['maxSkew'],
                            dispatch_reserve=plan['minDispatchVisualReserve'])
    _require(control.dispatch_reserve >= DISPATCH_RESERVE, 'missing_dispatch_reserve')
    pairs = _frames(records('decisions.jsonl'), folder.name, plan['gripperBootId'])
    results = records('actions.jsonl') if (folder/'actions.jsonl').exists() else []
    stages = dict.fromkeys(('approach', 'close', 'preLift', *STAGES[1:], 'finalStability'), 'unobserved')
    report = dict(stages=stages, outputs=[], controlEligible=False, trainingEligible=False,
                  fullCycleSuccesses=None, evaluationComplete=False,
                  missingProfiles=[stage for stage, label in zip(STAGES, LABELS) if label not in plan['profiles']])

    def stop(stage, reason):
        return dict(report, firstStop=dict(stage=stage, reason=reason))

    previous = None
    used = set()
    pre = folder/'pre-lift.json'
    for index, result in enumerate(results):
        label, cid = result['actionLabel'], result['commandId']
        _require(cid not in used and index < plan['maxActions'] and label in plan['profiles'],
                 'unexpected_command')
        used.add(cid)
        stage = 'close' if label == CLOSE else 'approach'
        _require(label in (CLOSE, OPEN, 'wrist/up', 'elbow/down', 'shoulder/down'), 'unsupported_table_step')
        state = result['executionState']
        if state != 'known_terminal':
            _require(state in ('not_sent', 'outcome_unknown') and 'action' not in result
                     and type(result['dispatchAttempted']) is bool
                     and (state == 'outcome_unknown' or not result['dispatchAttempted']
                          and not result.get('motionFeedback') and not result.get('observedRunningPairs')
                          and not result.get('cancelAttempted') and not result.get('cancelConfirmed')),
                     'unverified_dispatch_state')
            _require(index == len(results)-1 and not pre.exists(), 'continued_after_stop')
            return stop(stage, state)
        if (result.get('cancelAttempted') or result.get('cancelConfirmed')
                or result['action']['record']['state'] != 'completed'):
            _require(index == len(results)-1 and not pre.exists(), 'continued_after_stop')
            req = canonical_request(result['action']['request'])
            rec = checked_record(result['action']['record'], req)
            _require(req['bootId'] == plan['controllerBootId'] and req['commandId'] == cid
                     and result['dispatchAttempted'] is True and rec['outputOff'] is True
                     and (not result.get('cancelConfirmed')
                          or result.get('cancelAttempted') is True and rec['state'] == 'cancelled'),
                     'inconsistent_cancellation')
            return stop(stage, 'cancelled' if rec['state'] == 'cancelled' else 'device_stopped')
        try:
            previous, admitted = _output(plan, result, pairs, previous, control)
        except _ReviewMismatch as exc:
            return stop(stage, str(exc))
        report['outputs'].append(dict(label=label, last=previous['last'], observedPairs=result['observedRunningPairs']))
        stages[stage] = 'output_off_observed'
        if label == CLOSE:
            _require(index == len(results)-1, 'continued_after_close')
            if not pre.exists():
                return stop('preLift', 'pre_lift_evidence_missing')
            reason = _pre_lift(_decode_json(pre.read_bytes()), plan['controllerBootId'], cid,
                               previous, admitted, pairs, control)
            if reason:
                return stop('preLift', reason)
            stages['preLift'] = 'lift_candidate_observed'
            return stop('lift', 'return_path_unavailable' if report['missingProfiles'] else 'lift_not_integrated')
    _require(not pre.exists(), 'orphan_pre_lift')
    return stop('approach', 'close_not_observed' if results else 'no_action_record')

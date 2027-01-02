"""왕복 시각을 기록하지 않던 HTTP v1 미결 행의 읽기 전용 호환 검사.

부족한 시각을 추정하거나 새 조회의 증거로 쓰지 않는다. 당시 검증한 명령·조회 순번·
수동 체크포인트·판독 기록 조합과 그 원장 전이만 재현한다.
"""
from learning.action_execution import finite
from learning.action_journal import digest
from learning.m3_maintenance import _expect, _require


def requires_dispatch_history(row):
    # 호스트의 쌍 수 대신 원장·취소 응답으로 추가 검증 대상을 고른다.
    result = row['result']
    record = result['cancelRecord']
    return result['lookupFailure']['poll'] == 1 and (
        record['motor'] == 2 or (record['motor'] == 3 and record['ordinal'] == 1
                                 and record['requestedPwm'] == 178 and record['durationMs'] == 1100
                                 and result['outputBaseline']['verifiedOffSequence'] > 5))


def _verify_descent_decisions(decisions, ack, release, deadline):
    """감시기의 소비 여부와 별개로 M3 시동 판독 전체의 신호·시각·변위를 대조한다."""
    from learning.relative_response_policy import COORDS
    from learning.sequence_approach import stable_pair

    for d in decisions:
        features = d.get('features')
        _expect(features, 'v2_lookup_features_changed', sideTracking='paired_markers')
        box = features.get('sideBox')
        _require(isinstance(box, list) and len(box) == 4 and all(map(finite, box))
                 and all(finite(features.get(k)) for k in COORDS), 'v2_lookup_features_changed')
    start = decisions[1]['features']
    _require(all(stable_pair(decisions[1], d) for d in decisions), 'v2_lookup_features_changed')
    for d in decisions[2:]:
        _require(d.get('supervisedMotor') is None and d.get('policyAction', d['action']) == d['action']
                 and d.get('modelDecision', d['motionDecision']) == d['motionDecision'],
                 'v2_lookup_decision_changed')
        earliest = min(d[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
        elapsed = int((earliest-ack)*1000)
        _require(release < earliest and d['decidedAt'] < deadline and elapsed < 590,
                 'v2_lookup_deadline_changed')
        delta = d.get('measuredDeltaPx')
        _require(isinstance(delta, list) and all(map(finite, delta)), 'v2_lookup_features_changed')
        _expect(d, 'v2_lookup_features_changed', observedAfterAckMs=elapsed, onsetPhase='starting',
                measuredDeltaPx=[d['features'][k]-start[k] for k in COORDS])


def _verify_descent_feedback(host, decisions, ack):
    """첫 조회 중 이미 소비한 쌍도 독립 판독의 ID·판정 시각과 원래 기한을 대조한다."""
    from learning.dual_view_policy import VisualControl

    now, sample = host['gripperPauseConfirmedAt'], decisions[1]
    control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
    replay = []
    poll = control.feedback('elbow/down', host['offConfirmedAt'], replay, sequence_v2=True)
    pairs = {(d['frameId'], d['nearFrameId']): d for d in decisions[1:]}
    for saved in host['motionFeedback']:
        current = pairs.get(tuple(saved['frames']))
        _require(current and sample['decidedAt'] <= current['decidedAt'] <= saved['at'],
                 'v2_lookup_feedback_changed')
        now, sample = saved['at'], current
        poll(host, ack)
        _require(digest(replay[-1]) == digest(saved), 'v2_lookup_feedback_changed')


def _verify_before_first_pair(row, before, record, cursor):
    """첫 조회가 실패한 M2 상승·M3 하강에서 늦은 두 판독을 정비 근거로만 대조한다."""
    from learning.dual_view_policy import VisualControl, usable

    host = before['hostAction']
    wrist = record['motor'] == 2
    label, reason = ('wrist/up', 'clear_before_descent') if wrist else ('elbow/down', 'visual_direction_gain')
    _expect(record, 'v2_first_lookup_required', motor=2 if wrist else 3, ordinal=1,
            requestedPwm=178, durationMs=1200 if wrist else 1100)
    _expect(host['lookupFailure'], 'v2_first_lookup_required', poll=1)
    running = host['observedRunningPairs'] > 0
    _require('dispatchRefresh' not in host, 'v2_first_lookup_required')
    if wrist:
        _expect(host, 'v2_first_lookup_required', clearanceReviewMs=500, observedRunningPairs=0)
        _require(cursor == 5, 'v2_first_lookup_required')
    else:
        _require('clearanceReviewMs' not in host, 'v2_first_lookup_required')
    checks, trace = host['startPoseChecks'], host['motionFeedback']
    _require(isinstance(checks, list) and len(checks) == (3 if wrist else 2) and len(trace) >= 2,
             'v2_lookup_start_missing')
    boundary, paused = host['offConfirmedAt'], host['gripperPausedAt']
    pause, release = host['gripperPauseConfirmedAt'], host['gripperReleaseAfterAckAt']
    ack = trace[0]['acknowledged']
    times = [boundary, checks[0]['queryStartedAt'], checks[0]['offConfirmedAt'], row['request']['createdMonotonic'],
             checks[1]['queryStartedAt']]
    # M3는 마지막 OFF 조회 중 영상이 멈췄다. M2는 멈춘 뒤 OFF를 한 번 더 확인했다.
    if wrist:
        times.extend([checks[1]['offConfirmedAt'], paused, checks[2]['queryStartedAt']])
    else:
        times.append(paused)
    times.extend([checks[-1]['offConfirmedAt'], pause, ack, release, trace[0]['at']])
    angles = [c['shoulderDeg'] for c in checks]
    _require(all(map(finite, times+angles)) and 0 <= boundary and times == sorted(times)
             and pause < ack and all(0 < a < 360 for a in angles) and max(angles)-min(angles) <= .4,
             'v2_lookup_start_invalid')
    # 26차 조회 주기는 50ms다. ACK 후의 첫 검사와 조회 자체에 소요된 시간보다
    # 앞서 제어기가 정지했다면 취소 적용 증거와 모순된다.
    off = before['outputs']['entries'][-5]['atMs'] - record['startedAtMs']
    delay = (trace[0]['at']-ack)*1_000_000 + 50_000 + host['lookupFailure']['elapsedUs']
    _require(delay <= (off+1)*1000 and (trace[-1]['at']-ack)*1000 <= off+1
             and (not wrist or record['elapsedMs'] < host['clearanceReviewMs']), 'v2_first_lookup_time_invalid')

    decisions = before.get('captureDecisions')
    _require(isinstance(decisions, list) and (len(decisions) >= 3 if running else len(decisions) == 4),
             'v2_lookup_decisions_required')
    frames = [[d['frameId'], d['nearFrameId']] for d in decisions]
    _require(all(isinstance(f, str) and f for ids in frames for f in ids)
             and len({f for ids in frames for f in ids}) == 2*len(frames), 'v2_lookup_frames_changed')
    _expect(host, 'v2_lookup_frames_changed', admissionPairs=frames[:2], alignedPoseAdmissions=[frames[:2]])
    clocks = ('extClock', 'nearClock')
    admitted = min(decisions[1][k]['sourceEarliest'] for k in clocks)
    deadline = admitted + .69
    reserve = host['dispatchVisualRemainingMs']
    _require(finite(reserve) and 400 <= reserve <= 690
             and checks[-1]['offConfirmedAt'] <= deadline-reserve/1000 <= pause
             and trace[0]['at'] < deadline, 'v2_lookup_deadline_changed')
    if not running:
        _require(trace[-1]['at'] < deadline, 'v2_lookup_deadline_changed')
        for sample in trace:
            _expect(sample, 'v2_lookup_feedback_changed', postAckPair=False, frames=frames[1],
                    modelReason=reason, visualDeadline=deadline)
    for i, decision in enumerate(decisions):
        active = i >= 2
        _expect(decision, 'v2_lookup_decision_changed', action=label, modelAction=label,
                activeCommandId=row['commandId'] if active else None, activeAcknowledgedAt=ack if active else None,
                candidateVerifiedOffAt=boundary, unsafeMotionCommandId=None, closeCommandId=None,
                reason='visual_continue' if active else reason)
        at = decision['decidedAt']
        dissent = decision['lastDissent']
        _require(isinstance(dissent, dict) and (not wrist or label in dissent), 'v2_lookup_decision_changed')
        _require(not decision.get('fault') and decision.get('motionDecision') == ('continue' if active else None)
                 and usable(decision, ack if active else boundary, at, .69, .69)
                 and (active or usable(decision, boundary, checks[-1]['offConfirmedAt'], .69, .69))
                 and ((running or trace[-1]['at'] < at) and at < before['afterDisarm']['at'] if active else at <= paused)
                 and all(finite(t) and 0 <= t <= admitted for t in
                         (decision['lastUnsafeHold'], dissent.get(label, 0))),
                 'v2_lookup_decision_changed')
        if i:
            previous = decisions[i-1]
            _require(previous['decidedAt'] < at and all(
                previous[k]['sourceLatest'] < decision[k]['sourceEarliest'] for k in clocks),
                'v2_lookup_decision_time_invalid')
            fields = ('frameId', 'nearFrameId', 'extClock', 'nearClock', 'activeCommandId', 'action', 'reason',
                      'candidateVerifiedOffAt', 'closeCommandId', 'features')
            saved = decision['previousPair']
            _require(isinstance(saved, dict) and all(k in saved and k in previous for k in fields)
                     and all(saved.get(k) == previous.get(k) for k in ('nearObservationMode', 'sideObservationMode'))
                     and digest([saved[k] for k in fields]) == digest([previous[k] for k in fields]),
                     'v2_lookup_frames_changed')
    _require(VisualControl._independent(decisions[0], decisions[1]), 'v2_lookup_frames_changed')
    if not wrist:
        _verify_descent_decisions(decisions, ack, release, deadline)
    if running:
        _verify_descent_feedback(host, decisions, ack)


def verify_cancel(row, before, record, cursor):
    """조회 실패 시에는 취소 응답만 원장에 남는다. 실행 기록과 DISARM 직후의 전체 출력을 별도로 대조한다."""
    if record['motor'] == 2:
        # 정비 시 과거에 검증한 상승 명령만 인정한다. 이후 계획 변경과 분리한다.
        _expect(record, 'v2_lookup_wrist_up_required', motor=2, requestedPwm=178, durationMs=1200)
        label = 'wrist/up'
    else:
        _expect(record, 'v2_lookup_cancel_m3_required', motor=3)
        label = 'elbow/up' if record['requestedPwm'] < 0 else 'elbow/down'
    host, disarmed = before.get('hostAction'), before.get('afterDisarm')
    _expect(host, 'v2_lookup_host_required', actionLabel=label)
    failure = row['result'].get('lookupFailure')
    _require(isinstance(failure, dict), 'v2_lookup_timeout_required')
    us, poll = failure.get('elapsedUs'), failure.get('poll')
    # 실물 V2 경로의 ActionLookupWorker 제한은 160 ms, 실행기의 최대 조회 수는 200회다.
    _require(type(poll) is int and 1 <= poll <= 200
             and type(us) is int and 160_000 <= us <= (record['elapsedMs']+1)*1000, 'v2_lookup_time_invalid')
    # 본문 수신 후 전체 조회 기한을 넘긴 경우도 취소 근거로만 대조한다.
    # 늦은 응답은 사용하지 않고 같은 부팅에서 다시 읽은 단말 기록을 검증한다.
    cause, stage = failure.get('cause'), failure.get('stage')
    if (cause, stage) == ('over_budget', 'validate'):
        _expect(record, 'v2_lookup_descent_required', motor=3, requestedPwm=178, durationMs=1100)
        _require(poll > 1, 'v2_lookup_descent_required')
    else:
        _expect(failure, 'v2_lookup_timeout_required', cause='deadline', stage='headers')

    # 모니터가 실제로 ACK 이후 이 명령을 관찰했는지 검사한다. 누락된 취소 왕복 시각을 추정하지 않는다.
    trace = host.get('motionFeedback')
    _require(isinstance(trace, list) and trace, 'v2_lookup_ack_required')
    created, expires = row['request']['createdMonotonic'], row['expiresAt']
    pause, ack, end = host['gripperPauseConfirmedAt'], trace[0]['acknowledged'], disarmed['at']
    _require(all(map(finite, (created, expires, pause, ack, end)))
             and 0 <= created <= pause < expires and pause <= ack < end
             and (end-pause)*1000 >= record['elapsedMs']-1
             and (end-ack)*1_000_000+1 >= us, 'v2_lookup_time_invalid')
    previous = ack
    pairs = set()
    for sample in trace:
        _expect(sample, 'v2_lookup_feedback_changed', acknowledged=ack, decision='continue',
                unsafeHoldSinceAdmission=False, effectiveAction=label, modelAction=label)
        _require(finite(sample['at']) and previous <= sample['at'] <= end
                 and type(sample['postAckPair']) is bool, 'v2_lookup_time_invalid')
        previous = sample['at']
        if sample['postAckPair']:
            _expect(sample, 'v2_lookup_feedback_changed', activeCommandId=row['commandId'],
                    activeAcknowledgedAt=ack, reason='visual_continue')
            frames = sample['frames']
            _require(isinstance(frames, list) and len(frames) == 2
                     and all(isinstance(f, str) and f for f in frames) and frames[0] != frames[1],
                     'v2_lookup_feedback_changed')
            pairs.add(tuple(frames))
        else:
            _expect(sample, 'v2_lookup_feedback_changed', reason='awaiting_post_ack_pair',
                    activeCommandId=None, activeAcknowledgedAt=None)
    _expect(host, 'v2_lookup_feedback_changed', observedRunningPairs=len(pairs))
    # 각 조회를 시작하기 전에 적어도 한 번 피드백을 확인한다. 실패한 조회도
    # 해당 순번의 가장 이른 검사 이후 시작해 제어기 취소 전에 끝나야 한다.
    _require(len(trace) >= poll and (trace[poll-1]['at']-ack)*1_000_000+us
             <= (record['elapsedMs']+1)*1000, 'v2_lookup_time_invalid')
    _require((previous-ack)*1000 <= record['elapsedMs']+1, 'v2_lookup_ack_required')
    if requires_dispatch_history(row):
        _verify_before_first_pair(row, before, record, cursor)
    else:
        _require(pairs and 'captureDecisions' not in before, 'v2_first_lookup_required')
    return dict(cause=cause, stage=stage, poll=poll, elapsedUs=us)

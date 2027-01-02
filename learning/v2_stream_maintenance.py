"""왕복 시각을 보존한 HTTP·MBR1 조회 실패 뒤 확인된 HTTP 취소를 재검증한다. 장치 호출과 원장 쓰기는 없다."""
from types import SimpleNamespace

from learning.action_execution import SEQUENCE_V2, _stream_capacity, finite
from learning.action_journal import digest
from learning.dual_view_policy import ACTIONS, VisualControl, stable_sequence_pair, usable
from learning.joint_timing import ONSET_MS, PREEMPTIVE_PROFILE, SIDE_PROFILE, check_joint_timing, pulse_timing
from learning.m3_maintenance import _expect, _hex, _require
from learning.v2_lookup_maintenance import verify_host_result
from learning.v2_read_stream import BUDGET, check_owners
from learning.whole_arm_release import fresh_pair_after


def _profile(label, command):
    motor, sign = ACTIONS[label]
    _expect(command, 'stream_profile_changed', kind='pulse', motor=motor,
            pwm=sign*(204 if label == 'base/right' else 178),
            durationMs=pulse_timing(label)['durationMs'])


def check_stream_plan(plan, profiles):
    """실물에서 복구 근거를 만들 수 있는 양안 접근 형식만 허용한다."""
    _require(plan.get('jointTiming') in (SIDE_PROFILE, PREEMPTIVE_PROFILE)
             and all(plan.get(k) is True for k in ('poseAwareCandidates', 'ackAlignedGripperCapture',
                                                   'overlapPoseWithCapture', 'asyncActionLookup'))
             and plan.get('maxAge') == plan.get('maxSkew') == .69
             and plan.get('minDispatchVisualReserve') == .4
             and plan.get('captureStorage') == 'local'
             and plan.get('recoverCancelledReads', False) is False
             and 'responsePolicy' in plan and set(profiles) == set(ONSET_MS)
             and not any(k in plan for k in ('gripperSerial', 'tableGrip', 'phase1M3Pilot',
                                              'm3Agreement', 'lateralOnlyTrial', 'developmentPick')),
             'unsupported_stream_plan')
    for label, item in profiles.items():
        _profile(label, item['command'])


def http_receipts_enabled(plan, profiles):
    """기존 6방향 양안 V4·V10 실행만 새 HTTP 영수증을 남긴다."""
    if (plan.get('controllerProfile') != SEQUENCE_V2 or plan.get('v2ReadStream', False) is not False
            or plan.get('useDevicePoseLimits') is not True or 'm3ApproachMeasurement' in plan):
        return False
    try:
        check_stream_plan(plan, profiles)
        check_joint_timing(plan, profiles)
    except (KeyError, TypeError, ValueError):
        return False
    return True


def _bounds(row, record, disarmed, host, cursor, *, http):
    result = row['result']
    start, stop = result['startHostBounds'], result['cancelHostBounds']
    clock = start['clockId']
    _require(_hex(clock, 32), 'stream_clock_invalid')
    for times, method in ((start, 'submit_round_trip'), (stop, 'cancel_round_trip')):
        _expect(times, 'stream_bounds_changed', clockId=clock, method=method, evidenceRef='host-journal:causal-http')
        _require(set(times) == {'clockId', 'method', 'evidenceRef', 'earliest', 'latest'}, 'stream_bounds_changed')
    failure = result['lookupFailure']
    begin, end, poll = failure['startedAt'], failure['failedAt'], failure['poll']
    ack = start['latest']
    order = [row['request']['createdMonotonic'], host['gripperPauseConfirmedAt'], start['earliest'],
             ack, host['gripperReleaseAfterAckAt'], begin, end, stop['earliest'], stop['latest'], disarmed['at']]
    _require(all(map(finite, order)) and 0 <= order[0] and order == sorted(order)
             and start['earliest'] < row['expiresAt'] and start['earliest'] < ack
             and stop['earliest'] < stop['latest'] and type(poll) is int and 1 <= poll <= 200,
             'stream_clock_invalid')
    # 제어기 시작과 종료는 각각 독립된 HTTP 왕복 안에 있어야 한다.
    elapsed = record['elapsedMs']
    _require(begin >= ack + .05 and (stop['earliest']-ack)*1000 <= elapsed+1 and
             (stop['latest']-start['earliest'])*1000 >= elapsed-1, 'stream_impossible_duration')
    expected = dict(stage='http-v2' if http else 'mbr1',
                    cause='deadline' if end >= begin+BUDGET else 'unverified',
                    poll=poll, startedAt=begin, failedAt=end, elapsedUs=int((end-begin)*1e6))
    if http and 'http' in failure:
        # worker가 기한 안에 보낸 진단만 선택적으로 보관한다. 원문·주소·예외 문자열은 거부한다.
        from learning.action_lookup_worker import _CAUSES, _STAGES
        receipt = failure['http']
        _require(isinstance(receipt, dict) and set(receipt) == {'stage', 'cause', 'elapsedUs'}
                 and receipt['cause'] in _CAUSES and receipt['stage'] in _STAGES
                 and type(receipt['elapsedUs']) is int and 0 <= receipt['elapsedUs'] <= expected['elapsedUs']+1,
                 'stream_http_receipt_changed')
        expected['http'] = receipt
    identity = dict(ordinal=record['ordinal'], startedAtMs=record['startedAtMs'])
    verify_host_result(row, host, record, cursor, expected,
                       startHostBounds=start, cancelHostBounds=stop,
                       **{'lookupAck' if http else 'streamAck': identity})
    return ack, begin, end, poll


def _review_time(label, last):
    if label == 'elbow/up' and last['reason'] == 'clear_before_descent':
        return ONSET_MS[label]
    if label in ('elbow/down', 'wrist/down') and (
            last['features']['sy'] >= -35 or last['reason'] in ('wrist_reentry', 'shoulder_reentry')):
        return ONSET_MS[label]
    return None


def _observations(host, decisions, ack, begin, end, poll, disarmed_at, created, timing):
    label = host['actionLabel']
    boundary, paused, pause = host['offConfirmedAt'], host['gripperPausedAt'], host['gripperPauseConfirmedAt']
    checks = host['startPoseChecks']
    angles = [c['shoulderDeg'] for c in checks]
    times = [t for c in checks for t in (c['queryStartedAt'], c['offConfirmedAt'])]
    _require(len(checks) >= 2 and all(map(finite, [boundary, paused, *angles, *times]))
             and 0 <= boundary and 0 <= times[0] and times == sorted(times)
             and times[1] <= created <= times[2] and created <= paused <= times[-1] <= pause
             and 0 < min(angles) <= max(angles) < 360
             and max(angles)-min(angles) <= .4, 'stream_pose_changed')
    if 'dispatchRefresh' in host:
        refresh = host['dispatchRefresh']
        _require(refresh.get('offConfirmedAt') == boundary and 'reason' not in refresh
                 and boundary in times[3:-2:2] and boundary <= paused
                 and refresh['expiredPairs'] != host['admissionPairs'], 'stream_refresh_changed')
    else:
        _require(boundary <= times[0], 'stream_pose_changed')
    _require(isinstance(decisions, list) and len(decisions) >= 2, 'stream_missing_admission')
    ids = [(d['frameId'], d['nearFrameId']) for d in decisions]
    _require(all(isinstance(v, str) and v for pair in ids for v in pair)
             and len({v for pair in ids for v in pair}) == 2*len(ids)
             and host['admissionPairs'] == host['alignedPoseAdmissions'][-1] == list(map(list, ids[:2])),
             'stream_frames_changed')
    first, last = decisions[:2]
    _require(timing in (SIDE_PROFILE, PREEMPTIVE_PROFILE), 'stream_profile_changed')
    catalog = SimpleNamespace(timings={
        'elbow/up': dict(clearanceReviewMs=440, preemptiveClearance=timing == PREEMPTIVE_PROFILE),
        'wrist/down': dict(nearReviewMs=510)})
    _require(VisualControl._independent(first, last) and stable_sequence_pair(catalog, first, last),
             'stream_admission_changed')
    deadline = min(last[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + .69
    reserve = host['dispatchVisualRemainingMs']
    _require(finite(reserve) and 400 <= reserve <= 690 and times[-1] <= deadline-reserve/1000 <= pause,
             'stream_reserve_changed')
    for i, vote in enumerate(decisions):
        at = vote['decidedAt']
        active = i >= 2
        _expect(vote, 'stream_observation_changed', candidateVerifiedOffAt=boundary,
                activeCommandId=host['commandId'] if active else None,
                activeAcknowledgedAt=ack if active else None, closeCommandId=None)
        _require(finite(at) and at < disarmed_at, 'stream_observation_changed')
        if not active:
            _require(at <= paused and usable(vote, boundary, at, .69, .69)
                     and usable(vote, boundary, times[-1], .69, .69)
                     and vote['action'] == vote['modelAction'] == label and not vote.get('fault')
                     and vote.get('unsafeMotionCommandId') is None, 'stream_observation_changed')
        elif not usable(vote, ack, at, .69, .69):
            # 조회 실패 뒤 판독된 지연 쌍은 보류 기록으로만 보존한다.
            # 아래 재생은 모든 소비 시각을 end 이하로 제한하므로 이 쌍을 사용할 수 없다.
            unsafe = vote.get('lastUnsafeHold')
            _require(end < at and fresh_pair_after(vote, ack, at) and vote['action'] == 'hold'
                     and vote.get('unsafeMotionCommandId') == host['commandId'] and finite(unsafe)
                     and min(vote[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) <= unsafe <= at,
                     'stream_observation_changed')
        if i:
            prior = decisions[i-1]
            from learning.dual_view_capture import _previous_vote
            short = _previous_vote(prior, measure_m3=False, session=None, response=True,
                                   sequence_v2=True, candidates=True, agreement=False)
            _require(prior['decidedAt'] < at and all(prior[k]['sourceLatest'] < vote[k]['sourceEarliest']
                                                     for k in ('extClock', 'nearClock'))
                     and digest(short) == digest(vote['previousPair']),
                     'stream_pair_chain_changed')

    # 실행기가 실제로 읽은 판독만 재생한다. 미수신·늦은 영상은 지속 근거로 세지 않는다.
    trace = host['motionFeedback']
    _require(isinstance(trace, list) and len(trace) >= poll and trace[poll-1]['at'] <= begin,
             'stream_poll_changed')
    review = _review_time(label, last)
    _require(host.get('earlyReviewMs') == review
             and host.get('clearanceReviewMs') == (review if label == 'elbow/up' else None),
             'stream_review_changed')
    now, sample = pause, last
    replay = []
    control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
    feedback = control.feedback(label, boundary, replay, admitted_pair=last, sequence_v2=True,
                                near_review_ms=review, edge_review=timing == PREEMPTIVE_PROFILE)
    observed = set()
    previous = host['gripperReleaseAfterAckAt']
    for saved in trace:
        now = saved['at']
        frames = tuple(saved['frames'])
        _require(finite(now) and previous <= now <= end and frames in ids[1:], 'stream_trace_changed')
        current = decisions[ids.index(frames)]
        _require(sample['decidedAt'] <= current['decidedAt'] <= now, 'stream_trace_changed')
        previous, sample = now, current
        _require(feedback(host, ack) == 'continue' and digest(replay[-1]) == digest(saved),
                 'stream_feedback_changed')
        if saved['postAckPair']:
            observed.add(frames)
    _expect(host, 'stream_pair_count_changed', observedRunningPairs=len(observed))


def verify_timed_cancel(row, before, record, cursor):
    """시각을 기록한 두 조회 경로 모두 ACK·기한·취소·실제 영상 소비를 대조한다."""
    host, disarmed = before['hostAction'], before['afterDisarm']
    boot, label = record['bootId'], host['actionLabel']
    _require(label in ONSET_MS, 'stream_identity_changed')
    _profile(label, row['request']['action'])
    http = row['result']['lookupFailure']['stage'] == 'http-v2'
    profile, other = ('lookupProfile', 'streamProfile') if http else ('streamProfile', 'lookupProfile')
    _require(profile in host and other not in host, 'stream_profile_changed')
    if http:
        _stream_capacity(row['request']['action'], row['result']['outputBaseline'])
    _require(digest(disarmed['terminalRecord']) == digest(before['terminalRecord']), 'stream_disarm_changed')
    for item in (disarmed, before):
        check_owners(item['owners'], boot)
    ack, begin, end, poll = _bounds(row, record, disarmed, host, cursor, http=http)
    _observations(host, before['captureDecisions'], ack, begin, end, poll, disarmed['at'],
                  row['request']['createdMonotonic'], host[profile])

"""미결 원행과 순서대로 이어진 M3 취소 기록을 대조한다. 새 구동을 승인하지 않는다."""
from learning.action_execution import (M3_OUTPUT_CUTOFF_MS, M3_OUTPUT_PWM, BoundedActionExecutor,
                                       _action_evidence, checked_record, finite, selected_outputs)
from learning.action_journal import digest, validate_row
from learning.m3_maintenance import AFTER_SCHEMA, _expect, _hex, _idle, _require, _uint, _uptime
from learning.m3_trial import (RECOVERY_PURPOSE, RETURN_PURPOSE, SAMPLE_PURPOSE,
                               verify_current_view, verify_isolated_trial, verify_pose,
                               verify_recovery_trial, verify_return_trial, verify_sample_trial)


def _post_reads(events, request, host):
    """DISARM 후 상태와 출력, 단일 기록, 다시 읽은 상태의 순서를 확인한다."""
    reads = events['after']
    paths = ('/collection_status', '/action_outputs', '/actions', '/actions', '/collection_status')
    _require(isinstance(reads, list) and len(reads) == len(paths), 'm3_return_reads_missing')
    previous = events['disarmAttempt']
    lookup = {k: request[k] for k in ('bootId', 'commandId')}
    for i, (read, path) in enumerate(zip(reads, paths)):
        _expect(read, 'm3_return_read_invalid', device='controller', method='GET', hostClockId=host,
                status=200, path=path, query=lookup if i == 3 else {})
        _require('error' not in read and isinstance(read['json'], dict) and _hex(read['sha256'], 64)
                 and _uint(read['bytes']) and read['bytes'] > 0
                 and read['headers']['content-length'] == str(read['bytes'])
                 and read['headers']['content-type'] == 'application/json', 'm3_return_body_invalid')
        times = [read[k] for k in ('requestStartedMonotonic', 'headersAvailableMonotonic',
                                   'bodyReadCompletedMonotonic', 'receivedMonotonic')]
        _require(all(map(finite, times)) and previous <= times[0] and times == sorted(times),
                 'm3_return_read_order_invalid')
        previous = times[-1]
    duration = previous - reads[0]['requestStartedMonotonic']
    _require(0 < duration <= 4, 'm3_return_reads_expired')
    return duration, [r['json'] for r in reads]


def _recovery_pairs(events, request, start, cancel):
    """최초 상승 관측 자체를 확인한다. 이후 촬영에 남은 같은 중단 사유는 증거가 아니다."""
    from learning.dual_view_policy import usable
    from learning.m3_feedback import earliest, validate_pair
    from learning.m3_pose_return_vision import REGISTERED, baseline, check_motion
    session, ref = events['session'], events['reference']
    idle = digest(ref['idleReference'])
    _require(digest(events['idleReference']) == idle, 'm3_recovery_reference_changed')
    cid, ack = request['commandId'], start['latest']
    ids = {'frameId': set(), 'nearFrameId': set()}
    previous = None

    def normal(pair, boundary, now, *, active=False):
        nonlocal previous
        validate_pair(pair, boundary, now, session, previous, cid if active else None, ack if active else None)
        features = pair['features']
        _require(digest(features['idleReference']) == idle and 'trackingFailure' not in pair
                 and not pair.get('evidenceOnly') and features['sideMode'] == (REGISTERED if active else ref['sideMode'])
                 and (previous is None or previous['decidedAt'] < pair['decidedAt']),
                 'm3_recovery_pair_changed')
        for key in ids:
            _require(pair[key] not in ids[key], 'm3_recovery_pair_reused')
            ids[key].add(pair[key])
        previous = pair

    for name, boundary, end in (('entry', events['idleBoundary'], events['armAttempt']),
                                ('start', events['armAttempt'], start['earliest'])):
        pairs = events[name]
        _require(isinstance(pairs, list) and len(pairs) == 4, 'm3_recovery_four_pairs_required')
        for pair in pairs:
            normal(pair, boundary, pair['decidedAt'])
            _require(pair['decidedAt'] <= end, 'm3_recovery_pair_time_changed')
        middle = baseline([p['features'] for p in pairs])
        if name == 'start':
            _require(digest(middle) == digest(ref), 'm3_recovery_reference_changed')

    # 제출 당시의 마지막 쌍은 시작 4쌍 중 마지막과 같을 수도 있다.
    dispatch, trace = events['dispatchPair'], events['trace']
    if digest(previous) != digest(dispatch):
        normal(dispatch, events['armAttempt'], start['earliest'])
    prior = dispatch['previousPair']
    validate_pair(prior, events['armAttempt'], start['earliest'], session)
    validate_pair(dispatch, events['armAttempt'], start['earliest'], session, prior)
    # 직전 쌍은 시작 묶음에 포함될 수 있다. 이후의 활성·중단 쌍과는 겹치면 안 된다.
    for key in ids:
        ids[key].add(prior[key])
    delta = dispatch['features']
    baseline([ref, prior['features'], delta])
    check_motion(ref, delta, prior['features'])
    deadline, accepted = earliest(dispatch) + .69, ack
    _require(deadline - start['earliest'] >= .4, 'm3_dispatch_reserve_missing')
    _require(isinstance(trace, list) and ack < deadline, 'm3_recovery_trace_changed')
    for item in trace:
        pair, at = item['pair'], item['acceptedAt']
        normal(pair, ack, at, active=True)
        features = pair['features']
        _require(accepted < at < deadline and features['anchorFrameId'] == dispatch['frameId']
                 and features['anchorX'] == dispatch['features']['anchorX'], 'm3_recovery_trace_changed')
        delta = check_motion(ref, features, delta)
        _require(digest(delta) == digest(item['delta']), 'm3_recovery_delta_changed')
        deadline, accepted = earliest(pair) + .69, at
    last = events['lastPair']
    _require(digest(previous) == digest(last) and finite(events['feedbackDeadline'])
             and events['feedbackDeadline'] == deadline, 'm3_recovery_trace_changed')

    fault, received = events['failurePair'], events['failureReceivedAt']
    _expect(fault, 'm3_recovery_fault_changed', session=session, action='hold', reason='m3_tracking_failed',
            activeCommandId=cid, activeAcknowledgedAt=ack, fault=True, evidenceOnly=True,
            controlEligible=False, trainingEligible=False)
    _expect(fault['trackingFailure'], 'm3_recovery_first_fault_missing', commandId=cid,
            frameId=fault['frameId'], nearFrameId=fault['nearFrameId'], reason='m3_return_rise_observed')
    _require('features' not in fault and finite(received) and finite(fault['decidedAt'])
             and last['decidedAt'] < fault['decidedAt'] <= received <= cancel['earliest']
             and accepted <= received < deadline
             and usable(fault, ack, fault['decidedAt'], .69, .69) and usable(fault, ack, received, .69, .69),
             'm3_recovery_fault_time_changed')
    for key, clock in (('frameId', 'extClock'), ('nearFrameId', 'nearClock')):
        _require(isinstance(fault[key], str) and fault[key] and fault[key] not in ids[key]
                 and last[clock]['sourceLatest'] < fault[clock]['sourceEarliest'],
                 'm3_recovery_fault_reused')


def _cancelled(row, events, request, purpose):
    """제어기 취소 확인과 영상 계측 실패를 별개의 결과로 보존한다."""
    result = row['result']
    rise = purpose in (RETURN_PURPOSE, RECOVERY_PURPOSE)
    abort = 'm3_tracking_failed_m3_return_rise_observed' if rise else 'm3_camera_lost'
    cursor = 23 if rise else 28
    lookup = rise
    if purpose == SAMPLE_PURPOSE:
        # 세 번째 실측은 목표 출력까지 도달한 뒤 표식 판독 실패로 취소된 기록이다.
        abort = 'm3_tracking_failed_m3_sample_marker_changed'
        lookup = True
        _expect(events, 'm3_sample_status_changed', outputWindowVerified=False, sampleStatus='incomplete')
        ref = events['reference']
        _expect(ref, 'm3_sample_reference_changed', sideMode='m3_sample_start', pairCount=4)
        _expect(ref['idleReference'], 'm3_sample_reference_changed', session=events['session'],
                boot=request['bootId'])
        _require(isinstance(events['session'], str) and events['session']
                 and _hex(ref['idleReference']['firstGraySha256'], 64)
                 and _hex(ref['idleReference']['pairsSha256'], 64)
                 and finite(ref['background']['cornerDrift']) and 0 <= ref['background']['cornerDrift'] < .5
                 and ref['background']['firstGraySha256'] == ref['idleReference']['firstGraySha256']
                 and digest(events['idleReference']) == digest(ref['idleReference']),
                 'm3_sample_reference_changed')
    elif purpose == RECOVERY_PURPOSE:
        # 새 상승은 영상의 첫 변화에 취소한다. 램프 길이나 조회 진행 여부를 예측하지 않는다.
        cursor, lookup = events['cursor'], result['lookupOutstandingAtCancel']
        _require(_uint(cursor) and 11 <= cursor <= 28 and type(lookup) is bool,
                 'm3_recovery_output_missing')
        verify_current_view(events['reference'], events['session'], request['bootId'], returning=True)
        _expect(events['reference'], 'm3_recovery_reference_changed', pairCount=4)
    _expect(events, 'm3_return_disarm_unverified', disarmed=True, verifiedOff=True, cursor=cursor,
            autonomous=False, measurementVerified=False, trainingEligible=False,
            captureExit='capture_process_failed', abort='ValueError ' + abort)
    _require(events['error'] == 'ValueError'
             and digest(events['result']) == digest(result), 'm3_return_result_changed')
    action = result['action']
    expected = BoundedActionExecutor._result(
        request['commandId'], 'known_terminal', 'controller_output_off', True, action=action,
        cancelAttempted=True, cancelConfirmed=True, lookupOutstandingAtCancel=lookup,
        cancelHostBounds=result['cancelHostBounds'])
    _require(digest(result) == digest(expected), 'm3_return_cancellation_unverified')
    record = checked_record(action['record'], request)
    _expect(record, 'm3_return_record_invalid', state='cancelled', reason='cancelled', ordinal=1,
            outputOff=True, overrunMs=0, targetReached=False)
    start, cancel, off = action['startHostBounds'], result['cancelHostBounds'], action['outputOffHostBounds']
    host = start['clockId']
    _require(_hex(host, 32), 'm3_return_clock_invalid')
    for bound, method in ((start, 'submit_round_trip'), (cancel, 'cancel_round_trip'),
                          (off, 'terminal_round_trip')):
        _expect(bound, 'm3_return_clock_mismatch', clockId=host, method=method,
                evidenceRef='host-journal:causal-http')
    arm, created, expiry = events['armAttempt'], row['request']['createdMonotonic'], row['expiresAt']
    times = [arm, created, start['earliest'], start['latest'], cancel['earliest'], cancel['latest'],
             events['disarmAttempt']]
    _require(all(map(finite, times)) and finite(expiry) and 0 <= arm and times == sorted(times)
             and start['earliest'] < expiry == created + 20
             and finite(off['earliest']) and finite(off['latest'])
             and off['earliest'] == start['earliest'] and off['latest'] == cancel['latest']
             and (cancel['earliest'] - start['latest'])*1000 - 2 <= record['elapsedMs']
             <= (cancel['latest'] - start['earliest'])*1000 + 2, 'm3_return_dispatch_time_invalid')
    if purpose == RECOVERY_PURPOSE:
        _recovery_pairs(events, request, start, cancel)
    return record, host


def _evidence(row, request, events, current):
    review = row['request']['m3Review']
    baseline, purpose = review['current'], review.get('purpose')
    boot = request['bootId']
    record, host = _cancelled(row, events, request, purpose)
    cursor = events['cursor']
    elapsed, (first, log, cap, terminal, last) = _post_reads(events, request, host)
    _require(digest(terminal) == digest(dict(record, taskSuccess=None, visuallySettled=None))
             and digest(record) == digest(events['postRecord']), 'm3_return_record_changed')
    _expect(current, 'm3_return_schema_invalid', schemaVersion=AFTER_SCHEMA)
    duration = current['readDurationSeconds']
    _require(finite(duration) and 0 < duration <= 4, 'm3_return_reads_expired')
    expected = digest(dict(baseline['capability'], recordCount=1))
    _require(all(digest(c) == expected for c in (cap, events['postCapability'],
                 current['initialCapability'], current['capability'])), 'm3_return_capability_changed')
    _require(digest(log) == digest(current['outputs']) and len(log['entries']) == cursor
             and digest(dict(log, entries=log['entries'][:5])) == digest(baseline['outputs']),
             'm3_return_outputs_changed')
    output = selected_outputs(log, record, dict(baseline['outputs'], verifiedOffSequence=5),
                              allow_rolled_history=True)
    action = row['result']['action']
    # 첫 5개 초기 OFF와 마지막 5축 동기 OFF를 뺀 정확한 램프 길이로 끝 출력을 확인한다.
    expected_peak = min(10 * (cursor - 10), M3_OUTPUT_PWM) * (-1 if request['pwm'] < 0 else 1)
    _require(digest(action) == digest(_action_evidence(request, record, output, action['startHostBounds'],
                                                       action['outputOffHostBounds']))
             and log['entries'][-6]['pwm'] == expected_peak
             and log['entries'][-6]['atMs'] < log['entries'][-3]['atMs']
             and record['elapsedMs'] < M3_OUTPUT_CUTOFF_MS, 'm3_return_peak_or_stop_unverified')
    armed = events['preflight']
    pre = _idle(armed, boot, 5, state='ARMED')
    statuses = (first, last, current['initialStatus'], current['outputStatus'])
    post, final, now, end = [_idle(s, boot, cursor) for s in statuses]
    first_get, last_get = events['after'][0], events['after'][-1]
    # 두 상태 응답은 제출·취소 각각의 왕복 구간과 모두 양립해야 한다.
    for bounds, origin, reason in (
            (row['result']['cancelHostBounds'], record['endedAtMs'], 'm3_return_cancel_time_invalid'),
            (action['startHostBounds'], record['startedAtMs'], 'm3_return_start_time_invalid')):
        for read, uptime in ((first_get, post), (last_get, final)):
            lower = read['requestStartedMonotonic'] - bounds['latest']
            upper = read['receivedMonotonic'] - bounds['earliest']
            _require(round(lower*1000, 6) - 2 <= uptime - origin <= round(upper*1000, 6) + 2, reason)
    gap = last_get['requestStartedMonotonic'] - first_get['receivedMonotonic']
    _require(final - post >= round(gap*1000, 6) - 2, 'm3_return_read_gap_invalid')
    _uptime(post, final, elapsed)
    _uptime(now, end, duration)
    _require(baseline['outputStatus']['uptimeMs'] < pre <= record['startedAtMs']
             < record['endedAtMs'] <= post and final < now, 'm3_return_epoch_changed')
    verify_pose(review['before' if purpose is None else 'poseReference'], armed, *statuses)


def verify_return_before(rows, resolutions, before):
    """원장과 같은 부팅의 두 정지 증거를 검사하고 이전 하강 요청의 사본만 반환한다."""
    return _verify_before(rows, resolutions, before, verify_isolated_trial)


def verify_sample_before(rows, resolutions, before):
    """이전 상승까지 대조한다. 미결, 하강, 상승 이후 새 제안이 있으면 사용할 수 없다."""
    return _verify_before(rows, resolutions, before, verify_return_trial)


def verify_recovery_before(rows, resolutions, before):
    """기존 세 번의 취소와 마지막 하강 부팅의 정지 기록을 대조한다."""
    return _verify_before(rows, resolutions, before, verify_sample_trial)


def verify_resample_before(rows, resolutions, before):
    """새 자세 상승이 관측되어 취소된 경우에만 그 부팅의 정지 기록을 대조한다."""
    return _verify_before(rows, resolutions, before, verify_recovery_trial)


def _verify_before(rows, resolutions, before, verify):
    try:
        _require(isinstance(rows, list) and len(rows) >= 2 and isinstance(resolutions, dict)
                 and digest(rows) == before['snapshotSha256']
                 and digest(resolutions) == before['resolutionSnapshotSha256'],
                 'm3_return_snapshot_changed')
        row = rows[-1]
        request = verify(rows[:-1], resolutions, row['request']['m3Review'])
        _require(row['phase'] == 'known_terminal' and row['commandId'] not in resolutions
                 and digest(validate_row(row)) == digest(request), 'm3_return_prior_command_changed')
        _evidence(row, request, before['events'], before['current'])
        return request
    except (AttributeError, KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError('m3_return_invalid') from exc

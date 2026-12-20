"""미결 원행과 그 뒤의 취소된 M3 하강을 대조한다. 새 구동을 승인하지 않는다."""
from learning.action_execution import (M3_OUTPUT_CUTOFF_MS, BoundedActionExecutor, _action_evidence, checked_record,
                                       finite, selected_outputs)
from learning.action_journal import digest, validate_row
from learning.m3_maintenance import AFTER_SCHEMA, _expect, _hex, _idle, _require, _uint, _uptime
from learning.m3_trial import verify_isolated_trial, verify_pose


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


def _cancelled(row, events, request):
    """제어기 취소 확인과 영상 계측 실패를 별개의 결과로 보존한다."""
    result = row['result']
    _expect(events, 'm3_return_disarm_unverified', disarmed=True, verifiedOff=True, cursor=28,
            autonomous=False, measurementVerified=False, trainingEligible=False,
            captureExit='capture_process_failed', abort='ValueError m3_camera_lost')
    _require(events['error'] == 'ValueError'
             and digest(events['result']) == digest(result), 'm3_return_result_changed')
    action = result['action']
    expected = BoundedActionExecutor._result(
        request['commandId'], 'known_terminal', 'controller_output_off', True, action=action,
        cancelAttempted=True, cancelConfirmed=True, lookupOutstandingAtCancel=False,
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
    return record, host


def _evidence(row, request, events, current):
    baseline = row['request']['m3Review']['current']
    boot = request['bootId']
    record, host = _cancelled(row, events, request)
    elapsed, (first, log, cap, terminal, last) = _post_reads(events, request, host)
    _require(digest(terminal) == digest(dict(record, taskSuccess=None, visuallySettled=None))
             and digest(record) == digest(events['postRecord']), 'm3_return_record_changed')
    _expect(current, 'm3_return_schema_invalid', schemaVersion=AFTER_SCHEMA)
    duration = current['readDurationSeconds']
    _require(finite(duration) and 0 < duration <= 4, 'm3_return_reads_expired')
    expected = digest(dict(baseline['capability'], recordCount=1))
    _require(all(digest(c) == expected for c in (cap, events['postCapability'],
                 current['initialCapability'], current['capability'])), 'm3_return_capability_changed')
    _require(digest(log) == digest(current['outputs']) and len(log['entries']) == 28
             and digest(dict(log, entries=log['entries'][:5])) == digest(baseline['outputs']),
             'm3_return_outputs_changed')
    output = selected_outputs(log, record, dict(baseline['outputs'], verifiedOffSequence=5),
                              allow_rolled_history=True)
    action = row['result']['action']
    _require(digest(action) == digest(_action_evidence(request, record, output, action['startHostBounds'],
                                                       action['outputOffHostBounds']))
             and log['entries'][22]['pwm'] == 178
             and log['entries'][22]['atMs'] < log['entries'][25]['atMs']
             and record['elapsedMs'] < M3_OUTPUT_CUTOFF_MS, 'm3_return_peak_or_stop_unverified')
    armed = events['preflight']
    pre = _idle(armed, boot, 5, state='ARMED')
    statuses = (first, last, current['initialStatus'], current['outputStatus'])
    post, final, now, end = [_idle(s, boot, 28) for s in statuses]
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
    verify_pose(row['request']['m3Review']['before'], armed, *statuses)


def verify_return_before(rows, resolutions, before):
    """원장과 같은 부팅의 두 정지 증거를 검사하고 이전 하강 요청의 사본만 반환한다."""
    try:
        _require(isinstance(rows, list) and len(rows) >= 2 and isinstance(resolutions, dict)
                 and digest(rows) == before['snapshotSha256']
                 and digest(resolutions) == before['resolutionSnapshotSha256'],
                 'm3_return_snapshot_changed')
        row = rows[-1]
        request = verify_isolated_trial(rows[:-1], resolutions, row['request']['m3Review'])
        _require(row['phase'] == 'known_terminal' and row['commandId'] not in resolutions
                 and digest(validate_row(row)) == digest(request), 'm3_return_prior_command_changed')
        _evidence(row, request, before['events'], before['current'])
        return request
    except (AttributeError, KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError('m3_return_invalid') from exc

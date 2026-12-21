"""M3 미결 이력을 보존하고 검증된 한 부팅의 V2 접근에만 예외를 적용한다."""
import json
from itertools import groupby

from learning.action_execution import SEQUENCE_V2 as PROFILE, STOP_RESERVE_MS, V2_PREFIX
from learning.action_journal import _resolutions, digest, resolution_valid, validate_row
from learning.artifacts import _decode_json
from learning.m3_maintenance import (AFTER_SCHEMA, _expect, _hex, _idle, _initial_outputs,
                                     _require, _uptime, collect_after)
from learning.m3_maintenance_review import read_before

SCHEMA = 'motionbrain.m3_sequence_maintenance.v1'


def load_prior(directory, post_sha256):
    post = read_before(directory / 'post-rise-idle.json', post_sha256)
    _expect(post, 'prior_execution_not_authorized', executionAuthorized=False)
    return dict(post, events=read_before(directory / 'events.json', post['eventsSha256']))


def _prior_resolutions(resolutions, later):
    # 정비 이후 V2 미결 행에 속한 증거만 분리해 그 행의 부팅에서 별도 검사한다.
    ids = {r['commandId'] for r in later if r['phase'] == 'outcome_unknown'
           and r['request'].get('sequenceProfile') == PROFILE}
    return {cid: value for cid, value in resolutions.items() if cid not in ids}


def _manual_history(db):
    if not db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='v2_manual_checkpoints'").fetchone():
        return []
    history = []
    for expected, raw in db.execute('SELECT sha256, proof_json FROM v2_manual_checkpoints ORDER BY rowid'):
        proof = _decode_json(raw.encode())
        _require(digest(proof) == expected, 'manual_checkpoint_changed')
        history.append(proof)
    return history


def _events(rows, start, checkpoints):
    """원행은 수정하지 않고 명시적으로 검증한 수동 구간만 행 사이에 끼워 재생한다."""
    for proof in checkpoints:
        size = proof['commandCount']
        _require(type(size) is int and start <= size <= len(rows)
                 and digest(rows[:size]) == proof['snapshotSha256'], 'manual_checkpoint_position_changed')
        yield from rows[start:size]
        yield (proof['bootId'], proof)
        start = size
    yield from rows[start:]


def verify_prior(rows, resolutions, prior, *, locked_before=None, checkpoints=(), cancelled_history=None):
    """감독 상승 직후의 과거 증거만 검증한다. 당시 자세나 승인을 재사용하지 않는다."""
    from learning.m3_return_review import verify_resample_before

    size = next((i for i, row in enumerate(rows) if row['request'].get('sequenceProfile') == PROFILE),
                len(rows))
    verify_resample_before(rows[:size], _prior_resolutions(resolutions, rows[size:]), prior)
    # 정상 종료한 V2 부팅 후 재부팅했을 때도 과거 미결 원행부터 대조한다.
    seen = {row['request']['action']['bootId'] for row in rows[:size]}
    locked_boot = locked_before['capability']['bootId'] if locked_before is not None else None
    matched = False
    cancellations = dict(cancelled_history or {})
    events = _events(rows, size, checkpoints)
    for boot, group in groupby(events, lambda row: row[0] if isinstance(row, tuple) else row['request']['action']['bootId']):
        _require(boot not in seen, 'v2_boot_reused')
        seen.add(boot)
        if boot == locked_boot:
            history = list(group)
            _require(not any(isinstance(row, tuple) for row in history), 'v2_lock_history_changed')
            cursor, ordinal = _progress(history[:-1], boot, resolutions)
            _require(history[-1]['commandId'] not in resolutions, 'v2_lock_resolution_conflict')
            _verify_locked_m5(history[-1], locked_before, boot, cursor, ordinal)
            # dropped=0인 잠금 원본에는 이번 부팅의 이전 실행과 정비된 미결도 그대로 남아야 한다.
            entries = locked_before['outputs']['entries']
            for row in history[:-1]:
                if row['phase'] == 'not_sent':
                    continue
                if row['phase'] == 'known_terminal':
                    saved = row['result']['action']['outputLog']['entries']
                else:
                    saved = resolutions[row['commandId']]['freshEvidence']['outputs']['entries']
                _require(digest(saved) == digest(entries[saved[0]['sequence']-1:saved[-1]['sequence']]),
                         'v2_lock_output_history_changed')
            matched = True
        else:
            _progress(group, boot, resolutions, cancelled_before=cancellations.pop(boot, None))
    _require(not cancellations, 'v2_cancel_history_missing')
    _require(locked_before is None or matched, 'v2_lock_history_missing')
    # 위 검사가 미결 원행과 이후의 감독 계측 4건을 차례로 검증했다.
    return rows[size-5]


def _idle_capability(cap, boot, count, *, locked=False, cancelled=False):
    _expect(cap, 'v2_idle_controller_required', schemaVersion='motionbrain.bounded_action.v1',
            bootId=boot, clockDomain='controller_boot_millis', enabled=True, active=locked, profile=PROFILE,
            recordCount=count, recordCapacity=32, sequenceLocked=locked or cancelled, stopOverrun=False,
            stopReserveMs=STOP_RESERVE_MS, shoulderSpeedBinding=True, shoulderDownCutoffMs=650)


def _boot(after):
    from learning.action_execution import finite

    _expect(after, 'maintenance_after_schema_invalid', schemaVersion=AFTER_SCHEMA)
    duration = after['readDurationSeconds']
    _require(finite(duration) and 0 < duration <= 4, 'maintenance_reads_expired')
    cap = after['initialCapability']
    boot = cap['bootId']
    _require(_hex(boot, 32) and digest(cap) == digest(after['capability']),
             'maintenance_capability_changed')
    _idle_capability(cap, boot, 0)
    off = _initial_outputs(after['outputs'], boot, 5)
    initial = _idle(after['initialStatus'], boot, 5)
    _require(off <= initial, 'maintenance_initial_time_invalid')
    _uptime(initial, _idle(after['outputStatus'], boot, 5), duration)
    return boot


def _verify_locked_m5(row, before, boot, cursor, ordinal):
    """출력 차단이 1 ms 늦은 M5 원행은 과거 부팅의 마지막 잠금으로만 인정한다."""
    from learning.action_execution import BoundedActionExecutor, checked_record, finite, selected_output_window

    request = _request(row, boot)
    _expect(request, 'v2_locked_m5_required', kind='pulse', motor=5, pwm=-204, durationMs=1420)
    _require(row['phase'] == 'outcome_unknown' and ordinal <= 32, 'v2_lock_unknown_required')
    _expect(before, 'v2_lock_read_required', schemaVersion=AFTER_SCHEMA)
    duration = before['readDurationSeconds']
    _require(finite(duration) and 0 < duration <= 4, 'maintenance_reads_expired')
    _idle_capability(before['initialCapability'], boot, ordinal, locked=True)
    _require(digest(before['initialCapability']) == digest(before['capability']), 'v2_lock_changed')
    raw = before['terminalRecord']
    record = checked_record(raw, request)
    _expect(record, 'v2_lock_record_required', ordinal=ordinal, state='outcome_unknown',
            reason='output_unconfirmed', outputOff=True, overrunMs=0, targetReached=False)
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'DeviceReadError', True, cancelAttempted=True,
        cancelConfirmed=False, cancelRecord=record, outputBaseline=dict(verifiedOffSequence=cursor, dropped=0))
    _require(raw.get('taskSuccess') is None and raw.get('visuallySettled') is None
             and digest(row['result']) == digest(expected), 'v2_lock_row_changed')
    start, end = record['startedAtMs'], record['endedAtMs']
    log = before['outputs']
    last = cursor + 27
    initial = _idle(before['initialStatus'], boot, last)
    _uptime(initial, _idle(before['outputStatus'], boot, last), duration)
    _require(_initial_outputs(log, boot, last) <= start and end <= initial
             and end - start == record['elapsedMs'] <= request['durationMs'], 'v2_lock_time_invalid')
    entries = selected_output_window(log, record, cursor, 0)['entries']
    drive, stops = entries[:-6], entries[-6:]
    _require([e['pwm'] for e in drive] == [*range(-10, -201, -10), -204]
             and drive[-1]['atMs'] - start < request['durationMs'] - STOP_RESERVE_MS
             and stops[0]['atMs'] - start == request['durationMs'] - STOP_RESERVE_MS + 1
             and [e['motor'] for e in stops] == [5, 1, 2, 3, 4, 5]
             and all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in stops),
             'v2_lock_off_unverified')


def verify_cancelled_before(db, rows, resolutions, before):
    """기존 부팅의 최종 취소 정비 근거만 검사한다. 실행 진입이나 재시도는 허용하지 않는다."""
    _require(rows and isinstance(before, dict), 'v2_cancel_history_missing')
    boot = rows[-1]['request']['action']['bootId']
    _review(db, rows, resolutions, boot, restarting=True, cancelled_before=before)


def append_maintenance(journal, prior, reader, *, motor_disconnected, devices_connected,
                       locked_before=None, cancelled_before=None):
    """원장 잠금 안에서 이력과 새 GET 5건을 대조한다. 명령·해결 기록을 수정하지 않는다."""
    _require(motor_disconnected is True and devices_connected is True, 'current_setup_required')
    with journal.lock, journal.connection:
        rows, db = journal.records(), journal.connection
        resolutions = _resolutions(db)
        previous = db.execute('SELECT boot_id, proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
        cancellations = {}
        _require(cancelled_before is None or previous and locked_before is None, 'v2_cancel_history_missing')
        if previous:
            old = _decode_json(previous[1].encode())
            cancellations = old.get('cancelledHistory', {})
            prefix = rows
            if locked_before is not None:
                _require(rows[-1]['request']['action']['bootId'] == previous[0] == locked_before['capability']['bootId'],
                         'v2_lock_boot_changed')
                prefix = rows[:-1]
            else:
                locked_before = old.get('lockedBefore')
            if cancelled_before is not None:
                verify_cancelled_before(db, rows, resolutions, cancelled_before)
                cancellations[previous[0]] = cancelled_before
            else:
                _review(db, prefix, resolutions, previous[0], restarting=True)
        else:
            _require(locked_before is None and digest(rows) == prior['snapshotSha256'], 'v2_history_without_maintenance')
        checkpoints = _manual_history(db)
        unknown = verify_prior(rows, resolutions, prior, locked_before=locked_before, checkpoints=checkpoints,
                               cancelled_history=cancellations)
        after = collect_after(reader)
        boot = _boot(after)
        _require(all(validate_row(row)['bootId'] != boot for row in rows), 'maintenance_boot_already_seen')
        proof = dict(schemaVersion=SCHEMA, motorDisconnected=True, devicesConnected=True,
                     commandCount=len(rows), snapshotSha256=digest(rows), originalRowSha256=digest(unknown),
                     originalOutcomeChanged=False, trainingEligible=False, executionAuthorized=False,
                     prior=prior, after=after)
        if locked_before is not None:
            proof['lockedBefore'] = locked_before
        if checkpoints:
            proof['manualHistorySha256'] = digest(checkpoints)
        if cancellations:
            proof['cancelledHistory'] = cancellations
        db.execute('INSERT INTO m3_sequence_maintenance VALUES (?,?,?)',
                   (boot, digest(proof), json.dumps(proof, sort_keys=True, allow_nan=False)))
        return dict(maintenanceSha256=digest(proof), commandCount=len(rows),
                    originalOutcome='outcome_unknown', executionAuthorized=False, profile=PROFILE)


def _request(row, boot):
    from learning.autonomous_output import output_check

    request = validate_row(row)
    cid = request['commandId']
    _expect(row['request'], 'v2_proposal_required', sequenceProfile=PROFILE)
    if request['motor'] == 4:
        _require(cid.startswith('auto-m4-204-') and not output_check(request, 204, False)['violations'],
                 'v2_shoulder_limits')
    else:
        # validate_row의 canonical_request가 V2 펄스의 형식·시간·출력·닫기 금지를 검사한다.
        _require(cid.startswith(V2_PREFIX), 'v2_approach_only')
    _require(request['bootId'] == boot, 'v2_boot_changed')
    return request


def _resolved_timer_cursor(row, resolution, cursor, ordinal):
    """계획 정지 응답이 미결인 V2 펄스만 별도 정비한다. 원행과 동작 결과는 바꾸지 않는다."""
    from learning.action_execution import BoundedActionExecutor, finite, output_snapshot_cursor

    result, request = row['result'], row['request']['action']
    _require(request['kind'] == 'pulse' and isinstance(resolution, dict)
             and resolution_valid(row, resolution), 'v2_resolution_required')
    stop = result.get('stopHostBounds')
    _expect(stop, 'v2_stop_receipt_required', method='stop_round_trip', evidenceRef='host-journal:causal-http')
    _require(isinstance(stop.get('clockId'), str) and stop['clockId']
             and all(finite(t) for t in (row['request'].get('createdMonotonic'), stop.get('earliest'), stop.get('latest')))
             and 0 <= row['request']['createdMonotonic'] < stop['earliest'] <= stop['latest']
             and type(result.get('lookupOutstandingAtStop')) is bool
             and isinstance(result.get('outputBaseline'), dict), 'v2_stop_receipt_required')
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'ValueError', True, plannedStopAttempted=True,
        plannedStopConfirmed=False, stopHostBounds=stop, lookupOutstandingAtStop=result['lookupOutstandingAtStop'],
        outputBaseline=dict(verifiedOffSequence=cursor, dropped=result['outputBaseline']['dropped']))
    _require(digest(result) == digest(expected), 'v2_ambiguous_stop')
    prepared, fresh = resolution['preparedEvidence'], resolution['freshEvidence']
    # resolution_valid가 두 관측의 명령, 원행 해시, 출력 구간 및 펄스 차단과 5축 OFF를 검증한다.
    # 현재 부팅의 다음 ordinal, 잠금과 전체 출력 원본도 모두 같아야 한다.
    boot = request['bootId']
    _expect(prepared['terminalRecord'], 'v2_timer_completion_required', ordinal=ordinal, state='completed',
            reason='duration_elapsed', outputOff=True, targetReached=False, overrunMs=0)
    _idle_capability(prepared['capability'], boot, ordinal)
    _require(all(digest(item[key]) == digest(prepared['capability']) for item in (prepared, fresh)
                 for key in ('initialCapability', 'capability'))
             and digest(prepared['outputs']) == digest(fresh['outputs'])
             and digest(prepared['terminalRecord']) == digest(fresh['terminalRecord']),
             'v2_resolution_changed')
    last = output_snapshot_cursor(prepared['outputs'])
    _require(_idle(prepared['outputStatus'], boot, last) < _idle(fresh['outputStatus'], boot, last),
             'v2_fresh_read_required')
    return last


def _forward(previous, now):
    # 같은 부팅의 millis()가 한 번 순환해도 반주기보다 짧은 전진만 인정한다.
    return type(now) is int and 0 <= now < 2**32 and (
        previous is None or (now - previous) % 2**32 < 2**31)


def _remember(history, entries):
    for entry in entries:
        seq = entry['sequence']
        _require(seq not in history or digest(history[seq]) == digest(entry), 'manual_output_history_changed')
        history[seq] = entry


def _manual_cursor(proof, boot, cursor, ordinal, history, previous):
    from learning.action_execution import finite, output_snapshot_cursor

    _expect(proof, 'manual_checkpoint_invalid', bootId=boot, previousCursor=cursor,
            executionAuthorized=False, trainingEligible=False)
    data = proof['evidence']
    _expect(data, 'manual_reads_invalid', schemaVersion=AFTER_SCHEMA)
    elapsed = data['readDurationSeconds']
    _require(finite(elapsed) and 0 < elapsed <= 4, 'maintenance_reads_expired')
    _idle_capability(data['initialCapability'], boot, ordinal-1)
    _require(digest(data['initialCapability']) == digest(data['capability']), 'manual_capability_changed')
    log = data['outputs']
    _expect(log, 'manual_outputs_invalid', bootId=boot, clockDomain='controller_boot_millis',
            evidence='driver_write')
    last = output_snapshot_cursor(log)
    _require(log['dropped'] <= cursor and last >= cursor+5, 'manual_output_gap')
    initial = _idle(data['initialStatus'], boot, last)
    final = _idle(data['outputStatus'], boot, last)
    _uptime(0, (final-initial) % 2**32, elapsed)
    _remember(history, log['entries'])
    entries = log['entries'][cursor-log['dropped']:]
    for e in entries:
        _expect(e, 'manual_ordinal_changed', actionOrdinal=0)
        _require(all(type(e.get(k)) is int for k in ('atMs', 'motor', 'pwm'))
                 and _forward(previous, e['atMs']) and _forward(e['atMs'], initial)
                 and 1 <= e['motor'] <= 5 and -255 <= e['pwm'] <= 255
                 and (e.get('reason') == 'driver_write' or e.get('reason') == 'forced_off' and e['pwm'] == 0),
                 'manual_output_invalid')
        previous = e['atMs']
    # 첫 램프 전에 버튼을 놓거나 DISARM하면 forced_off만 남을 수 있다.
    _require((any(e['pwm'] for e in entries[:-5]) or all(e['reason'] == 'forced_off' for e in entries))
             and [e['motor'] for e in entries[-5:]] == [1, 2, 3, 4, 5]
             and all(e['reason'] == 'forced_off' for e in entries[-5:]), 'manual_stop_unverified')
    return last, final


def append_manual_checkpoint(journal, reader):
    """수동 운전 후 DISARM 상태에서만 별도로 호출한다. 실행 진입 경로에서는 호출하지 않는다."""
    with journal.lock, journal.connection:
        db, rows = journal.connection, journal.records()
        latest = db.execute('SELECT boot_id FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
        _require(latest, 'v2_maintenance_required')
        boot = latest[0]
        resolutions = _resolutions(db)
        _, cursor, ordinal = _review(db, rows, resolutions, boot)
        proof = dict(bootId=boot, commandCount=len(rows), snapshotSha256=digest(rows),
                     executionAuthorized=False, trainingEligible=False, previousCursor=cursor,
                     evidence=collect_after(reader))
        _, last, _ = _review(db, rows, resolutions, boot, pending_manual=proof)
        db.execute('INSERT INTO v2_manual_checkpoints VALUES (?,?)',
                   (digest(proof), json.dumps(proof, sort_keys=True, allow_nan=False)))
        return dict(checkpointSha256=digest(proof), cursor=last, ordinal=ordinal, executionAuthorized=False)


def _lookup_history(db, row):
    """미결 저장 후 실제 취소 응답만 추가된 원장 이력을 확인한다."""
    pair = db.execute('SELECT before_json, after_json FROM action_history WHERE command_id=? '
                      'ORDER BY id DESC LIMIT 1', (row['commandId'],)).fetchone()
    pending = dict(row['result'], cancelConfirmed=False)
    del pending['cancelApplied'], pending['cancelRecord']
    _require(pair and digest(_decode_json(pair[0].encode())) == digest(dict(row, result=pending))
             and digest(_decode_json(pair[1].encode())) == digest(row), 'v2_lookup_history_changed')


def _verify_lookup_cancel(row, before, record, cursor, last, initial):
    """조회 실패 시에는 취소 응답만 원장에 남는다. 실행 기록과 DISARM 직후의 전체 출력을 별도로 대조한다."""
    from learning.action_execution import BoundedActionExecutor, finite

    if record['motor'] == 2:
        # 정비 시 과거에 검증한 상승 명령만 인정한다. 이후 계획 변경과 분리한다.
        _expect(record, 'v2_lookup_wrist_up_required', motor=2, requestedPwm=178, durationMs=1200)
        label = 'wrist/up'
    else:
        _expect(record, 'v2_lookup_cancel_m3_required', motor=3)
        label = 'elbow/up' if record['requestedPwm'] < 0 else 'elbow/down'
    host, disarmed = before.get('hostAction'), before.get('afterDisarm')
    _expect(host, 'v2_lookup_host_required', actionLabel=label)
    _expect(disarmed, 'v2_lookup_disarm_required', boot=record['bootId'], cursor=last)
    _require(digest(disarmed['ring']) == digest(before['outputs'])
             and digest(disarmed['cap']) == digest(before['capability']), 'v2_lookup_disarm_changed')
    uptime = _idle(disarmed['state'], record['bootId'], last)
    _require(_initial_outputs(before['outputs'], record['bootId'], last) <= record['startedAtMs']
             < record['endedAtMs'] <= uptime < initial, 'v2_lookup_disarm_time_invalid')

    failure = row['result'].get('lookupFailure')
    _expect(failure, 'v2_lookup_timeout_required', cause='deadline', stage='headers')
    us, poll = failure.get('elapsedUs'), failure.get('poll')
    # 실물 V2 경로의 ActionLookupWorker 제한은 160 ms, 실행기의 최대 조회 수는 200회다.
    _require(type(poll) is int and 1 <= poll <= 200
             and type(us) is int and 160_000 <= us <= (record['elapsedMs']+1)*1000, 'v2_lookup_time_invalid')
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'TransientDeviceReadError', True,
        outputBaseline=dict(verifiedOffSequence=cursor, dropped=0),
        lookupFailure=dict(cause='deadline', stage='headers', poll=poll, elapsedUs=us),
        cancelAttempted=True, cancelConfirmed=True, cancelApplied=True, cancelRecord=record)
    _require(digest(row['result']) == digest(expected)
             and digest({k: host.get(k) for k in expected}) == digest(expected)
             and not any(k in host for k in ('action', 'cancelError', 'plannedStopAttempted',
                                             'plannedStopConfirmed', 'plannedStopApplied', 'stopHostBounds',
                                             'lookupOutstandingAtStop', 'lookupOutstandingAtCancel',
                                             'cancelHostBounds')),
             'v2_lookup_cancel_row_changed')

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
    _require(pairs and (previous-ack)*1000 <= record['elapsedMs']+1, 'v2_lookup_ack_required')


def _verify_cancelled(row, before, boot, cursor, ordinal, history, previous):
    """호스트가 실제 취소 적용을 확인한 펄스만 과거 부팅의 마지막 사건으로 보존한다."""
    from learning.action_execution import (BoundedActionExecutor, _action_evidence, checked_record,
                                           finite, output_snapshot_cursor, selected_output_window)

    request = _request(row, boot)
    _require(row['phase'] in ('known_terminal', 'outcome_unknown') and request['kind'] == 'pulse' and ordinal <= 32,
             'v2_cancel_terminal_required')
    _expect(before, 'v2_cancel_read_required', schemaVersion=AFTER_SCHEMA)
    elapsed = before['readDurationSeconds']
    _require(finite(elapsed) and 0 < elapsed <= 4, 'maintenance_reads_expired')
    _idle_capability(before['initialCapability'], boot, ordinal, cancelled=True)
    _require(digest(before['initialCapability']) == digest(before['capability']), 'v2_cancel_lock_changed')
    raw = before['terminalRecord']
    record = checked_record(raw, request)
    _expect(record, 'v2_cancel_record_required', ordinal=ordinal, state='cancelled', reason='cancelled',
            outputOff=True, overrunMs=0, targetReached=False)
    _expect(raw, 'v2_cancel_record_required', taskSuccess=None, visuallySettled=None)
    _require('cancelApplied' not in raw and 0 < record['elapsedMs'] < request['durationMs']-STOP_RESERVE_MS
             and _forward(previous, record['startedAtMs']), 'v2_cancel_time_invalid')
    log = before['outputs']
    last = output_snapshot_cursor(log)
    initial = _idle(before['initialStatus'], boot, last)
    _uptime(0, (_idle(before['outputStatus'], boot, last)-initial) % 2**32, elapsed)
    _require(_forward(record['endedAtMs'], initial), 'v2_cancel_time_invalid')
    selected = selected_output_window(log, record, cursor, 0)
    _remember(history, log['entries'])
    drive, off = selected['entries'][:-5], selected['entries'][-5:]
    pwm = request['pwm']
    _require(0 < len(drive) <= (abs(pwm)+9)//10
             and all(e['motor'] == request['motor'] and e['reason'] == 'driver_write'
                     and e['pwm'] == (1 if pwm > 0 else -1)*min(10*i, abs(pwm))
                     for i, e in enumerate(drive, 1))
             and [e['motor'] for e in off] == [1, 2, 3, 4, 5]
             and all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in off), 'v2_cancel_stop_invalid')
    result = row['result']
    _expect(result, 'v2_cancel_unconfirmed', cancelAttempted=True, cancelConfirmed=True)
    if row['phase'] == 'outcome_unknown':
        _verify_lookup_cancel(row, before, record, cursor, last, initial)
        return last
    action = result['action']
    start, end, cancel = action['startHostBounds'], action['outputOffHostBounds'], result['cancelHostBounds']
    for bounds, method in ((start, 'submit_round_trip'), (end, 'terminal_round_trip'), (cancel, 'cancel_round_trip')):
        _expect(bounds, 'v2_cancel_receipt_invalid', clockId=start['clockId'], method=method,
                evidenceRef='host-journal:causal-http')
        _require(isinstance(bounds['clockId'], str) and bounds['clockId']
                 and all(finite(bounds[k]) for k in ('earliest', 'latest'))
                 and 0 <= bounds['earliest'] <= bounds['latest'], 'v2_cancel_receipt_invalid')
    created, expires = row['request']['createdMonotonic'], row['expiresAt']
    # 실제 구동 시간은 취소 요청까지의 최소 시간과 응답까지의 최대 시간 사이여야 한다.
    _require(finite(created) and finite(expires) and 0 <= created <= start['earliest'] < expires
             and start['earliest'] == end['earliest'] and start['latest'] <= cancel['earliest']
             and end['latest'] == cancel['latest'] and type(result['lookupOutstandingAtCancel']) is bool
             and (cancel['earliest']-start['latest'])*1000 <= record['elapsedMs']+1
             and (end['latest']-start['earliest'])*1000 >= record['elapsedMs']-1,
             'v2_cancel_receipt_invalid')
    expected = BoundedActionExecutor._result(
        row['commandId'], 'known_terminal', 'controller_output_off', True,
        action=_action_evidence(request, record, selected, start, end), cancelAttempted=True, cancelConfirmed=True,
        cancelHostBounds=cancel, lookupOutstandingAtCancel=result['lookupOutstandingAtCancel'])
    _require(digest(result) == digest(expected), 'v2_cancel_row_changed')
    return last


def _progress(rows, boot, resolutions=None, *, initial=None, cancelled_before=None):
    """현재 부팅에서 실제 등록된 명령만 센다. 취소·실패·미결은 새 ID로 넘기지 않는다."""
    from learning.action_execution import (SCHEMA as RESULT_SCHEMA, checked_record, selected_output_window,
                                           check_v2_shoulder, timer_preceded_cancel)
    from learning.dual_view_policy import ACTIONS, transition_output

    cursor, ordinal = 5, 1
    history = {}
    previous = None
    after_manual = False
    if initial is not None:
        _remember(history, initial['outputs']['entries'])
        previous = initial['outputStatus']['uptimeMs']
    if cancelled_before is not None:
        rows = list(rows)
        _require(rows and not isinstance(rows[-1], tuple), 'v2_cancel_must_be_last')
        cancelled = rows.pop()
        _require(cancelled['commandId'] not in (resolutions or {}), 'v2_cancel_resolution_conflict')
    for row in rows:
        if isinstance(row, tuple):
            cursor, previous = _manual_cursor(row[1], boot, cursor, ordinal, history, previous)
            after_manual = True
            continue
        result = row['result']
        request = _request(row, boot)
        _expect(result, 'v2_result_changed', schemaVersion=RESULT_SCHEMA, commandId=row['commandId'],
                executionState=row['phase'], automaticRetry=False)
        if row['phase'] == 'not_sent':
            _expect(result, 'v2_unsent_unverified', dispatchAttempted=False)
            continue
        if row['phase'] == 'outcome_unknown':
            resolution = (resolutions or {}).get(row['commandId'])
            cursor = _resolved_timer_cursor(row, resolution, cursor, ordinal)
            fresh = resolution['freshEvidence']
            _require(not after_manual or _forward(previous, fresh['terminalRecord']['startedAtMs']),
                     'manual_time_reversed')
            _remember(history, fresh['outputs']['entries'])
            previous, after_manual = fresh['outputStatus']['uptimeMs'], False
            ordinal += 1
            continue
        _require(row['phase'] == 'known_terminal', 'v2_command_interrupted')
        _expect(result, 'v2_dispatch_unverified', reason='controller_output_off', dispatchAttempted=True)
        record = checked_record(result['action']['record'], request)
        log = result['action']['outputLog']
        # 저장된 구간은 선두의 과거 항목을 제외했으므로 현재 커서로 원래 연속 구간을 재구성한다.
        selected_output_window(dict(log, dropped=cursor), record, cursor, cursor)
        _require(not after_manual or _forward(previous, record['startedAtMs']), 'manual_time_reversed')
        _remember(history, log['entries'])
        previous, after_manual = record['endedAtMs'], False
        _expect(record, 'v2_completion_required', state='completed', ordinal=ordinal, outputOff=True, overrunMs=0)
        if record['reason'] == 'planned_stop':
            _expect(result, 'v2_planned_stop_unconfirmed', plannedStopAttempted=True, plannedStopConfirmed=True)
        elif any(k in result for k in ('plannedStopAttempted', 'plannedStopConfirmed', 'plannedStopApplied', 'stopHostBounds',
                                       'lookupOutstandingAtStop')):
            from learning.action_execution import timer_won_planned_stop
            _require(timer_won_planned_stop(result), 'v2_ambiguous_stop')
        delta = request['pwm']
        if request['motor'] == 4:
            check_v2_shoulder(record, log['entries'])
            shoulder = result['m4PreflightEvidence']['fullStatusReceipt']['json']['shoulderAngle']
            _expect(shoulder, 'v2_speed_changed', motorDefaultSpeed=int(request['commandId'][8:11]))
            delta = request['targetDegrees'] - shoulder['angleDeg']
        label = next(k for k, pair in ACTIONS.items() if pair == (request['motor'], 1 if delta > 0 else -1))
        cursor = transition_output(result, label, request, cursor, None)['last']
        # 이상 관측은 그 실행을 끝낸다. 새 실행의 이력 검증에서만, 타이머가
        # 이미 끝낸 펄스를 실제 취소와 구분한다. 기존 원행은 변경하지 않는다.
        if any(k in result for k in ('cancelAttempted', 'cancelConfirmed', 'cancelApplied',
                                     'cancelRecord', 'cancelHostBounds', 'cancelError')):
            _require(timer_preceded_cancel(result), 'v2_command_interrupted')
        ordinal += 1
    if cancelled_before is not None:
        cursor = _verify_cancelled(cancelled, cancelled_before, boot, cursor, ordinal, history, previous)
        ordinal += 1
    _require(ordinal <= 33, 'v2_registry_overflow')
    return cursor, ordinal


def _review(db, rows, resolutions, boot, *, restarting=False, pending_manual=None, cancelled_before=None):
    _require(cancelled_before is None or restarting and pending_manual is None, 'v2_cancel_restart_only')
    record = db.execute('SELECT boot_id, sha256, proof_json FROM m3_sequence_maintenance '
                        'ORDER BY rowid DESC LIMIT 1').fetchone()
    _require(record and record[0] == boot, 'v2_maintenance_required')
    proof = _decode_json(record[2].encode())
    _expect(proof, 'v2_maintenance_invalid', schemaVersion=SCHEMA, motorDisconnected=True,
            devicesConnected=True, originalOutcomeChanged=False, trainingEligible=False,
            executionAuthorized=False)
    size = proof['commandCount']
    _require(digest(proof) == record[1] and _boot(proof['after']) == boot
             and type(size) is int and 5 <= size <= len(rows), 'v2_maintenance_changed')
    locked = proof.get('lockedBefore')
    checkpoints = _manual_history(db)
    if pending_manual is not None:
        checkpoints.append(pending_manual)
    past = [p for p in checkpoints if p['bootId'] != boot]
    _require(proof.get('manualHistorySha256') == (digest(past) if past else None),
             'manual_history_changed')
    original = verify_prior(rows[:size], _prior_resolutions(resolutions, rows[size:]), proof['prior'],
                            locked_before=locked, checkpoints=past, cancelled_history=proof.get('cancelledHistory'))
    _require(digest(original) == proof['originalRowSha256'] and digest(rows[:size]) == proof['snapshotSha256']
             and all(validate_row(row)['bootId'] != boot for row in rows[:size]), 'v2_prior_changed')
    active = (p for p in checkpoints if p['bootId'] == boot)
    cursor, ordinal = _progress(_events(rows, size, active), boot, resolutions, initial=proof['after'],
                                cancelled_before=cancelled_before)
    _require(restarting or ordinal <= 32, 'v2_registry_full')
    if cancelled_before is not None and rows[-1]['phase'] == 'outcome_unknown':
        _lookup_history(db, rows[-1])
    reviewed = [original]
    if locked is not None:
        cid = locked['terminalRecord']['commandId']
        reviewed.append(next(row for row in rows[:size] if row['commandId'] == cid))
    # verify_prior가 마지막 사건과 동일 부팅의 전체 출력을 검증한 과거 행만 반환한다.
    history = proof.get('cancelledHistory', {})
    for row in rows[:size]:
        prior = history.get(row['request']['action']['bootId'])
        if (prior and row['phase'] == 'outcome_unknown'
                and row['commandId'] == prior['terminalRecord']['commandId']):
            _lookup_history(db, row)
            reviewed.append(row)
    return (tuple(reviewed) if len(reviewed) > 1 else original), cursor, ordinal


def check_entry(journal, boot, cursor):
    """실행기의 현재 OFF 커서와 승인 범위가 같은지 검사한다. 원장·장치에 쓰지 않는다."""
    with journal.lock:
        rows, db = journal.records(), journal.connection
        resolutions = _resolutions(db)
        _, expected, _ = _review(db, rows, resolutions, boot)
        _require(type(cursor) is int and cursor == expected, 'v2_output_changed')


def verify_proposal(db, rows, resolutions, proposal):
    """예약 트랜잭션에서 이 제안에 한해 건너뛸 미결 원행과 전송 전 대조값을 반환한다."""
    _require(rows[-1] == proposal and proposal['phase'] == 'pending', 'v2_latest_proposal_required')
    boot = proposal['request']['action']['bootId']
    _request(proposal, boot)
    return _review(db, rows[:-1], resolutions, boot)

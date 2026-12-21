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


def verify_prior(rows, resolutions, prior, *, locked_before=None):
    """감독 상승 직후의 과거 증거만 검증한다. 당시 자세나 승인을 재사용하지 않는다."""
    from learning.m3_return_review import verify_resample_before

    size = next((i for i, row in enumerate(rows) if row['request'].get('sequenceProfile') == PROFILE),
                len(rows))
    verify_resample_before(rows[:size], _prior_resolutions(resolutions, rows[size:]), prior)
    # 정상 종료한 V2 부팅 후 재부팅했을 때도 과거 미결 원행부터 대조한다.
    seen = {row['request']['action']['bootId'] for row in rows[:size]}
    locked_boot = locked_before['capability']['bootId'] if locked_before is not None else None
    matched = False
    for boot, group in groupby(rows[size:], lambda row: row['request']['action']['bootId']):
        _require(boot not in seen, 'v2_boot_reused')
        seen.add(boot)
        if boot == locked_boot:
            history = list(group)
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
            _progress(group, boot, resolutions)
    _require(locked_before is None or matched, 'v2_lock_history_missing')
    # 위 검사가 미결 원행과 이후의 감독 계측 4건을 차례로 검증했다.
    return rows[size-5]


def _idle_capability(cap, boot, count, *, locked=False):
    _expect(cap, 'v2_idle_controller_required', schemaVersion='motionbrain.bounded_action.v1',
            bootId=boot, clockDomain='controller_boot_millis', enabled=True, active=locked, profile=PROFILE,
            recordCount=count, recordCapacity=32, sequenceLocked=locked, stopOverrun=False,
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


def append_maintenance(journal, prior, reader, *, motor_disconnected, devices_connected, locked_before=None):
    """원장 잠금 안에서 이력과 새 GET 5건을 대조한다. 명령·해결 기록을 수정하지 않는다."""
    _require(motor_disconnected is True and devices_connected is True, 'current_setup_required')
    with journal.lock, journal.connection:
        rows, db = journal.records(), journal.connection
        resolutions = _resolutions(db)
        previous = db.execute('SELECT boot_id, proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
        if previous:
            prefix = rows
            if locked_before is not None:
                _require(rows[-1]['request']['action']['bootId'] == previous[0] == locked_before['capability']['bootId'],
                         'v2_lock_boot_changed')
                prefix = rows[:-1]
            else:
                locked_before = _decode_json(previous[1].encode()).get('lockedBefore')
            _review(db, prefix, resolutions, previous[0], restarting=True)
        else:
            _require(locked_before is None and digest(rows) == prior['snapshotSha256'], 'v2_history_without_maintenance')
        unknown = verify_prior(rows, resolutions, prior, locked_before=locked_before)
        after = collect_after(reader)
        boot = _boot(after)
        _require(all(validate_row(row)['bootId'] != boot for row in rows), 'maintenance_boot_already_seen')
        proof = dict(schemaVersion=SCHEMA, motorDisconnected=True, devicesConnected=True,
                     commandCount=len(rows), snapshotSha256=digest(rows), originalRowSha256=digest(unknown),
                     originalOutcomeChanged=False, trainingEligible=False, executionAuthorized=False,
                     prior=prior, after=after)
        if locked_before is not None:
            proof['lockedBefore'] = locked_before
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


def _progress(rows, boot, resolutions=None):
    """현재 부팅에서 실제 등록된 명령만 센다. 취소·실패·미결은 새 ID로 넘기지 않는다."""
    from learning.action_execution import (SCHEMA as RESULT_SCHEMA, checked_record, selected_output_window,
                                           check_v2_shoulder, timer_preceded_cancel)
    from learning.dual_view_policy import ACTIONS, transition_output

    cursor, ordinal = 5, 1
    for row in rows:
        result = row['result']
        request = _request(row, boot)
        _expect(result, 'v2_result_changed', schemaVersion=RESULT_SCHEMA, commandId=row['commandId'],
                executionState=row['phase'], automaticRetry=False)
        if row['phase'] == 'not_sent':
            _expect(result, 'v2_unsent_unverified', dispatchAttempted=False)
            continue
        if row['phase'] == 'outcome_unknown':
            cursor = _resolved_timer_cursor(row, (resolutions or {}).get(row['commandId']), cursor, ordinal)
            ordinal += 1
            continue
        _require(row['phase'] == 'known_terminal', 'v2_command_interrupted')
        _expect(result, 'v2_dispatch_unverified', reason='controller_output_off', dispatchAttempted=True)
        record = checked_record(result['action']['record'], request)
        log = result['action']['outputLog']
        # 저장된 구간은 선두의 과거 항목을 제외했으므로 현재 커서로 원래 연속 구간을 재구성한다.
        selected_output_window(dict(log, dropped=cursor), record, cursor, cursor)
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
    _require(ordinal <= 33, 'v2_registry_overflow')
    return cursor, ordinal


def _review(db, rows, resolutions, boot, *, restarting=False):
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
    original = verify_prior(rows[:size], _prior_resolutions(resolutions, rows[size:]), proof['prior'],
                            locked_before=locked)
    _require(digest(original) == proof['originalRowSha256'] and digest(rows[:size]) == proof['snapshotSha256']
             and all(validate_row(row)['bootId'] != boot for row in rows[:size]), 'v2_prior_changed')
    cursor, ordinal = _progress(rows[size:], boot, resolutions)
    _require(restarting or ordinal <= 32, 'v2_registry_full')
    if locked is not None:
        cid = locked['terminalRecord']['commandId']
        original = (original, next(row for row in rows[:size] if row['commandId'] == cid))
    return original, cursor, ordinal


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

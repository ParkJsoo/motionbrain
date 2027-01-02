"""M3 미결 이력을 보존하고 검증된 한 부팅의 V2 접근에만 예외를 적용한다."""
import json
import time
from itertools import groupby

from learning.action_execution import (SEQUENCE_V2 as PROFILE, STOP_RESERVE_MS, V2_CLOSE_IDS, V2_M4_IDS,
                                       V2_PREFIX, V2_PWM_CLOSE_PREFIX, finite, m4_bound_speed, v2_m4_scale_matches)
from learning.action_journal import _resolutions, digest, resolution_valid, validate_row
from learning.artifacts import _decode_json
from learning.m3_maintenance import (AFTER_SCHEMA, _expect, _hex, _idle, _initial_outputs,
                                     _require, _uptime, collect_after)
from learning.m3_maintenance_review import read_before

SCHEMA = 'motionbrain.m3_sequence_maintenance.v1'
POWERED_IDLE = 'motionbrain.v2_powered_idle.v1'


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


def verify_prior(rows, resolutions, prior, *, locked_before=None, checkpoints=(), cancelled_history=None,
                 m4_before=None):
    """감독 상승 직후의 과거 증거만 검증한다. 당시 자세나 승인을 재사용하지 않는다."""
    from learning.m3_return_review import verify_resample_before

    size = next((i for i, row in enumerate(rows) if row['request'].get('sequenceProfile') == PROFILE),
                len(rows))
    verify_resample_before(rows[:size], _prior_resolutions(resolutions, rows[size:]), prior)
    # 정상 종료한 V2 부팅 후 재부팅했을 때도 과거 미결 원행부터 대조한다.
    seen = {row['request']['action']['bootId'] for row in rows[:size]}
    locked_boot = locked_before['capability']['bootId'] if locked_before is not None else None
    m4_boot = m4_before['capability']['bootId'] if m4_before is not None else None
    m4_matched = False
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
        elif boot == m4_boot:
            _verify_locked_m4(list(group), boot, resolutions, m4_before)
            m4_matched = True
        else:
            _progress(group, boot, resolutions, cancelled_before=cancellations.pop(boot, None))
    _require(not cancellations, 'v2_cancel_history_missing')
    _require(locked_before is None or matched, 'v2_lock_history_missing')
    _require(m4_before is None or m4_matched, 'v2_m4_history_missing')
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


def _m4_stop_history(db, row):
    """계획 정지 예약 후 해당 미결을 저장한 마지막 전이를 재검증한다."""
    pair = db.execute('SELECT before_json, after_json FROM action_history WHERE command_id=? '
                      'ORDER BY id DESC LIMIT 1', (row['commandId'],)).fetchone()
    reserved = dict(row['result'], reason='planned_stop_reserved')
    del reserved['stopHostBounds'], reserved['lookupOutstandingAtStop']
    _require(pair and digest(_decode_json(pair[0].encode())) == digest(dict(row, result=reserved))
             and digest(_decode_json(pair[1].encode())) == digest(row), 'v2_m4_history_changed')


def _verify_locked_m4(rows, boot, resolutions, before):
    """M2 정상 종료 뒤 비영 쓰기 없이 잠긴 M4의 마지막 출력 구간만 인정한다."""
    from learning.action_execution import BoundedActionExecutor, checked_record, finite, selected_output_window
    from learning.postclose_cycle import M4_MIN_DELTA

    _require(len(rows) >= 2 and all(not isinstance(r, tuple) and r['phase'] == 'known_terminal'
             for r in rows[:-1]) and not isinstance(rows[-1], tuple), 'v2_m4_history_missing')
    cursor, ordinal = _progress(rows[:-1], boot, resolutions)
    prior = rows[-2]['result']['action']['record']
    _expect(prior, 'v2_m4_previous_required', motor=2, requestedPwm=178, durationMs=1200,
            state='completed', reason='planned_stop')
    row = rows[-1]
    request = _request(row, boot)
    # 이 정비는 과거 204 기준의 특정 미결 동작에만 해당한다.
    _require(request['commandId'].startswith('auto-m4-204-'), 'v2_m4_request_changed')
    _expect(request, 'v2_m4_request_changed', kind='shoulder', motor=4, durationMs=1500,
            percent=75, targetDegrees=218.5)
    _require(row['phase'] == 'outcome_unknown' and row['commandId'] not in resolutions and ordinal <= 32,
             'v2_m4_unknown_required')
    raw = before['terminalRecord']
    record = checked_record(raw, request)
    _expect(record, 'v2_m4_record_changed', ordinal=ordinal, state='outcome_unknown',
            reason='output_unconfirmed', outputOff=True, overrunMs=0, targetReached=False)
    _require(digest(raw) == digest(dict(record, taskSuccess=None, visuallySettled=None)),
             'v2_m4_record_changed')
    start, end = record['startedAtMs'], record['endedAtMs']
    _require(0 < end-start == record['elapsedMs'] <= request['durationMs'], 'v2_m4_time_invalid')
    result = row['result']
    stop, pre = result['stopHostBounds'], result['m4PreflightEvidence']
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'ValueError', True,
        outputBaseline=dict(verifiedOffSequence=cursor, dropped=0), m4PreflightEvidence=pre,
        plannedStopAttempted=True, plannedStopConfirmed=False, stopHostBounds=stop, lookupOutstandingAtStop=False)
    _require(digest(result) == digest(expected), 'v2_m4_result_changed')
    _expect(pre, 'v2_m4_preflight_changed', schemaVersion='motionbrain.m4_preflight.v1',
            verified=True, maximumAgeMs=20, request=request)
    _expect(stop, 'v2_m4_stop_changed', method='stop_round_trip', evidenceRef='host-journal:causal-http')
    full, compact = pre['fullStatusReceipt'], pre['collectionStatusReceipt']
    for receipt, path in ((full, '/status'), (compact, '/collection_status')):
        _expect(receipt, 'v2_m4_preflight_changed', device='controller', method='GET', path=path,
                query={}, status=200, hostClockId=stop['clockId'])
        angle = receipt['json']['shoulderAngle']['angleDeg']
        _require(finite(angle) and M4_MIN_DELTA < angle-request['targetDegrees'] <= 1, 'v2_m4_angle_changed')
    times = [row['request']['createdMonotonic'], full['requestStartedMonotonic'], full['receivedMonotonic'],
             compact['requestStartedMonotonic'], compact['receivedMonotonic'], stop['earliest'], stop['latest']]
    _require(_hex(stop['clockId'], 32) and all(map(finite, times)) and 0 <= times[0] and times == sorted(times)
             and finite(row['expiresAt']) and times[4] < row['expiresAt']
             and (times[-1]-times[4])*1000 >= record['elapsedMs']-1, 'v2_m4_stop_time_invalid')
    _expect(full['json'], 'v2_m4_preflight_changed', state='ARMED')
    _expect(full['json']['shoulderAngle'], 'v2_m4_preflight_changed', motorDefaultSpeed=204, active=False)
    preflight = _idle(compact['json'], boot, cursor, state='ARMED')
    _require(prior['endedAtMs'] <= full['json']['uptimeMs'] <= preflight <= start
             and compact['json']['shoulderAngle']['ageMs'] <= 20, 'v2_m4_preflight_changed')

    log = before['outputs']
    last = cursor + 7
    first_off = _initial_outputs(log, boot, last)
    saved = [e for r in rows[:-1] for e in r['result']['action']['outputLog']['entries']]
    _require(digest(saved) == digest(log['entries'][5:cursor]) and first_off <= saved[0]['atMs'],
             'v2_m4_output_history_changed')
    off = selected_output_window(log, record, cursor, 0)['entries']
    _require([e['motor'] for e in off] == [4, 4, 1, 2, 3, 4, 5]
             and all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in off), 'v2_m4_off_unverified')
    # DISARM 직후와 재부팅 직전의 두 기록 사이에 추가 출력이나 잠금 해제가 없어야 한다.
    _idle_capability(before['capability'], boot, ordinal, locked=True)
    previous = end
    for data in (before['afterDisarm'], before):
        _expect(data, 'v2_m4_read_required', schemaVersion=AFTER_SCHEMA)
        seconds = data['readDurationSeconds']
        _require(finite(seconds) and 0 < seconds <= 4 and
                 all(digest(data[k]) == digest(before[k]) for k in ('terminalRecord', 'outputs', 'capability'))
                 and digest(data['initialCapability']) == digest(before['capability']), 'v2_m4_read_changed')
        initial = _idle(data['initialStatus'], boot, last)
        _require(previous < initial, 'v2_m4_time_invalid')
        previous = _idle(data['outputStatus'], boot, last)
        _uptime(initial, previous, seconds)


def verify_m4_before(db, rows, resolutions, before):
    """동일 부팅에서 확인만 한다. 구동 재개는 새 부팅의 별도 정비가 필요하다."""
    _require(rows and isinstance(before, dict), 'v2_m4_history_missing')
    boot = rows[-1]['request']['action']['bootId']
    _review(db, rows[:-1], resolutions, boot, restarting=True)
    proof = _decode_json(db.execute('SELECT proof_json FROM m3_sequence_maintenance WHERE boot_id=?',
                                    (boot,)).fetchone()[0].encode())
    _require('m4LockedBefore' not in proof and digest(proof['after']['outputs']['entries'])
             == digest(before['outputs']['entries'][:5]), 'v2_m4_history_changed')
    _verify_locked_m4(rows[proof['commandCount']:], boot, resolutions, before)
    _m4_stop_history(db, rows[-1])


def withdraw_setup(journal, boot, maintenance_sha256):
    """전원 분리 보고가 정정된 부팅의 실행 근거만 철회한다. 과거 출력은 보존한다."""
    with journal.lock, journal.connection as db:
        row = db.execute('SELECT sha256,proof_json FROM m3_sequence_maintenance WHERE boot_id=?',
                         (boot,)).fetchone()
        _require(row and digest(_decode_json(row[1].encode())) == row[0] == maintenance_sha256,
                 'maintenance_reference_changed')
        db.execute('INSERT INTO withdrawn_v2_setup VALUES (?,?) ON CONFLICT(boot_id) DO NOTHING',
                   (boot, maintenance_sha256))


def verify_setup(proof, boot):
    """전원 상태를 추정하지 않는다. 정비 기록을 추가할 때와 실행 진입 때 동일하게 검사한다."""
    powered = proof.get('schemaVersion') == POWERED_IDLE
    _expect(proof, 'v2_maintenance_invalid', schemaVersion=POWERED_IDLE if powered else SCHEMA,
            motorDisconnected=not powered, devicesConnected=True, originalOutcomeChanged=False,
            trainingEligible=False, executionAuthorized=False)
    after = proof['after']
    _require(_boot(after) == boot, 'v2_maintenance_changed')
    if 'streamRegistration' in proof:
        from learning.v2_read_stream import check_owners
        registration = proof['streamRegistration']
        _require(not powered and _hex(registration['bindingsSha256'], 64), 'stream_registration_invalid')
        check_owners(registration['owners'], boot)
        first, after = after, registration['final']
        seconds = registration['inspectionSeconds']
    elif powered:
        _expect(proof, 'powered_idle_not_attended', expectedBoot=boot, attended=True)
        first = proof['initialIdle']
        seconds = proof['inspectionSeconds']
    else:
        return
    _require(_boot(first) == _boot(after) == boot and first['capability'] == after['capability']
             and digest(first['outputs']) == digest(after['outputs']), 'powered_idle_boot_changed')
    _require(finite(seconds) and first['readDurationSeconds'] + after['readDurationSeconds'] <= seconds <= 4,
             'powered_idle_expired')
    _uptime(first['initialStatus']['uptimeMs'], after['outputStatus']['uptimeMs'], seconds)
    _require(first['outputStatus']['uptimeMs'] < after['initialStatus']['uptimeMs'], 'powered_idle_stale')
    angles = [s['shoulderAngle']['angleDeg'] for group in (first, after)
              for s in (group['initialStatus'], group['outputStatus'])]
    _require(max(angles)-min(angles) <= .4, 'powered_idle_pose_changed')
    if not powered:
        return
    leases = proof['owners']['leases']
    _expect(leases, 'powered_idle_lease_boot', schemaVersion='motionbrain.manual_control_leases.v1', bootId=boot)
    _require(isinstance(leases['motors'], list) and len(leases['motors']) == 5, 'powered_idle_leases_missing')
    for motor, lease in enumerate(leases['motors'], 1):
        _expect(lease, 'powered_idle_manual_control', motor=motor, active=False)
    seq = proof['owners']['sequence']
    _expect(seq, 'powered_idle_busy', messageType='sequence_status', state='IDLE',
            faultLatched=False, sensorBlocked=False, baseAngleActive=False)
    _expect(seq['sequence'], 'powered_idle_queue', state='IDLE', totalCount=0, remainingMs=0)


def append_maintenance(journal, prior, reader, *, motor_disconnected, devices_connected,
                       locked_before=None, cancelled_before=None, m4_before=None,
                       powered_idle_boot=None, attended=False, stream_evidence=None):
    """이미 부팅된 장치만 조회한다. 전원 연결 경로는 새 잠금이나 불명 출력을 정비하지 않는다."""
    powered = powered_idle_boot is not None
    _require(devices_connected is True and motor_disconnected is (not powered), 'current_setup_required')
    if powered:
        _require(_hex(powered_idle_boot, 32) and attended is True
                 and locked_before is None and cancelled_before is None and m4_before is None,
                 'powered_idle_setup_required')
    with journal.lock, journal.connection:
        rows, db = journal.records(), journal.connection
        resolutions = _resolutions(db)
        previous = db.execute('SELECT boot_id, proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
        if stream_evidence is not None:
            from learning.v2_stream_evidence import verify_sources
            _require(previous and not powered and cancelled_before is None and locked_before is None
                     and m4_before is None, 'stream_separate_maintenance_required')
            capture, output, binding = stream_evidence
            cancelled_before = verify_sources(db, rows, resolutions, capture, output, binding)
        elif cancelled_before is not None:
            _require(rows and rows[-1]['result'].get('lookupFailure', {}).get('stage') != 'mbr1',
                     'stream_originals_required')
        if powered:
            _require(previous and not db.execute(
                'SELECT 1 FROM m3_sequence_maintenance WHERE boot_id=?', (powered_idle_boot,)).fetchone()
                and not db.execute('SELECT 1 FROM withdrawn_v2_setup WHERE boot_id=?',
                                   (powered_idle_boot,)).fetchone(), 'powered_idle_new_boot_required')
            # 직전 부팅의 미전송 제안만 정지 확인 대상에서 제외한다.
            # 이후 원장 검증과 새 정비 해시에는 모든 원행을 유지한다.
            end = len(rows)
            while end and rows[end-1]['phase'] == 'not_sent':
                verified_unsent(rows[end-1], previous[0])
                end -= 1
            last = rows[end-1] if end else None
            _require(last and last['phase'] == 'known_terminal'
                     and last['request'].get('sequenceProfile') == PROFILE
                     and (end == len(rows) or last['request']['action']['bootId'] == previous[0])
                     and last['result']['action']['record']['state'] == 'completed'
                     and last['result']['action']['record']['outputOff'] is True,
                     'powered_idle_prior_stop_required')
        cancellations = {}
        _require(m4_before is None or previous and locked_before is None and cancelled_before is None,
                 'v2_m4_history_missing')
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
            if m4_before is not None:
                verify_m4_before(db, rows, resolutions, m4_before)
            elif cancelled_before is not None:
                verify_cancelled_before(db, rows, resolutions, cancelled_before)
                cancellations[previous[0]] = cancelled_before
            else:
                _review(db, prefix, resolutions, previous[0], restarting=True)
            if m4_before is None:
                m4_before = old.get('m4LockedBefore')
        else:
            _require(locked_before is None and digest(rows) == prior['snapshotSha256'], 'v2_history_without_maintenance')
        checkpoints = _manual_history(db)
        unknown = verify_prior(rows, resolutions, prior, locked_before=locked_before, checkpoints=checkpoints,
                               cancelled_history=cancellations, m4_before=m4_before)
        if powered:
            start = time.monotonic()
            first = collect_after(reader)
            _require(_boot(first) == powered_idle_boot, 'powered_idle_boot_changed')
            owners = reader.idle_owners()
        if stream_evidence is not None:
            start = time.monotonic()
        after = collect_after(reader)
        boot = _boot(after)
        _require(all(validate_row(row)['bootId'] != boot for row in rows), 'maintenance_boot_already_seen')
        proof = dict(schemaVersion=POWERED_IDLE if powered else SCHEMA,
                     motorDisconnected=motor_disconnected, devicesConnected=True,
                     commandCount=len(rows), snapshotSha256=digest(rows), originalRowSha256=digest(unknown),
                     originalOutcomeChanged=False, trainingEligible=False, executionAuthorized=False,
                     prior=prior, after=after)
        if powered:
            proof.update(expectedBoot=powered_idle_boot, attended=attended, initialIdle=first,
                         owners=owners, inspectionSeconds=time.monotonic()-start)
            verify_setup(proof, boot)
        if locked_before is not None:
            proof['lockedBefore'] = locked_before
        if m4_before is not None:
            proof['m4LockedBefore'] = m4_before
        if checkpoints:
            proof['manualHistorySha256'] = digest(checkpoints)
        if cancellations:
            proof['cancelledHistory'] = cancellations
        if stream_evidence is not None:
            owners = reader.idle_owners()
            final = collect_after(reader)
            proof['streamRegistration'] = dict(bindingsSha256=binding, owners=owners, final=final,
                                               inspectionSeconds=time.monotonic()-start)
            verify_setup(proof, boot)
        db.execute('INSERT INTO m3_sequence_maintenance VALUES (?,?,?)',
                   (boot, digest(proof), json.dumps(proof, sort_keys=True, allow_nan=False)))
        return dict(maintenanceSha256=digest(proof), commandCount=len(rows),
                    originalOutcome='outcome_unknown', executionAuthorized=False, profile=PROFILE)


def _request(row, boot):
    request = validate_row(row)
    cid = request['commandId']
    _expect(row['request'], 'v2_proposal_required', sequenceProfile=PROFILE)
    if request['motor'] == 4:
        # canonical_request는 ID별 백분율을 확인한다. 60% 하한은 양안 접근 계획에서만 적용한다.
        _require(cid.startswith(V2_M4_IDS) and 1000 <= request['durationMs'] <= 1500,
                 'v2_shoulder_limits')
    else:
        # canonical_request가 V2 펄스의 형식·시간·출력·닫기 전용 ID를 검사한다.
        _require(cid.startswith(V2_PREFIX), 'v2_approach_only')
    _require(request['bootId'] == boot, 'v2_boot_changed')
    return request


def verified_unsent(row, boot):
    """동일 부팅에서 전송을 시도하지 않은 제안만 인정한다. ID는 소비된 채로 둔다."""
    from learning.action_execution import BoundedActionExecutor
    from learning.action_journal import retained_m4_preflight_evidence

    request = _request(row, boot)
    result = row['result']
    _require(row['phase'] == 'not_sent' and isinstance(result, dict)
             and isinstance(result.get('reason'), str) and result['reason'], 'v2_unsent_unverified')
    extra = retained_m4_preflight_evidence(row) if request['motor'] == 4 else {}
    expected = BoundedActionExecutor._result(row['commandId'], 'not_sent', result['reason'], **extra)
    _require(digest(result) == digest(expected), 'v2_unsent_unverified')
    return result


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


def _first_lookup(row):
    # 호스트의 쌍 수 대신 원장·취소 응답으로 추가 검증 대상을 고른다.
    result = row['result']
    record = result['cancelRecord']
    return result['lookupFailure']['poll'] == 1 and (
        record['motor'] == 2 or (record['motor'] == 3 and record['ordinal'] == 1
                                 and record['requestedPwm'] == 178 and record['durationMs'] == 1100
                                 and result['outputBaseline']['verifiedOffSequence'] > 5))


def _lookup_history(db, row):
    """미결 저장 후 실제 취소 응답만 추가된 원장 이력을 확인한다."""
    stream = row['result']['lookupFailure']['stage'] == 'mbr1'
    first = stream or _first_lookup(row)
    history = db.execute('SELECT before_json, after_json FROM action_history WHERE command_id=? '
                         'ORDER BY id DESC LIMIT ?', (row['commandId'], 4 if first else 1)).fetchall()
    pending = dict(row['result'], cancelConfirmed=False)
    if stream:
        del pending['cancelHostBounds']
    del pending['cancelApplied'], pending['cancelRecord']
    pending_row = dict(row, result=pending)
    _require(history and digest(_decode_json(history[0][0].encode())) == digest(pending_row)
             and digest(_decode_json(history[0][1].encode())) == digest(row), 'v2_lookup_history_changed')
    if first:
        from learning.action_execution import BoundedActionExecutor

        # reserve는 phase만 바꾼다. 첫 save부터 정확히 세 전이여야 하며 복제한 꼬리도 거부한다.
        awaiting = BoundedActionExecutor._result(row['commandId'], 'not_sent', 'awaiting_confirmation')
        validating = dict(row, phase='validating', result=awaiting)
        dispatch = BoundedActionExecutor._result(row['commandId'], 'outcome_unknown', 'dispatch_reserved', True,
                                                  outputBaseline=pending['outputBaseline'])
        reserved = dict(row, phase='dispatching', result=dispatch)
        _require(len(history) == 3
                 and digest(_decode_json(history[2][0].encode())) == digest(validating)
                 and digest(_decode_json(history[2][1].encode())) == digest(reserved)
                 and digest(_decode_json(history[1][0].encode())) == digest(reserved)
                 and digest(_decode_json(history[1][1].encode())) == digest(pending_row),
                 'v2_lookup_dispatch_changed')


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
    from learning.action_execution import finite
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
    expected = BoundedActionExecutor._result(
        row['commandId'], 'outcome_unknown', 'TransientDeviceReadError', True,
        outputBaseline=dict(verifiedOffSequence=cursor, dropped=0),
        lookupFailure=dict(cause=cause, stage=stage, poll=poll, elapsedUs=us),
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
    _require((previous-ack)*1000 <= record['elapsedMs']+1, 'v2_lookup_ack_required')
    if _first_lookup(row):
        _verify_before_first_pair(row, before, record, cursor)
    else:
        _require(pairs and 'captureDecisions' not in before, 'v2_first_lookup_required')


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
        if result.get('lookupFailure', {}).get('stage') == 'mbr1':
            from learning.v2_stream_maintenance import verify_stream_cancel
            verify_stream_cancel(row, before, record, cursor, last, initial)
        else:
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


def _check_pwm_capability(request, initial):
    # 과거 부팅은 당시의 원행·출력·사전 조회를 재생한다. 현재 부팅의 장치 표시를 소급하지 않는다.
    if initial is None:
        return
    cap = initial['capability']
    if request['kind'] == 'shoulder':
        _require(v2_m4_scale_matches(cap, m4_bound_speed(request['commandId'])), 'v2_pwm_contract_changed')
        return
    general_close = request['commandId'].startswith(V2_PWM_CLOSE_PREFIX)
    if general_close or abs(request['pwm']) < 153:
        _require(type(cap.get('fullScalePwm')) is int and cap['fullScalePwm'] == 255
                 and (not general_close or cap.get('graspPwm') == 'c105e0ff'), 'v2_pwm_contract_changed')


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
        _check_pwm_capability(request, initial)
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
            _expect(shoulder, 'v2_speed_changed', motorDefaultSpeed=m4_bound_speed(request['commandId']))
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
    # 재정비 시 과거 명령과 출력을 대조할 수 있지만 해당 부팅의 실행·예약은 금지한다.
    if not restarting:
        _require(not db.execute('SELECT 1 FROM withdrawn_v2_setup WHERE boot_id=?', (boot,)).fetchone(),
                 'v2_setup_withdrawn')
    proof = _decode_json(record[2].encode())
    verify_setup(proof, boot)
    size = proof['commandCount']
    _require(digest(proof) == record[1]
             and type(size) is int and 5 <= size <= len(rows), 'v2_maintenance_changed')
    locked = proof.get('lockedBefore')
    m4 = proof.get('m4LockedBefore')
    checkpoints = _manual_history(db)
    if pending_manual is not None:
        checkpoints.append(pending_manual)
    past = [p for p in checkpoints if p['bootId'] != boot]
    _require(proof.get('manualHistorySha256') == (digest(past) if past else None),
             'manual_history_changed')
    original = verify_prior(rows[:size], _prior_resolutions(resolutions, rows[size:]), proof['prior'],
                            locked_before=locked, checkpoints=past, cancelled_history=proof.get('cancelledHistory'),
                            m4_before=m4)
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
    if m4 is not None:
        cid = m4['terminalRecord']['commandId']
        unknown = next(row for row in rows[:size] if row['commandId'] == cid)
        _m4_stop_history(db, unknown)
        reviewed.append(unknown)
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
    request = _request(proposal, boot)
    prior = rows[:-1]
    reviewed = _review(db, prior, resolutions, boot)
    setup = db.execute('SELECT proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
    _check_pwm_capability(request, _decode_json(setup[0].encode())['after'])
    if request['commandId'].startswith(V2_CLOSE_IDS):
        from learning.action_execution import verified_release_output
        # 이전 부팅도 포함한다. _review가 대조한 정상 열기만 출력 잠금을 해제한다.
        # 실제 턱 열림과 물체 해제는 다음 명령을 선택하기 전 영상에서 따로 확인한다.
        for row in reversed(prior):
            action = row['request']['action']
            if (row['request'].get('sequenceProfile') != PROFILE or action['motor'] != 1
                    or row['phase'] == 'not_sent'):
                continue
            _require(action['pwm'] > 0, 'v2_gripper_release_required')
            if row['phase'] == 'known_terminal' and verified_release_output(row['result']):
                break
    return reviewed

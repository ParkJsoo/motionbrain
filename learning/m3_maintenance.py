"""M3 미결 1건의 정비 전후 증거 검사. 원장 변경이나 구동 허가는 하지 않는다."""
from copy import deepcopy
import re
import time


AFTER_SCHEMA = 'motionbrain.m3_maintenance_after.v1'
PROFILE = 'm3_output_measurement_v1'
OPERATOR_FIELDS = ('모터 전원 분리', '제어기·카메라 연결', '현장 이상 없음')


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _hex(value, size):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{%d}' % size, value) is not None


def _uint(value):
    return type(value) is int and 0 <= value < 2**32


def _expect(value, error, **fields):
    # JSON의 true, 1, 1.0을 구별한다.
    _require(isinstance(value, dict) and all(
        key in value and type(value[key]) is type(expected) and value[key] == expected
        for key, expected in fields.items()), error)


def _capability(first, last, boot, *, before, returning=False, sampling=False):
    from learning.action_execution import M3_RETURN_PROFILE, M3_SAMPLE_PROFILE
    _require(not (sampling and returning), 'measurement_profile_ambiguous')
    measurement = M3_SAMPLE_PROFILE if sampling else M3_RETURN_PROFILE if returning else PROFILE
    _expect(first, 'maintenance_capability_invalid',
            schemaVersion='motionbrain.bounded_action.v1', clockDomain='controller_boot_millis',
            bootId=boot, enabled=True, active=before, stopOverrun=False,
            profile='dual_view_sequence_v1' if before else measurement,
            recordCount=1 if before else 0, recordCapacity=32 if before else 1)
    if not before:
        _expect(first, 'measurement_cutoff_invalid', m3CutoffMs=1100)
    from learning.action_journal import digest
    _require(digest(first) == digest(last), 'maintenance_capability_changed')


def _idle(status, boot, cursor, *, state='IDLE'):
    from learning.action_port import BoundedActionHTTP
    from learning.device_adapter import DeviceReadError
    from learning.supervised_transport import SequencePort

    try:
        BoundedActionHTTP.verify_off_cursor(status, boot, cursor, state=state)
    except DeviceReadError as exc:
        raise ValueError('maintenance_off_unverified') from exc
    _expect(status['sensor'], 'maintenance_sensor_unverified', connected=True, imuOk=True,
            simulated=False, faultLatched=False, blocked=False)
    _expect(status['teleop'], 'maintenance_teleop_active', controlActive=False, deadman=False)
    _expect(status['baseAngle'], 'maintenance_base_active', active=False)
    _expect(status['shoulderAngle'], 'maintenance_shoulder_active', active=False)
    SequencePort._shoulder_angle(status, boundary_margin=0)
    _require(_uint(status['uptimeMs']), 'maintenance_uptime_invalid')
    return status['uptimeMs']


def _uptime(initial, final, seconds):
    # 두 응답이 전송되는 동안의 millis() 양자화 오차만 허용한다.
    _require(0 < final - initial <= round(seconds * 1000, 6) + 2, 'maintenance_uptime_changed')


def _initial_outputs(log, boot, count):
    from learning.action_execution import output_snapshot_cursor

    _expect(log, 'maintenance_outputs_invalid', bootId=boot, dropped=0,
            clockDomain='controller_boot_millis', evidence='driver_write')
    _require(output_snapshot_cursor(log) == count, 'maintenance_unexpected_outputs')
    previous = 0
    for motor, row in enumerate(log['entries'][:5], 1):
        _expect(row, 'maintenance_initial_outputs_invalid', actionOrdinal=0, motor=motor,
                pwm=0, reason='forced_off')
        _require(_uint(row['atMs']) and row['atMs'] >= previous, 'maintenance_initial_time_invalid')
        previous = row['atMs']
    return previous


def _receipts(evidence, request):
    from learning.action_execution import finite

    receipts = evidence['readReceipts']
    lookup = {k: request[k] for k in ('bootId', 'commandId')}
    paths = ('/actions', '/collection_status', '/actions', '/action_outputs',
             '/actions', '/collection_status')
    _require(isinstance(receipts, list) and len(receipts) == len(paths), 'maintenance_reads_missing')
    host = receipts[0]['hostClockId']
    _require(_hex(host, 32), 'maintenance_clock_invalid')
    previous = 0
    for i, (receipt, path) in enumerate(zip(receipts, paths)):
        _expect(receipt, 'maintenance_get_invalid', device='controller', method='GET',
                status=200, hostClockId=host, path=path, query=lookup if i == 2 else {})
        _require('error' not in receipt and isinstance(receipt['json'], dict)
                 and _hex(receipt['sha256'], 64) and _uint(receipt['bytes']) and receipt['bytes'] > 0
                 and receipt['headers']['content-length'] == str(receipt['bytes'])
                 and receipt['headers']['content-type'] == 'application/json', 'maintenance_body_invalid')
        times = [receipt[k] for k in ('requestStartedMonotonic', 'headersAvailableMonotonic',
                                      'bodyReadCompletedMonotonic', 'receivedMonotonic')]
        _require(all(map(finite, times)) and previous <= times[0] and times == sorted(times),
                 'maintenance_get_order_invalid')
        previous = times[-1]
    _require(previous - receipts[0]['requestStartedMonotonic'] <= 4, 'maintenance_reads_expired')
    _require(receipts[0]['sha256'] == receipts[4]['sha256'], 'maintenance_capability_changed')
    return [r['json'] for r in receipts]


def _unknown_output(request, result, receipt, log, uptime):
    from learning.action_execution import checked_record, selected_output_window
    from learning.action_journal import digest

    record = checked_record(receipt, request)
    _expect(record, 'maintenance_unknown_required', state='outcome_unknown', ordinal=1,
            reason='output_unconfirmed', outputOff=True, targetReached=False, overrunMs=0)
    _expect(receipt, 'maintenance_unverified_success', taskSuccess=None, visuallySettled=None)
    _require(digest(record) == digest(result['cancelRecord']), 'maintenance_record_changed')
    start, end, elapsed = (record[k] for k in ('startedAtMs', 'endedAtMs', 'elapsedMs'))
    _require(_initial_outputs(log, request['bootId'], 20) <= start and end <= uptime
             and end - start == elapsed and 540 <= elapsed <= 550, 'maintenance_record_time_invalid')
    # 일반 검사는 미결 명령의 차단 시각·상승 단계 수까지 확정하지 않는다.
    entries = selected_output_window(log, record, 5, 0)['entries']
    drive, stops = entries[:9], entries[9:]
    _require([e['pwm'] for e in drive] == list(range(10, 100, 10))
             and all(e['atMs'] - start >= 50 * i for i, e in enumerate(drive))
             and [e['motor'] for e in stops] == [3, 1, 2, 3, 4, 5]
             and all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in stops)
             and drive[-1]['atMs'] < start + 540 <= stops[0]['atMs']
             and stops[-1]['atMs'] <= end, 'maintenance_incomplete_ramp_unverified')


def validate_before(row, evidence):
    """원행과 보존된 GET 6건을 대조한다. 파일·전체 원장 해시는 호출부에서 대조한다."""
    from learning.action_execution import SCHEMA, finite, sequence_approach
    from learning.action_journal import digest, validate_row

    try:
        request = validate_row(row)
        _require(sequence_approach(request) and row['phase'] == 'outcome_unknown'
                 and evidence['rowSha256'] == digest(row), 'maintenance_row_mismatch')
        report = evidence['operatorReport']
        _require(isinstance(report, str) and tuple(report.split(', ')) == OPERATOR_FIELDS,
                 'maintenance_confirmation_required')
        _expect(evidence, 'maintenance_confirmation_required', kind='pre_maintenance_read_only',
                controlEligible=False, trainingEligible=False,
                originalOutcomeChanged=False, permitFutureNewCommandsOnly=False)
        _require(_hex(evidence['sourceHead'], 40) and finite(evidence['at']) and evidence['at'] > 0
                 and _hex(evidence['snapshotSha256'], 64) and _hex(evidence['resolutionSnapshotSha256'], 64),
                 'maintenance_snapshot_invalid')
        result = row['result']
        _expect(result, 'maintenance_dispatch_unverified', schemaVersion=SCHEMA, commandId=row['commandId'],
                executionState='outcome_unknown', reason='DeviceReadError', dispatchAttempted=True,
                cancelAttempted=True, cancelConfirmed=False, automaticRetry=False,
                trainingEligible=False, physicalArrivalVerified=False)
        _expect(result['outputBaseline'], 'maintenance_baseline_invalid', dropped=0, verifiedOffSequence=5)
        first, status, receipt, log, last, final = _receipts(evidence, request)
        boot = request['bootId']
        _capability(first, last, boot, before=True)
        uptime = _idle(status, boot, 20)
        reads = evidence['readReceipts']
        _uptime(uptime, _idle(final, boot, 20),
                reads[5]['receivedMonotonic'] - reads[1]['requestStartedMonotonic'])
        _unknown_output(request, result, receipt, log, uptime)
        return request
    except (AttributeError, KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError('maintenance_before_invalid') from exc


def collect_after(reader, *, clock=None):
    """ResolutionReader의 읽기 전용 경로만 사용한다. 재시도나 원장 쓰기는 없다."""
    clock = time if clock is None else clock
    try:
        start = clock.monotonic()
        return dict(schemaVersion=AFTER_SCHEMA,
                    initialCapability=deepcopy(reader.capability()),
                    initialStatus=deepcopy(reader.output_status()),
                    outputs=deepcopy(reader.outputs()),
                    outputStatus=deepcopy(reader.output_status()),
                    capability=deepcopy(reader.capability()),
                    readDurationSeconds=clock.monotonic() - start)
    except Exception as exc:
        raise ValueError('maintenance_get_failed') from exc


def validate_after(evidence, old_boot, *, returning=False, sampling=False):
    """새 부팅의 전용 계측 프로필과 초기 정지 상태를 검증하고 부팅 ID만 반환한다."""
    from learning.action_execution import finite

    try:
        _expect(evidence, 'maintenance_after_schema_invalid', schemaVersion=AFTER_SCHEMA)
        duration = evidence['readDurationSeconds']
        _require(finite(duration) and 0 <= duration <= 4, 'maintenance_reads_expired')
        first = evidence['initialCapability']
        boot = first['bootId']
        _require(_hex(old_boot, 32) and _hex(boot, 32) and old_boot != boot, 'maintenance_new_boot_required')
        _capability(first, evidence['capability'], boot, before=False, returning=returning, sampling=sampling)
        off = _initial_outputs(evidence['outputs'], boot, 5)
        initial = _idle(evidence['initialStatus'], boot, 5)
        final = _idle(evidence['outputStatus'], boot, 5)
        _require(off <= initial, 'maintenance_initial_time_invalid')
        _uptime(initial, final, duration)
        return boot
    except (AttributeError, KeyError, TypeError, IndexError, OverflowError) as exc:
        raise ValueError('maintenance_after_invalid') from exc

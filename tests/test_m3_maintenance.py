"""장비와 원장을 사용하지 않는 M3 정비 증거 변조 검사."""
from copy import deepcopy
import hashlib
import json
import unittest
from unittest.mock import Mock, call

from learning.action_execution import SCHEMA, checked_record
from learning.action_journal import digest
from learning.m3_maintenance import (AFTER_SCHEMA, OPERATOR_FIELDS, PROFILE, collect_after,
                                     validate_after, validate_before)


OLD = 'a' * 32
NEW = 'b' * 32


def _status(boot, cursor, uptime):
    return dict(schemaVersion='collection.v1', state='IDLE', uptimeMs=uptime, motorEnabled=False,
                outputProof=dict(schemaVersion='driver_cursor.v1', bootId=boot, stable=True,
                                 sequenceBefore=cursor, sequenceAfter=cursor),
                motors={f'M{i}': dict(speed=0, enabled=False) for i in range(1, 6)},
                teleop=dict(controlActive=False, deadman=False), baseAngle=dict(active=False),
                sensor=dict(connected=True, imuOk=True, simulated=False, faultLatched=False, blocked=False),
                shoulderAngle=dict(active=False, available=True, sensorConnected=True, sensorFresh=True,
                                   sensorReady=True, ageMs=8, angleDeg=190, manualCalibrationUnlock=False,
                                   manualGuardBlocked=False, manualDownBoundaryDeg=120, manualUpBoundaryDeg=280))


def _log(boot):
    return dict(bootId=boot, clockDomain='controller_boot_millis', evidence='driver_write', dropped=0,
                entries=[dict(sequence=m, actionOrdinal=0, motor=m, pwm=0, reason='forced_off', atMs=50)
                         for m in range(1, 6)])


def after():
    capability = dict(schemaVersion='motionbrain.bounded_action.v1', clockDomain='controller_boot_millis',
                      bootId=NEW, enabled=True, active=False, stopOverrun=False, profile=PROFILE,
                      recordCount=0, recordCapacity=1, m3CutoffMs=1100)
    return dict(schemaVersion=AFTER_SCHEMA, initialCapability=capability, capability=deepcopy(capability),
                initialStatus=_status(NEW, 5, 600), outputs=_log(NEW), outputStatus=_status(NEW, 5, 700),
                readDurationSeconds=.3)


def before():
    cid = 'seq-m3-' + 'c' * 32
    request = dict(commandId=cid, bootId=OLD, kind='pulse', motor=3, pwm=95, percent=0,
                   durationMs=550, targetDegrees=0)
    record = dict(request, ordinal=1, state='outcome_unknown', reason='output_unconfirmed',
                  startedAtMs=1000, endedAtMs=1545, elapsedMs=545, overrunMs=0, outputOff=True,
                  targetReached=False, taskSuccess=None, visuallySettled=None)
    record['requestedPwm'] = record.pop('pwm')
    result = dict(schemaVersion=SCHEMA, commandId=cid, executionState='outcome_unknown',
                  dispatchAttempted=True, cancelAttempted=True, cancelConfirmed=False,
                  cancelRecord=checked_record(record, request), automaticRetry=False, trainingEligible=False,
                  physicalArrivalVerified=False, reason='DeviceReadError',
                  outputBaseline=dict(dropped=0, verifiedOffSequence=5))
    row = dict(commandId=cid, fingerprint=hashlib.sha256(json.dumps(request, sort_keys=True).encode()).hexdigest(),
               request=dict(action=request, executorSchema=SCHEMA, createdMonotonic=1.),
               phase='outcome_unknown', result=result, expiresAt=21.)
    log = _log(OLD)
    for step in range(1, 10):
        log['entries'].append(dict(sequence=5 + step, actionOrdinal=1, motor=3, pwm=step * 10,
                                   atMs=1000 + step * 50, reason='driver_write'))
    for i, motor in enumerate([3, 1, 2, 3, 4, 5]):
        log['entries'].append(dict(sequence=15 + i, actionOrdinal=1, motor=motor, pwm=0,
                                   atMs=1540 + i, reason='forced_off'))
    cap = dict(schemaVersion='motionbrain.bounded_action.v1', clockDomain='controller_boot_millis',
               bootId=OLD, enabled=True, active=True, stopOverrun=False, profile='dual_view_sequence_v1',
               recordCount=1, recordCapacity=32)
    receipts = []
    for i, (path, value) in enumerate((
            ('/actions', cap), ('/collection_status', _status(OLD, 20, 2000)), ('/actions', record),
            ('/action_outputs', log), ('/actions', deepcopy(cap)), ('/collection_status', _status(OLD, 20, 2400)))):
        start = 30 + i / 10
        body = json.dumps(value).encode()
        receipts.append(dict(method='GET', device='controller', path=path, status=200, hostClockId='d'*32,
                             query=dict(commandId=cid, bootId=OLD) if i == 2 else {},
                             headers={'content-length': str(len(body)), 'content-type': 'application/json'},
                             bytes=len(body), sha256=hashlib.sha256(body).hexdigest(), json=value,
                             requestStartedMonotonic=start, headersAvailableMonotonic=start + .01,
                             bodyReadCompletedMonotonic=start + .03, receivedMonotonic=start + .05))
    evidence = dict(kind='pre_maintenance_read_only', at=100., operatorReport=', '.join(OPERATOR_FIELDS),
                    controlEligible=False, trainingEligible=False, originalOutcomeChanged=False,
                    permitFutureNewCommandsOnly=False, sourceHead='e'*40, snapshotSha256=digest([row]),
                    resolutionSnapshotSha256=digest({}), rowSha256=digest(row), readReceipts=receipts)
    return row, evidence


class MaintenanceTests(unittest.TestCase):
    def test_original_row_and_latched_controller_remain_unknown(self):
        row, evidence = before()
        original = deepcopy((row, evidence))
        request = validate_before(row, evidence)
        self.assertEqual(request, row['request']['action'])
        self.assertEqual((row, evidence), original)
        request['pwm'] = 0
        self.assertEqual(row['request']['action']['pwm'], 95)
        self.assertEqual(validate_after(after(), OLD), NEW)

    def test_reject_changed_row_even_when_evidence_rehashed(self):
        for mutate in (
                lambda r: r.update(phase='known_terminal'),
                lambda r: r.update(fingerprint='0'*64),
                lambda r: r['request']['action'].update(bootId=NEW),
                lambda r: r['result'].update(cancelConfirmed=True),
                lambda r: r['result'].update(cancelAttempted=False),
                lambda r: r['result'].update(reason='TimeoutError'),
                lambda r: r['result'].update(dispatchAttempted=1),
                lambda r: r['result'].update(trainingEligible=True),
                lambda r: r['result']['cancelRecord'].update(ordinal=True),
                lambda r: r['result']['outputBaseline'].update(verifiedOffSequence=4)):
            row, evidence = before()
            mutate(row)
            evidence['rowSha256'] = digest(row)
            with self.subTest(row=row), self.assertRaises(ValueError):
                validate_before(row, evidence)

    def test_require_operator_and_exact_six_ordered_gets(self):
        for mutate in (
                lambda e: e.update(operatorReport=''),
                lambda e: e.update(operatorReport='점검 중, 모터 전원 분리'),
                lambda e: e.update(operatorReport='모터 전원 분리 예정'),
                lambda e: e.update(operatorReport='모터 전원 분리, 제어기 연결 끊김, 현장 이상 없음'),
                lambda e: e.update(operatorReport=e['operatorReport'] + ', 모터 전원 연결'),
                lambda e: e.update(operatorReport=e['operatorReport'].replace('이상 없음', '이상 있음')),
                lambda e: e.update(permitFutureNewCommandsOnly=True),
                lambda e: e.update(rowSha256='f'*64),
                lambda e: e.update(snapshotSha256='bad'),
                lambda e: e.update(resolutionSnapshotSha256=None),
                lambda e: e['readReceipts'].pop(),
                lambda e: e['readReceipts'].reverse(),
                lambda e: e['readReceipts'][2].update(query={}),
                lambda e: e['readReceipts'][4].update(method='POST'),
                lambda e: e['readReceipts'][5].update(status=404),
                lambda e: e['readReceipts'][0].update(bytes=True),
                lambda e: e['readReceipts'][4].update(sha256='0'*64),
                lambda e: e['readReceipts'][1].update(hostClockId='f'*32),
                lambda e: e['readReceipts'][1].update(requestStartedMonotonic=30),
                lambda e: e['readReceipts'][2].update(receivedMonotonic=float('nan')),
                lambda e: e['readReceipts'][5].update(receivedMonotonic=34.01)):
            row, evidence = before()
            mutate(evidence)
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                validate_before(row, evidence)

    def test_require_matching_latch_and_record_times_even_if_cancel_record_matches(self):
        for changes in (dict(outputOff=False), dict(ordinal=2), dict(state='completed'),
                        dict(reason='cancelled'), dict(targetReached=True), dict(overrunMs=1),
                        dict(startedAtMs=999), dict(elapsedMs=551, endedAtMs=1551),
                        dict(elapsedMs=539, endedAtMs=1539)):
            row, evidence = before()
            evidence['readReceipts'][2]['json'].update(changes)
            row['result']['cancelRecord'].update(changes)
            evidence['rowSha256'] = digest(row)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                validate_before(row, evidence)
        for changes in (dict(active=False), dict(recordCount=2), dict(stopOverrun=0), dict(bootId=NEW)):
            row, evidence = before()
            for i in (0, 4):
                evidence['readReceipts'][i]['json'].update(changes)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                validate_before(row, evidence)

    def test_unknown_requires_nine_rising_writes_and_six_zeroes_by_deadline(self):
        row, evidence = before()
        ramp = evidence['readReceipts'][3]['json']['entries'][5:14]
        for i, entry in enumerate(ramp):
            entry['atMs'] = 1000 + i * 50
        ramp[0]['atMs'] += 1  # 49 ms between the first two writes remains admissible.
        validate_before(row, evidence)
        ramp[-1]['atMs'] -= 1
        with self.assertRaisesRegex(ValueError, 'incomplete_ramp'):
            validate_before(row, evidence)
        for entry in ramp:
            entry['atMs'] = 1000
        with self.assertRaisesRegex(ValueError, 'incomplete_ramp'):
            validate_before(row, evidence)
        for index, changes in ((0, dict(atMs=1001)), (4, dict(actionOrdinal=False)), (5, dict(pwm=11)),
                               (6, dict(sequence=6)), (13, dict(atMs=1540)), (13, dict(pwm=95)),
                               (14, dict(atMs=1539)), (14, dict(pwm=95)), (14, dict(motor=1)),
                               (15, dict(reason='driver_write')), (19, dict(atMs=1546))):
            row, evidence = before()
            evidence['readReceipts'][3]['json']['entries'][index].update(changes)
            with self.subTest(index=index, changes=changes), self.assertRaises(ValueError):
                validate_before(row, evidence)

    def test_uptime_may_not_exceed_read_interval_plus_two_ms(self):
        row, evidence = before()
        status = evidence['readReceipts'][5]['json']
        status['uptimeMs'] = 2452  # 30.10~30.55 s
        validate_before(row, evidence)
        status['uptimeMs'] += 1
        with self.assertRaisesRegex(ValueError, 'uptime_changed'):
            validate_before(row, evidence)
        sample = after()
        sample['readDurationSeconds'] = .098
        validate_after(sample, OLD)
        sample['readDurationSeconds'] = .097
        with self.assertRaisesRegex(ValueError, 'uptime_changed'):
            validate_after(sample, OLD)

    def test_get_only_and_no_retries_on_failed_read(self):
        sample = after()
        reader = Mock(spec=['capability', 'output_status', 'outputs'])
        reader.capability.return_value = sample['capability']
        reader.output_status.side_effect = [sample['initialStatus'], sample['outputStatus']]
        reader.outputs.return_value = sample['outputs']
        clock = Mock()
        clock.monotonic.side_effect = [10., 10.3]
        evidence = collect_after(reader, clock=clock)
        self.assertAlmostEqual(evidence['readDurationSeconds'], .3)
        self.assertEqual(reader.mock_calls, [call.capability(), call.output_status(), call.outputs(),
                                            call.output_status(), call.capability()])
        reader.capability.return_value['active'] = True
        self.assertEqual(validate_after(evidence, OLD), NEW)
        reader.reset_mock()
        reader.output_status.side_effect = TimeoutError()
        with self.assertRaises(ValueError):
            collect_after(reader)
        self.assertEqual(reader.mock_calls, [call.capability(), call.output_status()])

    def test_new_boot_requires_exact_single_measurement_profile_and_empty_registry(self):
        with self.assertRaises(ValueError):
            validate_after(after(), NEW)
        for changes in (dict(active=True), dict(enabled=False), dict(recordCapacity=True),
                        dict(recordCount=False), dict(recordCount=1), dict(profile='dual_view_sequence_v1'),
                        dict(m3CutoffMs=1099), dict(m3CutoffMs=1100.), dict(stopOverrun=True)):
            evidence = after()
            for key in ('initialCapability', 'capability'):
                evidence[key].update(changes)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                validate_after(evidence, OLD)
        for mutate in (lambda e: e['capability'].update(bootId=OLD),
                       lambda e: e.update(readDurationSeconds=4.001),
                       lambda e: e['outputStatus'].update(uptimeMs=599),
                       lambda e: e['outputs'].update(bootId=OLD),
                       lambda e: e['outputs'].update(dropped=1),
                       lambda e: e['outputs']['entries'].pop(),
                       lambda e: e['outputs']['entries'][2].update(pwm=1),
                       lambda e: e['outputs']['entries'][2].update(motor=4),
                       lambda e: e['outputs']['entries'][2].update(reason='driver_write'),
                       lambda e: e['outputs']['entries'][2].update(actionOrdinal=1),
                       lambda e: e['outputs']['entries'].append(dict(e['outputs']['entries'][4], sequence=6))):
            evidence = after()
            mutate(evidence)
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                validate_after(evidence, OLD)

    def test_both_idle_snapshots_before_and_after_must_be_safe(self):
        for mutate in (lambda s: s.update(state='ARMED'), lambda s: s.update(motorEnabled=True),
                       lambda s: s['motors']['M4'].update(speed=False), lambda s: s['motors'].pop('M2'),
                       lambda s: s['outputProof'].update(stable=False),
                       lambda s: s['outputProof'].update(sequenceBefore=19),
                       lambda s: s['teleop'].update(deadman=True), lambda s: s['teleop'].update(controlActive=True),
                       lambda s: s['sensor'].update(simulated=True), lambda s: s['sensor'].update(imuOk=False),
                       lambda s: s['sensor'].update(faultLatched=True), lambda s: s['baseAngle'].update(active=True),
                       lambda s: s['shoulderAngle'].update(active=True),
                       lambda s: s['shoulderAngle'].update(sensorFresh=False)):
            for index, key in ((1, 'initialStatus'), (5, 'outputStatus')):
                row, evidence = before()
                mutate(evidence['readReceipts'][index]['json'])
                with self.subTest(index=index, mutate=mutate), self.assertRaises(ValueError):
                    validate_before(row, evidence)
                evidence = after()
                mutate(evidence[key])
                with self.subTest(key=key, mutate=mutate), self.assertRaises(ValueError):
                    validate_after(evidence, OLD)

"""Gazebo SDK 없이 유한 출력의 시각·소유권·실측 종료 계약을 검증한다."""
import copy
import math
import unittest

from learning.gazebo_deadline import DeadlineDriver, MS, checked_engine_row


EPOCH = 'a' * 32
OWNER = 'b' * 32
OFF = {motor: 0. for motor in range(1, 6)}


def message(command_id='one', *, issued_ms=185, valid_ms=235, duration_ms=550,
            owner=OWNER, epoch=EPOCH):
    return dict(epoch=epoch, owner=owner, issuedAtNs=issued_ms * MS,
                validUntilNs=valid_ms * MS,
                request=dict(bootId=epoch, commandId=command_id, kind='pulse', motor=3,
                             pwm=95, durationMs=duration_ms, targetDegrees=0, percent=0))


def cancellation(command):
    return {key: copy.deepcopy(command[key]) for key in ('epoch', 'owner', 'request')}


class ClockedDriver:
    """측정값을 별도로 주입할 수 있는 1ms callback 호출기. Gazebo 물리 모사가 아니다."""
    def __init__(self):
        self.driver = DeadlineDriver(EPOCH)
        self.time = 0
        self.positions = OFF.copy()
        self.output_history = []

    def step(self, *, measured=None):
        start, end = self.time, self.time + MS
        outputs = self.driver.pre_update(start, end, self.positions)
        self.output_history.append((start, outputs.copy()))
        feedback = outputs if measured is None else measured
        self.driver.post_update(start, end, feedback)
        self.time = end
        return outputs

    def advance(self, target_ms, *, measured=None):
        if target_ms * MS < self.time:
            raise ValueError('test_clock_must_not_rewind')
        while self.time < target_ms * MS:
            self.step(measured=measured)

    def accept(self, command=None, at_ms=200):
        self.advance(at_ms)
        command = command or message()
        result = self.driver.start(command, self.time, self.positions)
        if result != 'accepted':
            raise AssertionError(result)
        return command

    def row(self, command_id='one'):
        return self.driver.snapshot()['rows'][command_id]


class GazeboDeadlineAdmissionTest(unittest.TestCase):
    def test_request_accepted_between_pre_and_post_is_applied_in_that_tick(self):
        clock = ClockedDriver()
        clock.advance(200)
        self.assertEqual(OFF, clock.driver.pre_update(200 * MS, 201 * MS, OFF))
        command = message()
        self.assertEqual('accepted', clock.driver.start(command, 200 * MS, OFF))
        outputs = clock.driver.outputs(OFF)
        self.assertEqual({**OFF, 3: -.095}, outputs)
        clock.driver.post_update(200 * MS, 201 * MS, outputs)
        self.assertEqual(200 * MS, clock.row()['startAppliedAtNs'])
        self.assertEqual(201 * MS, clock.row()['startVerifiedAtNs'])
        self.assertEqual('running', clock.row()['record']['state'])

    def test_initial_ready_requires_measured_zero_for_every_motor(self):
        cases = []
        for motor in OFF:
            missing = OFF.copy()
            del missing[motor]
            cases.append(missing)
            for value in (None, float('nan'), float('inf'), -float('inf'), 1.01e-5):
                cases.append({**OFF, motor: value})
        cases.append({**OFF, 6: 0.})
        for feedback in cases:
            with self.subTest(feedback=feedback):
                clock = ClockedDriver()
                self.assertFalse(clock.driver.snapshot()['ready'])
                clock.step(measured=feedback)
                self.assertFalse(clock.driver.snapshot()['ready'])
                with self.assertRaises(ValueError):
                    clock.driver.start(message(issued_ms=0, valid_ms=20), MS, OFF)
                self.assertEqual([], clock.driver.snapshot()['entries'])

    def test_elapsed_duration_starts_at_engine_accept_not_request_issue(self):
        clock = ClockedDriver()
        command = clock.accept()
        clock.advance(750)
        self.assertEqual('running', clock.row()['record']['state'])
        nonzero = [at for at, outputs in clock.output_history if outputs[3] != 0.]
        self.assertEqual(list(range(200 * MS, 750 * MS, MS)), nonzero)
        self.assertEqual(750 * MS, clock.row()['deadlineNs'])
        self.assertEqual(200, clock.row()['record']['startedAtMs'])
        self.assertEqual(185 * MS, command['issuedAtNs'])

    def test_off_application_and_later_readback_have_distinct_timestamps(self):
        clock = ClockedDriver()
        command = clock.accept()
        clock.advance(750)
        outputs = clock.driver.pre_update(750 * MS, 751 * MS, OFF)
        self.assertEqual(OFF, outputs)
        pending = clock.row()
        self.assertEqual(750 * MS, pending['offAppliedAtNs'])
        self.assertIsNone(pending['offVerifiedAtNs'])
        self.assertFalse(pending['record']['outputOff'])
        self.assertEqual('running', pending['record']['state'])
        clock.driver.post_update(750 * MS, 751 * MS, OFF)
        row = clock.row()
        self.assertEqual(751 * MS, row['offVerifiedAtNs'])
        self.assertEqual(750, row['record']['endedAtMs'])
        self.assertEqual(550, row['record']['elapsedMs'])
        self.assertEqual(0, row['record']['overrunMs'])
        self.assertEqual('completed', checked_engine_row(row, command['request'])['state'])

    def test_expired_or_future_or_foreign_epoch_requests_never_start(self):
        cases = [message(valid_ms=200), message(issued_ms=201, valid_ms=230),
                 message(epoch='c' * 32), message(issued_ms=100, valid_ms=150)]
        altered_boot = message()
        altered_boot['request']['bootId'] = 'c' * 32
        cases.append(altered_boot)
        for command in cases:
            with self.subTest(command=command):
                clock = ClockedDriver()
                clock.advance(200)
                with self.assertRaises(ValueError):
                    clock.driver.start(command, clock.time, OFF)
                self.assertEqual([], clock.driver.snapshot()['entries'])
                self.assertEqual({}, clock.driver.snapshot()['rows'])
                self.assertEqual(OFF, clock.step())

    def test_issue_validity_window_and_nanosecond_alignment_are_checked(self):
        for changes in ({'issuedAtNs': 185 * MS + 1}, {'validUntilNs': 236 * MS},
                        {'validUntilNs': 235 * MS + 1}, {'issuedAtNs': True},
                        {'validUntilNs': 185 * MS}, {'issuedAtNs': -MS}):
            with self.subTest(changes=changes):
                clock = ClockedDriver()
                clock.advance(200)
                with self.assertRaises(ValueError):
                    clock.driver.start({**message(), **changes}, clock.time, OFF)
                self.assertEqual([], clock.driver.snapshot()['entries'])

    def test_engine_accept_rejects_timestamp_different_from_current_tick(self):
        for at in (199 * MS, 201 * MS, 200 * MS + 1):
            with self.subTest(at=at):
                clock = ClockedDriver()
                clock.advance(200)
                with self.assertRaises(ValueError):
                    clock.driver.start(message(), at, OFF)
                self.assertEqual([], clock.driver.snapshot()['entries'])

    def test_duplicate_is_inert_and_changed_payload_same_id_is_rejected(self):
        clock = ClockedDriver()
        command = clock.accept()
        original = clock.driver.snapshot()
        self.assertEqual('duplicate', clock.driver.start(command, clock.time, OFF))
        self.assertEqual(original, clock.driver.snapshot())
        for change in ('pwm', 'durationMs', 'validUntilNs'):
            altered = copy.deepcopy(command)
            if change == 'validUntilNs':
                altered[change] -= MS
            else:
                altered['request'][change] += 1
            with self.subTest(change=change), self.assertRaises(ValueError):
                clock.driver.start(altered, clock.time, OFF)
            self.assertEqual(original, clock.driver.snapshot())
        clock.advance(751)
        final = clock.driver.snapshot()
        self.assertEqual('duplicate', clock.driver.start(command, clock.time, OFF))
        self.assertEqual(final, clock.driver.snapshot())

    def test_one_owner_and_one_active_request_cannot_be_replaced(self):
        clock = ClockedDriver()
        command = clock.accept()
        original = clock.driver.snapshot()
        for other in (message('two'), message('two', owner='d' * 32)):
            with self.subTest(other=other), self.assertRaises(ValueError):
                clock.driver.start(other, clock.time, OFF)
            self.assertEqual(original, clock.driver.snapshot())
        changed_owner_cancel = cancellation(command)
        changed_owner_cancel['owner'] = 'd' * 32
        with self.assertRaises(ValueError):
            clock.driver.cancel(changed_owner_cancel, clock.time)
        self.assertEqual(original, clock.driver.snapshot())
        clock.advance(751)
        with self.assertRaises(ValueError):
            clock.driver.start(message('two', issued_ms=751, valid_ms=780,
                                       owner='d' * 32), clock.time, OFF)

    def test_cancel_before_admission_tombstone_blocks_late_delivery(self):
        clock = ClockedDriver()
        clock.advance(200)
        command = message()
        self.assertFalse(clock.driver.cancel(cancellation(command), clock.time))
        with self.assertRaises(ValueError):
            clock.driver.start(command, clock.time, OFF)
        self.assertEqual([], clock.driver.snapshot()['entries'])

    def test_expired_id_cannot_be_reissued_with_a_new_validity_window(self):
        clock = ClockedDriver()
        clock.advance(200)
        with self.assertRaises(ValueError):
            clock.driver.start(message(valid_ms=200), clock.time, OFF)
        with self.assertRaises(ValueError):
            clock.driver.start(message(issued_ms=200, valid_ms=230), clock.time, OFF)
        self.assertEqual([], clock.driver.snapshot()['entries'])


class GazeboDeadlineStopTest(unittest.TestCase):
    def test_shoulder_pwm_uses_the_bound_speed_and_integer_conversion(self):
        for speed, percent, expected in ((255, 1, 2), (255, 60, 153), (255, 100, 255), (204, 75, 153)):
            with self.subTest(speed=speed, percent=percent):
                clock = ClockedDriver()
                command = message(f'auto-m4-{speed}-' + 'a'*32, duration_ms=1500)
                command['request'].update(kind='shoulder', motor=4, pwm=0,
                                          percent=percent, targetDegrees=181)
                clock.accept(command)
                self.assertEqual(clock.row(command['request']['commandId'])['pwm'], expected)

    def test_shoulder_target_crossing_stops_at_current_engine_tick(self):
        clock = ClockedDriver()
        command = message()
        command['request'].update(kind='shoulder', motor=4, pwm=0,
                                  percent=100, targetDegrees=181)
        clock.accept(command)
        self.assertEqual({**OFF, 4: .255}, clock.step())
        clock.positions[4] = math.radians(1.1)
        self.assertEqual(OFF, clock.step())
        record = checked_engine_row(clock.row(), command['request'])
        self.assertEqual('completed', record['state'])
        self.assertEqual('target_reached', record['reason'])
        self.assertTrue(record['targetReached'])
        self.assertEqual(201, record['endedAtMs'])
        self.assertEqual(1, record['elapsedMs'])

    def test_coupled_axis_response_is_preserved_without_adding_axis_commands(self):
        clock = ClockedDriver()
        clock.accept()
        measured = {**OFF, 2: .0182, 3: -.0949999988, 4: .023}
        self.assertEqual({**OFF, 3: -.095}, clock.step(measured=measured))
        row = clock.row()
        self.assertEqual('running', row['record']['state'])
        self.assertEqual(201 * MS, row['startVerifiedAtNs'])
        self.assertEqual(measured, row['checks'][0]['allVelocities'])
        self.assertEqual({**OFF, 3: -.095}, row['checks'][0]['requestedVelocities'])
        self.assertFalse(clock.driver.snapshot()['failed'])

    def test_start_requires_five_finite_readbacks_even_when_requested_axis_matches(self):
        for motor in OFF:
            for value in ('missing', None, float('nan'), float('inf'), -float('inf')):
                with self.subTest(motor=motor, value=value):
                    clock = ClockedDriver()
                    clock.accept()
                    invalid = {**OFF, 3: -.095}
                    if value == 'missing':
                        del invalid[motor]
                    else:
                        invalid[motor] = value
                    clock.step(measured=invalid)
                    self.assertEqual('outcome_unknown', clock.row()['record']['state'])
                    self.assertIsNone(clock.row()['startVerifiedAtNs'])
                    self.assertEqual(OFF, clock.step())

    def test_missing_or_nonfinite_any_axis_does_not_confirm_off(self):
        for motor in OFF:
            for value in ('missing', None, float('nan'), float('inf'), -float('inf')):
                with self.subTest(motor=motor, value=value):
                    clock = ClockedDriver()
                    clock.accept()
                    clock.advance(750)
                    invalid = OFF.copy()
                    if value == 'missing':
                        del invalid[motor]
                    else:
                        invalid[motor] = value
                    self.assertEqual(OFF, clock.step(measured=invalid))
                    self.assertFalse(clock.row()['record']['outputOff'])
                    self.assertIsNone(clock.row()['offVerifiedAtNs'])
                    self.assertFalse(clock.driver.snapshot()['ready'])
                    self.assertEqual('outcome_unknown', clock.row()['record']['state'])
                    self.assertTrue(clock.driver.snapshot()['failed'])
                    frozen = clock.row()
                    self.assertEqual(OFF, clock.step())
                    self.assertEqual(frozen, clock.row())

    def test_finite_residual_above_off_tolerance_can_wait_but_not_exceed_fifty_ms(self):
        for motor in OFF:
            with self.subTest(motor=motor):
                clock = ClockedDriver()
                clock.accept()
                clock.advance(750)
                feedback = {**OFF, motor: 1.01e-5}
                clock.advance(799, measured=feedback)
                self.assertEqual('running', clock.row()['record']['state'])
                self.assertFalse(clock.row()['record']['outputOff'])
                self.assertIsNone(clock.row()['offVerifiedAtNs'])
                self.assertEqual('one', clock.driver.snapshot()['active'])
                self.assertFalse(clock.driver.snapshot()['ready'])
                self.assertEqual(OFF, clock.step(measured=feedback))
                self.assertEqual('outcome_unknown', clock.row()['record']['state'])
                self.assertTrue(clock.driver.snapshot()['failed'])

    def test_two_and_fifty_ms_off_confirmation_preserves_deadline_and_blocks_next_command(self):
        for delay_ms in (2, 50):
            with self.subTest(delay_ms=delay_ms):
                clock = ClockedDriver()
                command = clock.accept()
                clock.advance(750)
                clock.advance(750 + delay_ms - 1, measured={**OFF, 2: .0182, 4: .023})
                waiting = clock.row()
                self.assertEqual(750 * MS, waiting['offAppliedAtNs'])
                self.assertIsNone(waiting['offVerifiedAtNs'])
                self.assertFalse(waiting['record']['outputOff'])
                self.assertEqual('running', waiting['record']['state'])
                self.assertEqual('one', clock.driver.snapshot()['active'])
                self.assertFalse(clock.driver.snapshot()['ready'])
                now_ms = clock.time // MS
                with self.assertRaises(ValueError):
                    clock.driver.start(message('two', issued_ms=now_ms,
                                               valid_ms=now_ms + 20), clock.time, OFF)
                self.assertEqual(OFF, clock.step())
                row = clock.row()
                record = checked_engine_row(row, command['request'])
                self.assertEqual('completed', record['state'])
                self.assertEqual((750, 550, 0),
                                 (record['endedAtMs'], record['elapsedMs'], record['overrunMs']))
                self.assertEqual((750 + delay_ms) * MS, row['offVerifiedAtNs'])
                self.assertEqual(delay_ms, len(row['offChecks']))
                self.assertTrue(row['offChecks'][-1]['allOff'])
                self.assertTrue(all(not check['allOff'] for check in row['offChecks'][:-1]))
                self.assertEqual([95, 0], [e['pwm'] for e in clock.driver.snapshot()['entries']])

    def test_next_command_after_verified_off_has_its_own_full_duration(self):
        clock = ClockedDriver()
        clock.accept()
        clock.advance(751)
        first = clock.row()
        second = message('two', issued_ms=751, valid_ms=780, duration_ms=50)
        self.assertEqual('accepted', clock.driver.start(second, clock.time, OFF))
        clock.advance(802)
        record = checked_engine_row(clock.row('two'), second['request'])
        self.assertEqual((751, 801, 50),
                         (record['startedAtMs'], record['endedAtMs'], record['elapsedMs']))
        self.assertEqual(2, record['ordinal'])
        self.assertEqual(first, clock.row())
        self.assertEqual([95, 0, 95, 0], [e['pwm'] for e in clock.driver.snapshot()['entries']])

    def test_unknown_start_readback_freezes_receipt_and_blocks_new_request(self):
        clock = ClockedDriver()
        clock.accept()
        clock.step(measured=OFF)
        frozen = clock.row()
        self.assertEqual('outcome_unknown', frozen['record']['state'])
        self.assertTrue(clock.driver.snapshot()['failed'])
        with self.assertRaises(ValueError):
            clock.driver.start(message('two', issued_ms=201, valid_ms=230), clock.time, OFF)
        for _ in range(4):
            self.assertEqual(OFF, clock.step())
            self.assertEqual(frozen['record'], clock.row()['record'])
            self.assertEqual(frozen['checks'], clock.row()['checks'])
            self.assertEqual(frozen['offVerifiedAtNs'], clock.row()['offVerifiedAtNs'])

    def test_unknown_off_readback_is_not_rehabilitated_by_later_zero(self):
        clock = ClockedDriver()
        clock.accept()
        clock.advance(750)
        clock.advance(800, measured={**OFF, 1: .02})
        frozen = clock.row()
        self.assertEqual('outcome_unknown', frozen['record']['state'])
        self.assertFalse(frozen['record']['outputOff'])
        self.assertEqual(50, len(frozen['offChecks']))
        # 최초 유효 0이 51ms 뒤에 도착해도 이미 확정된 unknown을 복구하지 않는다.
        for _ in range(4):
            self.assertEqual(OFF, clock.step())
            self.assertEqual(frozen, clock.row())
        with self.assertRaises(ValueError):
            clock.driver.start(message('two', issued_ms=804, valid_ms=830), clock.time, OFF)

    def test_cancel_before_deadline_wins_once_and_final_receipt_stays_fixed(self):
        clock = ClockedDriver()
        command = clock.accept()
        clock.advance(749)
        self.assertTrue(clock.driver.cancel(cancellation(command), clock.time))
        self.assertFalse(clock.driver.cancel(cancellation(command), clock.time))
        self.assertEqual(OFF, clock.step())
        final = clock.row()
        self.assertEqual('cancelled', final['record']['state'])
        self.assertEqual(549, final['record']['elapsedMs'])
        clock.advance(755)
        self.assertEqual(final, clock.row())
        self.assertFalse(clock.driver.cancel(cancellation(command), clock.time))
        self.assertEqual(final, clock.row())
        self.assertEqual([95, 0], [e['pwm'] for e in clock.driver.snapshot()['entries']])

    def test_deadline_wins_exactly_simultaneous_cancel_in_either_callback_order(self):
        for cancel_first in (True, False):
            with self.subTest(cancel_first=cancel_first):
                clock = ClockedDriver()
                command = clock.accept()
                clock.advance(750)
                if cancel_first:
                    self.assertFalse(clock.driver.cancel(cancellation(command), clock.time))
                outputs = clock.driver.pre_update(750 * MS, 751 * MS, OFF)
                if not cancel_first:
                    self.assertFalse(clock.driver.cancel(cancellation(command), clock.time))
                self.assertEqual(OFF, outputs)
                clock.driver.post_update(750 * MS, 751 * MS, OFF)
                self.assertEqual('completed', clock.row()['record']['state'])
                self.assertEqual(550, clock.row()['record']['elapsedMs'])
                self.assertEqual([95, 0], [e['pwm'] for e in clock.driver.snapshot()['entries']])

    def test_cancel_with_stale_timestamp_cannot_backdate_terminal(self):
        clock = ClockedDriver()
        command = clock.accept()
        clock.advance(210)
        before = clock.row()
        with self.assertRaises(ValueError):
            clock.driver.cancel(cancellation(command), 199 * MS)
        self.assertEqual(before, clock.row())

    def test_snapshot_is_detached_from_running_and_terminal_receipts(self):
        clock = ClockedDriver()
        clock.accept()
        for target in (201, 751):
            clock.advance(target)
            original = clock.driver.snapshot()
            altered = clock.driver.snapshot()
            altered['rows']['one']['record']['state'] = 'invented'
            altered['rows']['one']['checks'].clear()
            altered['entries'].clear()
            self.assertEqual(original, clock.driver.snapshot())


class GazeboDeadlineClockAndReceiptTest(unittest.TestCase):
    def test_nonuniform_unaligned_or_reversed_step_stops_and_preserves_raw_fault(self):
        for start, end in ((201 * MS, 203 * MS), (201 * MS + 1, 202 * MS + 1),
                           (200 * MS, 201 * MS), (201 * MS, 200 * MS)):
            with self.subTest(start=start, end=end):
                clock = ClockedDriver()
                clock.accept()
                clock.advance(201)
                self.assertEqual(OFF, clock.driver.pre_update(start, end, OFF))
                snapshot = clock.driver.snapshot()
                self.assertTrue(snapshot['failed'])
                fault = snapshot['fault']
                self.assertEqual((start, end, 201 * MS),
                                 (fault['startNs'], fault['endNs'], fault['expectedNs']))
                self.assertTrue(fault['code'])
                with self.assertRaises(ValueError):
                    clock.driver.start(message('two'), start, OFF)
                clock.driver.pre_update(end, end + 2 * MS, OFF)
                self.assertEqual(fault, clock.driver.snapshot()['fault'])

    def test_post_without_matching_pre_cannot_create_ready_or_terminal(self):
        initial = ClockedDriver()
        initial.driver.post_update(0, MS, OFF)
        self.assertFalse(initial.driver.snapshot()['ready'])
        self.assertTrue(initial.driver.snapshot()['failed'])
        clock = ClockedDriver()
        clock.accept()
        clock.advance(750)
        clock.driver.pre_update(750 * MS, 751 * MS, OFF)
        clock.driver.post_update(749 * MS, 750 * MS, OFF)
        self.assertTrue(clock.driver.snapshot()['failed'])
        self.assertNotEqual('completed', clock.row()['record']['state'])

    def completed(self):
        clock = ClockedDriver()
        command = clock.accept()
        clock.advance(751)
        row = clock.row()
        self.assertEqual('completed', checked_engine_row(row, command['request'])['state'])
        return command, row

    def test_terminal_validator_requires_all_five_finite_off_measurements(self):
        command, row = self.completed()
        for motor in OFF:
            for value in ('missing', None, float('nan'), float('inf'), 1.01e-5):
                forged = copy.deepcopy(row)
                readings = forged['checks'][-1]['allVelocities']
                if value == 'missing':
                    del readings[motor]
                else:
                    readings[motor] = value
                with self.subTest(motor=motor, value=value), self.assertRaises(ValueError):
                    checked_engine_row(forged, command['request'])

    def test_terminal_validator_rejects_off_readback_from_a_different_step(self):
        command, row = self.completed()
        for changes in ({'stepStartNs': 749 * MS, 'stepEndNs': 750 * MS},
                        {'stepStartNs': 749 * MS, 'stepEndNs': 751 * MS},
                        {'verifiedAtNs': 750 * MS}):
            forged = copy.deepcopy(row)
            forged['checks'][-1].update(changes)
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                checked_engine_row(forged, command['request'])

    def test_terminal_validator_rejects_a_forged_fifty_one_ms_off_confirmation(self):
        command, row = self.completed()
        forged = copy.deepcopy(row)
        forged['offVerifiedAtNs'] = 801 * MS
        forged['checks'][-1].update(verifiedAtNs=801 * MS,
                                   stepStartNs=800 * MS, stepEndNs=801 * MS)
        with self.assertRaises(ValueError):
            checked_engine_row(forged, command['request'])

    def test_terminal_validator_requires_original_five_finite_start_readings(self):
        command, row = self.completed()
        for motor in OFF:
            for value in ('missing', None, float('nan'), float('inf'), -float('inf')):
                forged = copy.deepcopy(row)
                readings = forged['checks'][0]['allVelocities']
                if value == 'missing':
                    del readings[motor]
                else:
                    readings[motor] = value
                with self.subTest(motor=motor, value=value), self.assertRaises(ValueError):
                    checked_engine_row(forged, command['request'])


if __name__ == '__main__':
    unittest.main()

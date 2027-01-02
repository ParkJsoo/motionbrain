"""실제 M4 제어·유한 실행·타이머·호스트 기록 검증을 가상 시각으로 연결한다.

센서 값·합성 응답·기한은 소프트웨어 분기용 입력이며 실물 응답/새 실행 프로필이 아니다.
"""
import itertools
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from learning.action_execution import canonical_request, checked_record, selected_outputs


ROOT = Path(__file__).resolve().parents[1]


class BoundedShoulderNativeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = next((p for n in ("clang++", "g++", "c++") if (p := shutil.which(n))), None)
        if not compiler:
            raise unittest.SkipTest("C++ compiler unavailable; integrated M4 contract not executed")
        cls.temp = tempfile.TemporaryDirectory(prefix="motionbrain-bounded-shoulder-")
        cls.addClassCleanup(cls.temp.cleanup)
        cls.binary = Path(cls.temp.name) / "bounded-shoulder"
        flags = []
        if sys.platform == "darwin" and shutil.which("xcrun"):
            sdk = subprocess.run(["xcrun", "--sdk", "macosx", "--show-sdk-path"],
                                 capture_output=True, text=True, check=True, timeout=30).stdout.strip()
            flags = ["-isysroot", sdk]
        command = [compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", *flags,
                   "-DMOTIONBRAIN_ENABLE_BOUNDED_ACTIONS=1", "-DMOTIONBRAIN_DUAL_VIEW_TIMER=1"]
        for path in ("tests/native/bounded_shoulder_stubs", "tests/native/service_stubs",
                     "tests/native/shoulder_stubs", "tests/native/stubs", "src",
                     "tests/native/whole_arm_stubs"):
            command += ["-I", str(ROOT / path)]
        command += [str(ROOT / path) for path in (
            "tests/native/test_bounded_shoulder_service.cpp",
            "src/control/shoulder_angle_controller.cpp", "src/motion/robot_arm.cpp",
            "src/control/bounded_action_service.cpp", "src/control/bounded_action_executor.cpp",
            "src/motor/motor_driver.cpp", "src/motor/bounded_pwm_deadline.cpp",
            "src/control/command_bus.cpp")]
        cls.sequence = Path(cls.temp.name) / "sequence"
        cls.trace = Path(cls.temp.name) / "trace"
        cls.v2 = Path(cls.temp.name) / "sequence-v2"
        cls.manual = Path(cls.temp.name) / "manual"
        cls.ops = Path(cls.temp.name) / "ops"
        for binary in (cls.binary, cls.sequence, cls.trace, cls.v2, cls.manual, cls.ops):
            variant = [] if binary == cls.binary else ["-DMOTIONBRAIN_DUAL_VIEW_SEQUENCE=1"]
            if binary == cls.manual:
                variant += ["-DMOTIONBRAIN_MANUAL_ONLY=1"]
            if binary == cls.ops:
                variant += ["-DMOTIONBRAIN_OPS_MANUAL=1"]
            if binary in (cls.v2, cls.manual, cls.ops):
                variant += ["-DMOTIONBRAIN_DUAL_VIEW_SEQUENCE_V2=1", str(ROOT / "src/network/manual_control_lease.cpp")]
            if binary == cls.trace:
                variant += ["-DMOTIONBRAIN_M4_MOTION_TRACE=1", str(ROOT / "src/control/m4_motion_trace.cpp")]
            result = subprocess.run([*command, *variant, "-o", str(binary)],
                                    capture_output=True, text=True, timeout=60)
            if result.returncode:
                raise AssertionError("Integrated M4 compilation failed:\n" + result.stderr)

    def v2_case(self, mode, binary=None):
        out = subprocess.run([str(binary or self.v2), 'v2-'+mode], capture_output=True, text=True, timeout=10)
        self.assertEqual(out.returncode, 0, out.stderr)
        return [json.loads(line) for line in out.stdout.splitlines()]

    def test_ops_arm_reserves_manual_until_disarm(self):
        self.v2_case('ops', self.ops)

    def test_manual_only_uses_v2_interlocks_without_action_executor(self):
        status, outputs = self.v2_case('identity', self.manual)
        self.assertEqual(status['profile'], 'manual_only_v1')
        self.assertFalse(status['enabled'])
        self.assertTrue(status['manualReady'])
        self.assertEqual(status['bootId'], outputs['bootId'])
        self.assertEqual(status['clockDomain'], outputs['clockDomain'])
        self.assertEqual(status['clockDomain'], 'controller_boot_millis')
        self.assertEqual([row['pwm'] for row in outputs['entries']], [0] * 5)
        self.assertNotIn('graspClose', status)
        for mode in ('manual', 'manual-grip', 'manual-grip-stop', 'route-failure'):
            with self.subTest(mode=mode):
                self.assertEqual(self.v2_case(mode, self.manual), self.v2_case(mode))

    def test_full_scale_pwm_and_ordinary_angle(self):
        from learning.action_execution import selected_output_window
        for mode, peak in [('close-full', -255), ('open-full', 255), ('pulse-low', 1),
                           ('m4-full', 255), ('m4-general-angle', 153)]:
            with self.subTest(mode=mode):
                (status, record, log), = self.v2_case(mode)
                self.assertEqual(status['fullScalePwm'], 255)
                self.assertEqual(status['graspPwm'], 'c105e0ff')
                self.assertFalse(status['sequenceLocked'])
                self.assertTrue(record['outputOff'])
                rows = [e for e in log['entries'] if e['actionOrdinal'] == record['ordinal']]
                self.assertEqual(max((e['pwm'] for e in rows), key=abs), peak)
                self.assertEqual([e['pwm'] for e in rows[-5:]], [0]*5)
                selected_output_window(log, record, 5, 0)

    def test_sequence_v2_planned_stop_and_32_ids(self):
        (first, planned, _), (last, complete, log) = self.v2_case('chain')
        self.assertEqual(first['profile'], 'dual_view_sequence_v2')
        self.assertEqual((first['stopReserveMs'], first['shoulderDownCutoffMs']), (100, 650))
        self.assertEqual((planned['state'], planned['reason'], planned['elapsedMs'], planned['cancelApplied']),
                         ('completed', 'planned_stop', 250, True))
        self.assertEqual((last['recordCount'], last['recordCapacity'], last['sequenceLocked']), (32, 32, False))
        self.assertEqual((complete['state'], complete['reason'], complete['elapsedMs']),
                         ('completed', 'duration_elapsed', 897))
        self.assertGreater(log['dropped'], 0)
        self.assertEqual([e['motor'] for e in log['entries'][-5:]], [1, 2, 3, 4, 5])
        (_, race, _), = self.v2_case('race')
        self.assertFalse(race['cancelApplied'])
        self.assertEqual(race['reason'], 'duration_elapsed')

    def test_v2_gripper_pin_snapshot_is_read_only(self):
        snapshot, = self.v2_case('gripper-pins')
        self.assertEqual(snapshot, dict(speed=0, pins=dict(
            gpioEnable=5, inputEnable=3, inputHigh=1, openDrain=1,
            mux=[2, 2, 1], route=[256, 0xc22, 71], channel=2, timer=0x800008)))

    def test_driver_readback_stops_all_without_claiming_chip_feedback(self):
        for binary in (self.manual, self.v2):
            for mode, reason in (('pin', 'direction_pin'), ('latch', 'direction_latch'),
                                 ('route', 'pwm_route'), ('duty', 'pwm_duty'), ('idle', 'pwm_duty')):
                with self.subTest(build=binary.name, case=mode):
                    before, tripped, after = self.v2_case('driver-' + mode, binary)
                    diag = tripped['driverDiagnostics']
                    self.assertEqual(before['driverDiagnostics'], dict(
                        chipFault=None, terminalVoltage=None, checkedDriveMask=0, firstFault=None))
                    self.assertEqual(tripped, after)
                    self.assertIsNone(diag['chipFault'])
                    self.assertIsNone(diag['terminalVoltage'])
                    self.assertEqual(diag['checkedDriveMask'], 0 if mode == 'idle' else 1)
                    fault = diag['firstFault']
                    self.assertEqual(fault['reason'], reason)
                    self.assertEqual((fault['driver'], fault['motor'], fault['expectedPwm']),
                                     (3, 5, 0) if mode == 'idle' else (1, 1, 10))
            self.assertIsNone(self.v2_case('driver-expiry', binary)[0]['driverDiagnostics']['firstFault'])

    def test_v2_stop_register_mismatch_keeps_first_terminal_record(self):
        for mode in ('sequence-readback', 'off-route', 'off-stuck', 'off-settling', 'running-route',
                     'sequence-first-expiry', 'sequence-last-expiry', 'sequence-stop-race'):
            with self.subTest(mode=mode):
                self.assertEqual(self.v2_case(mode), [])

    def test_v2_changed_pulse_cancels_before_next_output_or_planned_stop(self):
        for motor, change in itertools.product((1, 2, 3, 5), range(5)):
            with self.subTest(motor=motor, change=change):
                self.assertEqual(self.v2_case(f'pulse-owner-{motor}-{change}'), [])

    def test_v2_ui_lease_and_sequence_ownership(self):
        for mode in ('manual', 'manual-conflict', 'route-failure'):
            with self.subTest(mode=mode):
                self.assertEqual(self.v2_case(mode), [])

    def test_v2_renewed_manual_open_ramp(self):
        # 축, 부호 있는 입력 백분율, 최대 PWM 크기, 첫 출력부터 목표 도달까지 걸린 ms
        self.assertEqual(self.v2_case('manual-grip'), [
            [1, 80, 204, 625], [1, 50, 127, 425], [1, 100, 255, 750],
            [1, 1, 2, 0], [1, 10, 25, 100],
            [1, -80, 204, 1000], [1, -100, 255, 1250], [2, 80, 204, 1000],
        ])
        self.assertEqual(self.v2_case('manual-grip-stop'), [])

    def test_v2_keeps_last_slot_until_the_full_release(self):
        for mode in ('reserve-release', 'reserve-partial'):
            rows = self.v2_case(mode)
            self.assertEqual([(s['recordCount'], s['releasePending']) for s, _, _ in rows],
                             [(1, False), (30, True), (31, True), (32, False)])
            _, release, _ = rows[-1]
            self.assertEqual((release['motor'], release['requestedPwm'], release['durationMs']),
                             (1, 153, 1500))
            self.assertEqual(release['reason'], 'duration_elapsed')
            self.assertTrue(release['outputOff'])

    def test_v2_interrupted_last_release_stays_recorded_and_locked(self):
        status, release, _ = self.v2_case('reserve-interrupted')[-1]
        self.assertEqual(status['recordCount'], 32)
        self.assertTrue(status['releasePending'] and status['sequenceLocked'])
        self.assertEqual(release['state'], 'cancelled')
        self.assertTrue(release['outputOff'])

    def test_v2_grasp_reserved_close_and_verified_release(self):
        rows = self.v2_case('grasp-cycle')
        self.assertEqual(len(rows), 7)
        for i, (status, record, log) in enumerate(rows):
            self.assertEqual(status['graspClose'], 'c105e001')
            self.assertEqual(status['recordCount'], i+1)
            self.assertIs(status['releasePending'], i != 5)
            self.assertFalse(status['sequenceLocked'])
            self.assertEqual(record['state'], 'completed')
            self.assertTrue(record['outputOff'])
            self.assertEqual(record['reason'], 'planned_stop' if i == 2 else 'duration_elapsed')
            if i not in (0, 5, 6):
                continue
            sign = 1 if i == 5 else -1
            self.assertEqual(record['commandId'].startswith('seq-v2-c105e001'), sign < 0)
            self.assertEqual((record['motor'], record['requestedPwm'], record['durationMs']), (1, sign*153, 1500))
            entries = [e for e in log['entries'] if e['actionOrdinal'] == i+1]
            self.assertEqual([e['pwm'] for e in entries if e['pwm']],
                             [sign * min(10*k, 153) for k in range(1, 17)])
            self.assertEqual([e['motor'] for e in entries[-6:]], [1,1,2,3,4,5])
            self.assertTrue(all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in entries[-6:]))
            self.assertEqual((entries[-6]['atMs']-record['startedAtMs']) % 2**32, 1397)

    def test_v2_grasp_planned_stop_cancel_and_missing_drive(self):
        for mode, state, reason in (
                ('grasp-stop', 'completed', 'planned_stop'),
                ('grasp-ramp-stop', 'completed', 'planned_stop'),
                ('grasp-cancel', 'cancelled', 'cancelled'),
                ('grasp-ramp-cancel', 'cancelled', 'cancelled'),
                ('grasp-no-drive', 'outcome_unknown', 'output_unconfirmed')):
            with self.subTest(mode=mode):
                (status, record, log), = self.v2_case(mode)
                self.assertEqual((record['state'], record['reason']), (state, reason))
                self.assertEqual(record['cancelApplied'], reason == 'planned_stop')
                self.assertTrue(record['outputOff'])
                self.assertEqual(status['sequenceLocked'], reason != 'planned_stop')
                self.assertEqual([e['motor'] for e in log['entries'][-5:]], [1,2,3,4,5])
                self.assertTrue(all(e['pwm'] == 0 for e in log['entries'][-5:]))

    def test_v2_grasp_ramp_only_on_reserved_close_and_no_catchup(self):
        for mode in ('grasp-ramp-cycle', 'grasp-ramp-delay'):
            rows = self.v2_case(mode)
            self.assertEqual(len(rows), 7 if mode == 'grasp-ramp-cycle' else 1)
            for i, (status, record, log) in enumerate(rows):
                self.assertEqual((status['graspClose'], status['graspRamp']), ('c105e001', 'c105e002'))
                self.assertFalse(status['sequenceLocked'])
                self.assertEqual(record['commandId'].startswith('seq-v2-c105e002'), i == 0)
                entries = [e for e in log['entries'] if e['actionOrdinal'] == i+1]
                times = [(e['atMs']-record['startedAtMs']) % 2**32 for e in entries if e['pwm']]
                gaps = [b-a for a, b in zip(times, times[1:])]
                self.assertTrue(gaps)
                expected = [35 if i == 0 else 50] * len(gaps)
                if mode == 'grasp-ramp-delay':
                    expected[2] += 24
                self.assertEqual(gaps, expected)
                if i:
                    continue
                self.assertEqual((record['requestedPwm'], record['durationMs']), (-153, 1500))
                self.assertEqual([e['pwm'] for e in entries], [-10*k for k in range(1,16)]+[-153]+[0]*6)
                self.assertEqual((entries[-6]['atMs']-record['startedAtMs']) % 2**32, 1397)
                self.assertEqual([e['motor'] for e in entries[-6:]], [1,1,2,3,4,5])

    def test_v2_partial_open_timer_completion_does_not_unlock_close(self):
        status, record, log = self.v2_case('grasp-partial-open')[-1]
        self.assertEqual(status['recordCount'], 6)
        self.assertFalse(status['sequenceLocked'])
        self.assertEqual((record['requestedPwm'], record['durationMs']), (153, 1500))
        self.assertEqual((record['state'], record['reason']), ('completed', 'duration_elapsed'))
        writes = [e for e in log['entries'] if e['actionOrdinal'] == record['ordinal']]
        self.assertEqual([e['pwm'] for e in writes], [10]+[0]*6)
        self.assertEqual((writes[1]['atMs']-record['startedAtMs']) % 2**32, 1397)

    def test_sequence_v2_pulse_cutoff_jitter(self):
        from learning.action_execution import selected_output_window
        for mode, off in [('base-extended', 1397), ('base-now', 1317), ('base-jitter', 1318), ('base-limit', 1320), ('base-late', 1321)]:
            with self.subTest(mode=mode):
                (status, record, log), = self.v2_case(mode)
                rows = log['entries']
                self.assertEqual((rows[-6]['atMs']-record['startedAtMs']) % 2**32, off)
                self.assertEqual([e['pwm'] for e in rows[-6:]], [0]*6)
                if mode == 'base-extended':
                    self.assertEqual((record['requestedPwm'], record['durationMs']), (-204, 1500))
                    self.assertEqual(rows[-7]['pwm'], -204)
                late = off > record['durationMs']-100
                self.assertEqual(status['sequenceLocked'], late)
                if late:
                    self.assertEqual((record['state'], record['reason']), ('outcome_unknown', 'output_unconfirmed'))
                    continue
                self.assertEqual(record['reason'], 'duration_elapsed')
                selected_output_window(log, record, 5, 0)

    def test_read_stream_preserves_stop_and_cancel_records_and_outputs(self):
        for mode, baseline in [('stream-stop', 'base-stop'), ('stream-cancel', 'cancel')]:
            with self.subTest(mode=mode):
                self.assertEqual(self.v2_case(mode, self.ops), self.v2_case(baseline, self.ops))

    def test_v2_base_ramp_only_changes_cadence(self):
        for mode in ('base-now', 'base-left', 'base-gap', 'base-stop', 'race'):
            with self.subTest(mode=mode):
                (status, record, log), = self.v2_case(mode)
                drive = [e for e in log['entries'] if e['pwm']]
                times = [(e['atMs']-record['startedAtMs']) % 2**32 for e in drive]
                interval = 50 if mode == 'race' else 25
                self.assertFalse(status['sequenceLocked'])
                self.assertTrue(all(b-a >= interval for a, b in zip(times, times[1:])))
                self.assertEqual(times[1]-times[0], interval)
                if mode == 'base-gap':
                    self.assertEqual(times[3]-times[2], interval + 24)
                    self.assertEqual(times[4]-times[3], interval)
                if mode == 'race':
                    self.assertEqual(record['motor'], 3)
                    continue
                sign = 1 if mode == 'base-left' else -1
                self.assertEqual([e['pwm'] for e in drive],
                                 [sign * min(10*i, 204) for i in range(1, len(drive)+1)])
                if mode == 'base-stop':
                    self.assertEqual(record['reason'], 'planned_stop')
                    self.assertLess(times[-1], 250)
                else:
                    self.assertEqual(len(drive), 21)
                    self.assertLessEqual(times[-1], 625 if mode == 'base-gap' else 525)
                    self.assertGreaterEqual(record['elapsedMs']-times[-1], 692)

    def test_sequence_v2_faults_block_new_ids(self):
        for mode, state, reason in (
                ('stall', 'cancelled', 'state_changed'), ('pending', 'cancelled', 'operator_override'),
                ('cancel', 'cancelled', 'cancelled'), ('no-drive', 'outcome_unknown', 'output_unconfirmed'),
                ('m4-miss', 'failed', 'controller_failed'), ('m4-fault', 'cancelled', 'state_changed'),
                ('m4-timeout', 'timed_out', 'deadline_exceeded')):
            with self.subTest(mode=mode):
                (status, record, _), = self.v2_case(mode)
                self.assertTrue(status['sequenceLocked'])
                self.assertEqual((record['state'], record['reason']), (state, reason))

    def test_sequence_v2_m4_drive_then_settle_and_return(self):
        (_, down, log), (_, up, _) = self.v2_case('m4-return')
        for record in (down, up):
            self.assertTrue(record['targetReached'])
            self.assertEqual((record['state'], record['reason']), ('completed', 'target_reached'))
        first_off = next(e for e in log['entries'] if e['actionOrdinal'] and not e['pwm'])
        self.assertEqual((first_off['atMs']-down['startedAtMs']) % 2**32, 650)
        self.assertGreaterEqual(down['elapsedMs'], 650 + 600)
        (_, stop, _), = self.v2_case('m4-stop')
        self.assertEqual((stop['reason'], stop['targetReached']), ('planned_stop', False))

    def test_shoulder_reentry_planned_stop_is_not_arrival(self):
        from learning.action_execution import check_v2_shoulder
        (_, rec, log), = self.v2_case('m4-reentry')
        self.assertEqual((rec['state'], rec['reason'], rec['targetReached']),
                         ('completed', 'planned_stop', False))
        self.assertEqual((rec['targetDegrees'], rec['percent'], rec['durationMs']), (218.5, 60, 1500))
        entries = [e for e in log['entries'] if e['actionOrdinal']]
        self.assertTrue(any(e['pwm'] for e in entries))
        self.assertTrue(all(-153 <= e['pwm'] <= 0 for e in entries))
        check_v2_shoulder(rec, entries)

    def test_v2_reentry_one_sensor_step_before_first_pwm(self):
        from learning.action_execution import check_v2_shoulder

        targets = {'step': 218.5, 'low': 218.5, 'target': 218.625, 'speed': 218.5, 'duration': 218.5, 'depth': 217.5,
                   'depth-first': 216.875, 'depth-next': 216.125}
        for case, target in targets.items():  # 첫 표본만 한 단계 하락
            with self.subTest(case=case):
                (status, rec, log), = self.v2_case('m4-reentry-' + case)
                self.assertEqual(rec['targetDegrees'], target)
                entries = [e for e in log['entries'] if e['actionOrdinal']]
                self.assertFalse(status['sequenceLocked'])
                self.assertEqual((rec['reason'], rec['elapsedMs'], rec['targetReached'], rec['cancelApplied']),
                                 ('planned_stop', 502, False, True))
                self.assertEqual([e['pwm'] for e in entries], list(range(-10, -101, -10)) + [0]*6)
                check_v2_shoulder(rec, entries)

    def test_v2_depth_descent_grid_and_direction(self):
        from learning.action_execution import check_v2_shoulder
        from learning.m4_round_trip import STEP, sensor_degrees

        # 격자의 모든 목표에 대해 실제 센서가 표현 가능한 시작점과 첫 한 단계 변동을 쓴다.
        for eighths in range(1684, 1749):
            target = eighths / 8
            start = sensor_degrees(round((target + .75 + 24.35) / STEP))
            with self.subTest(target=target):
                (status, rec, log), = self.v2_case(f'm4-reentry-grid-{eighths}-{start:.8f}')
                self.assertFalse(status['sequenceLocked'])
                self.assertTrue(rec['commandId'].startswith('auto-m4-255-d3e970a1'))
                self.assertEqual(status['depthDescentGrid'], 'd3e970a1')
                self.assertEqual(status['depthDescentMinEighths'], 1684)
                self.assertEqual((rec['targetDegrees'], rec['percent'], rec['durationMs']), (target, 60, 1500))
                self.assertEqual((rec['reason'], rec['elapsedMs'], rec['targetReached']),
                                 ('planned_stop', 502, False))
                entries = [e for e in log['entries'] if e['actionOrdinal']]
                self.assertEqual([e['pwm'] for e in entries], list(range(-10, -101, -10)) + [0]*6)
                check_v2_shoulder(rec, entries)

    def test_v2_depth_descent_admission_edges_and_cutoff(self):
        # 216°는 기존 220→216° 왕복과 겹친다. 새 표식에서만 짧은 하강을 엄격히 검사한다.
        for start in (220, 217.001, 216.492, 216, 215.25):
            with self.subTest(start=start):
                (status, rec, log), = self.v2_case(f'm4-reentry-grid-1728-{start}-blocked')
                self.assertTrue(status['sequenceLocked'])
                self.assertEqual((rec['state'], rec['reason'], rec['outputOff']), ('failed', 'start_failed', True))
                self.assertFalse(any(e['pwm'] for e in log['entries']))
        for start in (216.493, 217):
            with self.subTest(start=start):
                (status, rec, log), = self.v2_case(f'm4-reentry-grid-1728-{start}-miss')
                self.assertTrue(status['sequenceLocked'])
                self.assertEqual((rec['state'], rec['reason'], rec['outputOff']), ('failed', 'controller_failed', True))
                entries = [e for e in log['entries'] if e['actionOrdinal']]
                first_off = next(i for i, e in enumerate(entries) if not e['pwm'])
                self.assertGreater(first_off, 0)
                self.assertTrue(all(-153 <= e['pwm'] < 0 for e in entries[:first_off]))
                self.assertFalse(any(e['pwm'] for e in entries[first_off:]))
                self.assertEqual((entries[first_off]['atMs']-rec['startedAtMs']) % 2**32, 650)
                self.assertGreaterEqual(rec['elapsedMs'], 650 + 600)

    def test_v2_reentry_first_sample_can_stop_without_drive_and_other_commands_keep_lead(self):
        for case in ('too-close', 'depth-close', 'depth-far', 'depth-reverse'):
            (status, rec, log), = self.v2_case('m4-reentry-' + case)
            self.assertTrue(status['sequenceLocked'])
            self.assertEqual((rec['state'], rec['reason'], rec['outputOff']), ('failed', 'start_failed', True))
            self.assertFalse(any(e['pwm'] for e in log['entries']))
        # 첫 표본이 이미 정지 창 안이면 PWM을 강제하지 않는다.
        for case in ('threshold', 'depth-threshold', 'long'):
            with self.subTest(case=case):
                (status, rec, log), = self.v2_case('m4-reentry-' + case)
                entries = [e for e in log['entries'] if e['actionOrdinal']]
                self.assertTrue(status['sequenceLocked'])
                self.assertEqual((rec['state'], rec['reason'], rec['cancelApplied']),
                                 ('outcome_unknown', 'output_unconfirmed', False))
                self.assertEqual([e['pwm'] for e in entries], [0]*7)
                self.assertEqual([(e['atMs']-rec['startedAtMs']) % 2**32 for e in entries],
                                 [32] + [502]*6)

    def test_v2_reentry_stops_at_threshold_or_cutoff_then_checks_settled_target(self):
        from learning.action_execution import check_v2_shoulder

        for case, cutoff, reached in [('arrive', 232, True), ('miss', 650, False)]:
            with self.subTest(case=case):
                (status, rec, log), = self.v2_case('m4-reentry-' + case)
                entries = [e for e in log['entries'] if e['actionOrdinal']]
                first_off = next(e for e in entries if not e['pwm'])
                self.assertEqual((first_off['atMs']-rec['startedAtMs']) % 2**32, cutoff)
                self.assertGreaterEqual(rec['elapsedMs'], cutoff + 600)
                self.assertEqual(rec['targetReached'], reached)
                self.assertEqual(status['sequenceLocked'], not reached)
                self.assertEqual(rec['reason'], 'target_reached' if reached else 'controller_failed')
                self.assertTrue(any(e['pwm'] for e in entries))
                self.assertTrue(all(-153 <= e['pwm'] <= 0 for e in entries))
                self.assertTrue(all((e['atMs']-rec['startedAtMs']) % 2**32 < cutoff
                                    for e in entries if e['pwm']))
                check_v2_shoulder(rec, entries)

    def test_sequence_v2_quantized_round_trips(self):
        from learning.m4_round_trip import OBSERVED_RAW, table_targets

        # V1과 동일한 48조건. 센서 위상·속도를 연속으로 유지한 가상 응답이다.
        for mode in ('table', 'table-1500'):
            totals = []
            for delta in (1, 2, 3, 4):
                first = both = 0
                for case in itertools.product(OBSERVED_RAW, (25, 45, 60), (20, 40, 80, 150), (0, 10)):
                    table = table_targets(case[0])[1]
                    args = [mode, *case, table + delta, table]
                    out = subprocess.run([str(self.v2), 'round-trip', *map(str, args)],
                                         capture_output=True, text=True, timeout=10)
                    self.assertEqual(out.returncode, 0, (args, out.stderr))
                    rows = [line.split() for line in out.stdout.splitlines()]
                    self.assertEqual(len(rows), 2 if rows[0][-1] == '1' else 1, args)
                    first += len(rows) == 2
                    both += len(rows) == 2 and rows[1][-1] == '1'
                totals.append((first, both))
            self.assertEqual(totals, [(24, 10), (20, 0), (16, 4),
                                      (10, 0) if mode == 'table' else (14, 1)])

    def test_speed_binding_at_admission_without_replaying_existing_ids(self):
        for binary in (self.binary, self.sequence, self.trace):
            subprocess.run([str(binary), 'speed-binding'], check=True, timeout=10)

    def test_quantized_round_trips_keep_angle_velocity_and_deadlines(self):
        from learning.m4_round_trip import EMPTY_TARGETS, OBSERVED_RAW, sensor_degrees, table_targets

        for mode, goals in (('empty', EMPTY_TARGETS), ('empty', (218.5, 219.25)),
                            ('empty', (218.75, 219.5)), ('table', None)):
            first_ok = both_ok = 0
            for raw, friction, tau_ms, phase in itertools.product(
                    OBSERVED_RAW, (25, 45, 60), (20, 40, 80, 150), (0, 10)):
                targets = goals or table_targets(raw)
                case = [mode, raw, friction, tau_ms, phase, *targets]
                out = subprocess.run([str(self.sequence), 'round-trip', *map(str, case)],
                                     capture_output=True, text=True, timeout=10)
                self.assertEqual(out.returncode, 0, (case, out.stderr))
                rows = [line.split() for line in out.stdout.splitlines()]
                self.assertTrue(rows, case)
                self.assertEqual(len(rows), 2 if rows[0][-1] == '1' else 1, case)
                for i, row in enumerate(rows):
                    if row == ['hold']:
                        continue
                    state, elapsed, first, last, driven, reversed_output, verified = row
                    if verified == '1':
                        self.assertEqual((state, driven, reversed_output), ('completed', '1', '0'))
                        self.assertLess(int(elapsed), 1850 if mode == 'empty' else (1150, 650)[i])
                        for angle in (float(first), float(last)):
                            self.assertLessEqual(abs(angle-targets[i]), .4)
                            if i:
                                self.assertLessEqual(abs(angle-sensor_degrees(raw)), .5)
                first_ok += len(rows) == 2
                both_ok += len(rows) == 2 and rows[-1][-1] == '1'
            self.assertTrue(0 < first_ok < 48, (mode, goals))
            if mode == 'table':
                self.assertEqual((first_ok, both_ok), (10, 0))
            elif goals == EMPTY_TARGETS:
                self.assertEqual((first_ok, both_ok), (18, 10))
            else:
                self.assertTrue(0 < both_ok < first_ok, goals)

    def test_optional_trace_matches_uninstrumented_sequence_and_ledc_writes(self):
        cases = ("up-short", "up-complete", "up-initial-drive", "down-complete", "near-window",
                 "near-overshoot", "near-plant", "near-sensor-fault", "near-cancel", "near-deadline",
                 "late-deadline", "exact-deadline", "lease-stall", "stale-sensor", "safety", "cancel",
                 "operator-stop", "duplicate", "wrap", "no-response-short", "no-response-long", "calibration")
        for case in cases:
            with self.subTest(case=case):
                self.compare_trace(case)

    def test_trace_requires_complete_uninterrupted_observation(self):
        result = subprocess.run([str(self.trace), "boundaries"], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        cases = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertEqual([c["complete"] for c in cases], [False]*5 + [True, True])
        self.assertEqual(cases[0]["pulses"], [])
        self.assertTrue(cases[1]["overflow"])
        self.assertTrue(cases[2]["interrupted"])
        self.assertTrue(cases[3]["badSensor"] and cases[3]["gap"])
        self.assertTrue(cases[4]["badTime"])
        self.assertEqual(cases[5]["points"][-1][0], 640)
        self.assertEqual(cases[6]["points"], cases[5]["points"])

    def compare_trace(self, case):
        def run(binary):
            result = subprocess.run([str(binary), case], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return [json.loads(line) for line in result.stdout.splitlines()]

        original, traced = run(self.sequence), run(self.trace)
        self.assertEqual(original, traced[:6])
        _, status, record, _, _, writes = original
        self.assertEqual(status["profile"], "dual_view_sequence_v1")
        pages = traced[6:]
        first = pages[0]
        points = []
        for page in pages:
            self.assertEqual(page["offset"], len(points))
            self.assertEqual({k: v for k, v in page.items() if k not in ("points", "offset")},
                             {k: v for k, v in first.items() if k not in ("points", "offset")})
            points.extend(page["points"])
        self.assertEqual(len(points), first["count"])
        for key in ("bootId", "commandId", "ordinal", "startedAtMs", "elapsedMs"):
            self.assertEqual(first[key], record[key])
        pulses = []
        for t, motor, pwm in writes:
            if motor != 4:
                continue
            if pwm and (not pulses or pulses[-1][1] is not None):
                pulses.append([t, None])
            if not pwm and pulses and pulses[-1][1] is None:
                pulses[-1][1] = t
        self.assertEqual([p[:2] for p in first["pulses"]], pulses)
        if case in ("near-deadline", "late-deadline", "exact-deadline", "lease-stall"):
            self.assertTrue(first["pulses"][-1][2])
        if case == "late-deadline":
            self.assertEqual((pulses[-1][1], record["elapsedMs"]), (800, 840))
        self.assertEqual(first["complete"], case not in
                         ("late-deadline", "lease-stall", "near-sensor-fault", "stale-sensor"))
        if first["complete"]:
            self.assertGreaterEqual(points[-1][0], pulses[-1][1]+600)
        for i, (poll, seen, angle, short, long) in enumerate(points):
            self.assertLessEqual(poll, seen)
            if i:
                self.assertGreater(poll, points[i-1][0])
            for steps, velocity in ((1, short), (4, long)):
                if i < steps or any(points[k][0]-points[k-1][0] > 30 for k in range(i-steps+1, i+1)):
                    self.assertIsNone(velocity)
                else:
                    before = points[i-steps]
                    self.assertAlmostEqual(velocity, (angle-before[2])*1000/(poll-before[0]), delta=.0001)

    def run_case(self, case):
        result = subprocess.run([str(self.binary), case], capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        baseline, status, raw, output, meta = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertEqual(status["profile"], "dual_view_timer_v1")
        # Expectations come from the fixture's input, never the returned record.
        duration = 1150 if case in ("up-short", "no-response-short") else 2000
        if case in ("exact-deadline", "late-deadline"):
            duration = 800
        if case == "up-initial-drive":
            duration = 2500
        if case == "near-deadline":
            duration = 150
        request = canonical_request(dict(bootId=status["bootId"], commandId="synthetic-shoulder",
            kind="shoulder", motor=4, pwm=0, durationMs=duration,
            targetDegrees=227. if case == "down-complete" else 230., percent=100))
        record = checked_record(raw, request)
        selected = selected_outputs(output, record, baseline)
        self.assertFalse(status["active"])
        self.assertTrue(record["outputOff"])
        self.assertEqual(meta["scriptedSensorOnly"], case != "near-plant")
        self.assertEqual(meta["syntheticPlant"], case == "near-plant")
        driven = [e for e in selected["entries"] if e["pwm"]]
        self.assertTrue(driven)
        self.assertTrue(all(e["motor"] == 4 and abs(e["pwm"]) <= 100 for e in driven))
        self.assertEqual({e["motor"] for e in selected["entries"][-5:]}, set(range(1, 6)))
        self.assertTrue(all(e["pwm"] == 0 for e in selected["entries"][-5:]))
        return record, selected["entries"], meta

    def test_near_up_waits_for_stop_window_then_full_settling(self):
        record, entries, meta = self.run_case("near-window")
        self.assertEqual(meta["firstOffMs"], 220)
        self.assertGreaterEqual(record["elapsedMs"], 820)
        self.assertTrue(all(e["pwm"] == 0 for e in entries
                            if e["atMs"] - record["startedAtMs"] >= 220))

    def test_near_up_one_encoder_count_then_stall_is_not_success(self):
        record, _, meta = self.run_case("near-one-count")
        self.assertEqual((record["state"], record["reason"], meta["stopReason"]),
                         ("failed", "controller_failed", "NO_PROGRESS"))

    def test_applied_pwm_plant_reaches_and_settles_within_same_two_seconds(self):
        record, _, meta = self.run_case("near-plant")
        self.assertTrue(record["targetReached"])
        self.assertLess(record["elapsedMs"], 2000)
        self.assertGreaterEqual(record["elapsedMs"] - meta["firstOffMs"], 600)
        self.assertEqual(meta["corrections"], 0)

    def test_near_up_overshoot_requires_settle_and_reverse_correction(self):
        record, entries, meta = self.run_case("near-overshoot")
        self.assertGreaterEqual(record["elapsedMs"], 1600)
        self.assertEqual(meta["corrections"], 1)
        self.assertTrue(any(e["pwm"] < 0 for e in entries))
        self.assertTrue(all(e["pwm"] >= -35 for e in entries))

    def test_near_up_sensor_cancel_and_deadline_keep_output_off(self):
        for case, state in (("near-sensor-fault", "failed"),
                            ("near-cancel", "cancelled"), ("near-deadline", "timed_out")):
            with self.subTest(case=case):
                record, _, _ = self.run_case(case)
                self.assertEqual(record["state"], state)
                self.assertFalse(record["targetReached"])

    def test_up_lead_boundaries_preserve_continuous_stop_position(self):
        for index in range(6):
            with self.subTest(error=(1.49, 1.5, 1.51, 2.39, 2.4, 2.41)[index]):
                _, _, meta = self.run_case(f"near-edge-{index}")
                self.assertEqual(meta["firstOffMs"], 40)

    def test_whole_deadline_includes_initial_settle_correction_and_final_settle(self):
        short, _, short_meta = self.run_case("up-short")
        longer, _, long_meta = self.run_case("up-complete")
        self.assertEqual((short["state"], short["elapsedMs"], short["targetReached"]),
                         ("timed_out", 1150, False))
        self.assertEqual((longer["state"], longer["reason"], longer["targetReached"]),
                         ("completed", "target_reached", True))
        self.assertGreaterEqual(longer["elapsedMs"], 1500)
        self.assertLess(longer["elapsedMs"], longer["durationMs"])
        self.assertEqual(short_meta["corrections"], long_meta["corrections"])

    def test_longer_whole_deadline_can_allow_more_output_and_does_not_ensure_success(self):
        short, _, short_meta = self.run_case("no-response-short")
        longer, entries, long_meta = self.run_case("no-response-long")
        self.assertEqual(short["state"], "timed_out")
        self.assertEqual(longer["state"], "timed_out")
        self.assertFalse(longer["targetReached"])
        self.assertGreater(long_meta["corrections"], short_meta["corrections"])
        self.assertTrue(any(e["pwm"] and (e["atMs"] - longer["startedAtMs"]) % 2**32 > 1150
                            for e in entries))

    def test_downward_native_correction_remains_default_35_percent(self):
        record, entries, _ = self.run_case("down-complete")
        self.assertEqual(record["state"], "completed")
        driven = [e["pwm"] for e in entries if e["pwm"]]
        self.assertTrue(all(-35 <= pwm < 0 for pwm in driven))

    def test_initial_100_percent_ramp_then_75_percent_correction_and_settle(self):
        record, entries, _ = self.run_case("up-initial-drive")
        first_off = next(i for i, e in enumerate(entries) if e["motor"] == 4 and e["pwm"] == 0)
        self.assertEqual(max(e["pwm"] for e in entries[:first_off]), 100)
        correction = [e["pwm"] for e in entries[first_off+1:] if e["pwm"]]
        self.assertTrue(correction)
        self.assertEqual(max(correction), 75)
        self.assertGreaterEqual(record["elapsedMs"], 2200)

    def test_mcu_reply_cannot_change_the_independently_fixed_request(self):
        reply = subprocess.run([str(self.binary), "up-complete"],
                               capture_output=True, text=True, check=True, timeout=10)
        for field, value in (("commandId", "different-valid-id"), ("targetDegrees", 231.),
                             ("percent", 99), ("durationMs", 2500), ("bootId", "f"*32)):
            with self.subTest(field=field):
                lines = [json.loads(line) for line in reply.stdout.splitlines()]
                lines[2][field] = value
                changed = subprocess.CompletedProcess(reply.args, 0,
                    stdout="\n".join(json.dumps(line) for line in lines), stderr="")
                with patch("subprocess.run", return_value=changed), self.assertRaisesRegex(ValueError, "action_record_mismatch"):
                    self.run_case("up-complete")

    def test_exact_deadline_and_late_main_loop_keep_timer_off_and_record_overrun(self):
        for case, overrun in (("exact-deadline", 0), ("late-deadline", 40)):
            with self.subTest(case=case):
                record, entries, _ = self.run_case(case)
                self.assertEqual((record["state"], record["overrunMs"]), ("timed_out", overrun))
                after_deadline = [e for e in entries if
                                  (e["atMs"] - record["startedAtMs"]) % 2**32 >= 800]
                self.assertTrue(after_deadline)
                self.assertEqual(after_deadline[0]["atMs"] - record["startedAtMs"], 800)
                self.assertTrue(all(e["pwm"] == 0 for e in after_deadline))

    def test_control_lease_cuts_before_whole_deadline(self):
        record, entries, _ = self.run_case("lease-stall")
        self.assertEqual((record["state"], record["reason"]), ("cancelled", "state_changed"))
        self.assertTrue(any(e["pwm"] == 0 and e["atMs"] - record["startedAtMs"] == 850 for e in entries))

    def test_cancel_operator_sensor_and_safety_failures_stay_non_success(self):
        for case, expected in (("cancel", ("cancelled", "cancelled")),
                               ("operator-stop", ("cancelled", "operator_override")),
                               ("stale-sensor", ("failed", "controller_failed")),
                               ("safety", ("failed", "safety_blocked"))):
            with self.subTest(case=case):
                record, _, _ = self.run_case(case)
                self.assertEqual((record["state"], record["reason"]), expected)
                self.assertFalse(record["targetReached"])

    def test_duplicate_conflict_and_post_terminal_updates_do_not_restart(self):
        record, _, meta = self.run_case("duplicate")
        self.assertEqual(record["state"], "completed")
        self.assertEqual(meta["corrections"], 1)

    def test_clock_wrap_preserves_complete_record_and_output_sequence(self):
        record, _, _ = self.run_case("wrap")
        self.assertEqual(record["state"], "completed")
        self.assertLess(record["endedAtMs"], record["startedAtMs"])


if __name__ == "__main__":
    unittest.main()

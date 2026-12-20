"""실제 펌웨어 코어와 가상 시계로 연속 동작 및 호스트의 영수증 검사를 검증한다."""
from copy import deepcopy
from pathlib import Path
from unittest.mock import Mock
import unittest

from learning.action_execution import SEQUENCE_PROFILE, checked_record, selected_output_window
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from learning.dual_view_policy import Catalog, PoseRejected, run_actions, VisualControl
from tests.test_action_port import status
from tests.test_bounded_service_native import NativeServiceFixture
from tests.test_dual_view_policy import pair
from tools.run_dual_view_policy import live_catalog


def request(rec):
    return {k:rec[k] for k in ('bootId','commandId','kind','motor','durationMs','targetDegrees','percent')} | {
        'pwm':rec['requestedPwm']}


class SequenceTest(NativeServiceFixture, unittest.TestCase):
    variants = ('sequence',)

    def test_wrist_setup_bound_to_boot_and_full_ramp(self):
        _, wrapped, *_ = self.sample('wrist-before-io-wrap')
        self.assertLess(wrapped['endedAtMs'], wrapped['startedAtMs'])
        self.assertEqual(wrapped['elapsedMs'], 790)
        cap, rec, log, _, other, _ = self.sample('wrist-before-io')
        self.assertIs(cap['wristSetupWindow'], True)
        self.assertEqual((rec['elapsedMs'], rec['reason']), (790, 'wrist_setup_window'))
        self.assertEqual(other['elapsedMs'], 100)
        self.assertEqual([e['pwm'] for e in log['entries'][-18:-6]], list(range(10, 121, 10)))
        for i in (-18, -7, -6):
            broken = deepcopy(log)
            broken['entries'][i]['pwm'] += 1
            with self.assertRaises(ValueError):
                selected_output_window(broken, rec, 5, 0)
        req = request(rec)
        port = BoundedActionHTTP('http://unused.invalid', writes_enabled=True,
                                 token_provider=lambda:'fixture', allow_rolled_history=True,
                                 required_profile=SEQUENCE_PROFILE)
        port.reader = Mock()
        del cap['wristSetupWindow']
        port.reader.capability.return_value = cap
        with self.assertRaisesRegex(DeviceReadError, 'wrist_setup_unavailable'):
            port.preflight(req)

    def test_wrist_setup_faults(self):
        for case, expected in (('cancel','cancelled'), ('late','timed_out'), ('stall','outcome_unknown'),
                               ('unsafe','cancelled'), ('pending','cancelled')):
            with self.subTest(case=case):
                cap, rec, *_ = self.sample('wrist-'+case)
                self.assertEqual(rec['state'], expected)
                self.assertIs(cap['stopOverrun'], case == 'late')

    def test_due_before_io_finishes_before_a_15ms_loop_delay(self):
        cap, late, log = self.sample('after-io')
        self.assertTrue(cap['stopOverrun'])
        self.assertEqual((late['state'], late['elapsedMs']), ('timed_out', 555))
        self.assertEqual(log['entries'][-6]['atMs'] - late['startedAtMs'], 540)
        for case in ('before-io', 'before-io-wrap'):
            cap, first, log, _, second, _ = self.sample(case)
            self.assertFalse(cap['stopOverrun'])
            self.assertEqual((first['state'], first['elapsedMs']), ('completed', 540))
            self.assertEqual((second['motor'], second['elapsedMs']), (2, 100))
            for entry in log['entries'][-6:]:
                self.assertEqual((entry['atMs'] - first['startedAtMs']) % 2**32, 540)

    def test_main_checks_after_dispatch_before_each_io_stage(self):
        loop = (Path(__file__).parents[1]/'src/main.cpp').read_text().split('void loop() {', 1)[1]
        slots = loop.split('BoundedActions::finishApproachIfDue();')
        self.assertEqual(len(slots), 4)
        self.assertIn('motorControl.update()', slots[0])
        for section, call in zip(slots[1:], ('serialCommand', 'wifiAP', 'webServer')):
            self.assertIn(call + '.update()', section)

    def sample(self, case):
        rows = self.run_case('sequence-'+case, 'sequence')
        for cap, raw, log in zip(rows[::3], rows[1::3], rows[2::3]):
            self.assertEqual(cap['profile'], SEQUENCE_PROFILE)
            self.assertEqual(cap['recordCapacity'], 32)
            rec = checked_record(raw, request(raw))
            if rec['state'] == 'outcome_unknown':
                self.assertTrue(cap['active'])
                continue
            first = next(e['sequence'] for e in log['entries'] if e['actionOrdinal'] == rec['ordinal'])
            writes = selected_output_window(log, rec, first-1, log['dropped'])['entries']
            self.assertEqual([(e['motor'], e['pwm']) for e in writes[-5:]], [(i,0) for i in range(1,6)])
        return rows

    def test_calibration_margin_never_reports_unreached_target_as_success(self):
        for case in ('cal-normal', 'cal-wrap', 'cal-late', 'cal-reached', 'cal-ordinary'):
            with self.subTest(case=case):
                cap, rec, log = self.sample(case)
                self.assertIs(cap['stopOverrun'], case == 'cal-late')
                self.assertIs(rec['targetReached'], case == 'cal-reached')
                self.assertEqual(rec['elapsedMs'], 2015 if case == 'cal-late' else 1850)
                if case == 'cal-late':
                    self.assertEqual(rec['overrunMs'], 15)
                elif case == 'cal-reached':
                    self.assertEqual(rec['state'], 'completed')
                else:
                    self.assertEqual(rec['state'], 'cancelled')

    def test_cancel_one_ms_before_cutoff_preserves_five_axis_stop(self):
        cap, rec, _ = self.sample('cal-boundary')
        self.assertEqual(rec['state'], 'cancelled')
        self.assertFalse(cap['stopOverrun'])
        self.assertGreater(rec['elapsedMs'], 1850)

    def test_calibration_requires_firmware_support(self):
        cap, rec, _ = self.sample('cal-normal')
        self.assertEqual(cap['shoulderCalibrationCutoffMs'], 1850)
        port = BoundedActionHTTP('http://unused.invalid', writes_enabled=True,
                                 token_provider=lambda: 'fixture', allow_rolled_history=True,
                                 required_profile=SEQUENCE_PROFILE)
        port.reader = Mock()
        for old in (dict(cap, shoulderCalibrationCutoffMs=2000),
                    {k:v for k,v in cap.items() if k != 'shoulderCalibrationCutoffMs'}):
            port.reader.capability.return_value = old
            with self.assertRaisesRegex(DeviceReadError, 'shoulder_calibration_unavailable'):
                port.preflight(request(rec))
        port.reader.outputs.assert_not_called()

    def test_new_command_only_after_stop_even_across_timer_wrap(self):
        for case in ('normal', 'wrap', 'service', 'cancel'):
            with self.subTest(case=case):
                cap, first, _, last, second, _ = self.sample(case)
                self.assertEqual(cap['bootId'], last['bootId'])
                self.assertEqual((cap['recordCount'], last['recordCount']), (1,2))
                self.assertEqual(first['state'], 'cancelled' if case == 'cancel' else 'completed')
                self.assertEqual(first['elapsedMs'], 320 if case == 'cancel' else 540)
                self.assertEqual((second['motor'],second['state'],second['elapsedMs']), (2,'completed',100))

    def test_repeated_m3_after_log_rollover_and_no_eviction_of_ids(self):
        _, _, _, cap, last, ring = self.sample('capacity')
        self.assertEqual((cap['recordCount'], last['ordinal'], last['state']), (32,32,'completed'))
        self.assertGreater(ring['dropped'], 0)

    def test_no_next_write_after_missed_deadline_incomplete_ramp_or_pending_stop(self):
        for case, expected in (('late','timed_out'), ('stall','outcome_unknown'),
                               ('unsafe','cancelled'), ('pending','cancelled')):
            with self.subTest(case=case):
                cap, rec, _ = self.sample(case)
                self.assertIs(cap['stopOverrun'], case == 'late')
                self.assertEqual(rec['state'], expected)

    def test_record_and_drive_bound_to_the_profile(self):
        _, rec, ring, *_ = self.sample('normal')
        wrong = dict(rec, commandId='plain')
        with self.assertRaises(ValueError):
            checked_record(wrong, request(wrong))
        short = deepcopy(ring)
        del short['entries'][14]
        for i, e in enumerate(short['entries'], 1):
            e['sequence'] = i
        with self.assertRaisesRegex(ValueError, 'incomplete_sequence_approach'):
            selected_output_window(short,rec,5,0)

    def test_second_preflight_requires_matching_profile_and_cursor(self):
        cap, _, ring, _, second, _ = self.sample('normal')
        req = request(second)
        p = BoundedActionHTTP('http://unused.invalid', writes_enabled=True,
                              token_provider=lambda:'fixture', allow_rolled_history=True)
        p.reader = Mock()
        p.reader.capability.return_value = cap
        p.reader.outputs.return_value = ring
        p.reader.status.return_value = status()
        proof = dict(schemaVersion='driver_cursor.v1',bootId=req['bootId'],stable=True,
                     sequenceBefore=21,sequenceAfter=21)
        st = dict(schemaVersion='collection.v1', state='ARMED', motorEnabled=False,
                  motors=status()['motors'], outputProof=proof)
        p.transport.get = Mock(return_value=({'status':200,'json':st},None))
        with self.assertRaises(DeviceReadError):
            p.preflight(req)
        p.required_profile = SEQUENCE_PROFILE
        self.assertEqual(p.preflight(req)['verifiedOffSequence'], 21)
        p.reader.capability.return_value = dict(cap, stopOverrun=True)
        with self.assertRaisesRegex(DeviceReadError, 'sequence_stop_unverified'):
            p.preflight(req)
        p.reader.capability.return_value = cap
        proof['sequenceAfter'] = 22
        with self.assertRaises(DeviceReadError):
            p.preflight(req)

    def test_model_dispatch_gets_unique_bound_id_and_preserves_close_guard(self):
        plan = dict(controllerProfile=SEQUENCE_PROFILE, poseAwareCandidates=True,
                    asyncActionLookup=True, responsePolicy={})
        cmd = dict(kind='pulse', motor=3, pwm=95, durationMs=550, percent=0, targetDegrees=0)
        profiles = {'elbow/down':dict(command=cmd),
                    'gripper/close':dict(command=dict(cmd, motor=1, pwm=-80))}
        catalog = live_catalog(plan, profiles)
        with self.assertRaises(PoseRejected):
            catalog.request('gripper/close',200,'a'*32,'blocked')
        with self.assertRaises(ValueError):
            live_catalog(dict(plan, m3ApproachMeasurement=True), profiles)
        executor = Mock()
        executor.confirm.return_value = dict(executionState='outcome_unknown')
        def latest():
            return dict(pair('elbow/down', 1., 2), previousPair=pair('elbow/down', .9, 1))
        control = VisualControl(latest,.69,.69,clock=lambda:1.)
        events = []
        self.assertEqual(run_actions(control,catalog,executor,'a'*32,lambda:(200,.8),2,
                                    events.append), 'autonomous_pwm_out_of_range')
        self.assertFalse(events[0]['dispatchAttempted'])
        self.assertFalse(executor.mock_calls)
        # Historical sequence replay still generates the exact ID and command.
        catalog = Catalog(profiles)
        catalog.sequence_mode = True
        self.assertEqual(run_actions(control,catalog,executor,'a'*32,lambda:(200,.8),2,
                                    lambda _:None), 'outcome_unknown')
        executor.propose.assert_called_once()
        self.assertRegex(executor.propose.call_args.args[0]['commandId'], r'^seq-m3-[0-9a-f]{32}$')

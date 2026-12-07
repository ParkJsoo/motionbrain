"""가상 시계에서 두 빌드에 같은 안전 검사·일반 갱신 시각을 공급한다."""
import unittest

from learning.action_execution import selected_output_window
from learning.wrist_timer_collection import timing, wrist_request
from tests.test_bounded_service_native import NativeServiceFixture, ROOT


class WristProbeFixture(NativeServiceFixture):
    def measure(self, case, variant):
        cap, rec, ring = self.run_case(case, variant)
        profile = {'dual': 'dual_view_timer_v1', 'wrist_probe': 'wrist_ramp_probe_v1',
                   'wrist_finish': 'wrist_finish_probe_v1'}[variant]
        self.assertEqual(cap['profile'], profile)
        self.assertFalse(cap['active'])
        self.assertTrue(rec['outputOff'])
        req = wrist_request(rec['bootId'], rec['commandId'], rec['durationMs'])
        log = selected_output_window(ring, rec, 5, 0)
        action = dict(request=req, record=rec, outputLog=log, outputSequenceBounds=dict(
            first=6, last=log['entries'][-1]['sequence']))
        baseline = dict(verifiedOffSequence=5, dropped=0)
        metrics = timing(req, action, baseline, ring)
        times = [(e['atMs'] - rec['startedAtMs']) % 2**32 for e in log['entries'] if e['pwm']]
        self.assertTrue(all(b - a >= 50 for a, b in zip(times, times[1:])))
        self.assertTrue(all(t < rec['durationMs'] for t in times))
        return metrics, times


class WristRampProbeTest(WristProbeFixture, unittest.TestCase):
    variants = ('dual', 'wrist_probe')

    def test_bench_schedule_and_unobserved_lead_time(self):
        # 기록에는 안전 검사 시각이 없다. 앞당길 여지가 없는 경우부터 비교한다.
        slots = [23, 77, 127, 179, 230, 292, 343, 395, 460, 512]
        for lead in range(23):
            for variant in self.variants:
                with self.subTest(lead=lead, variant=variant):
                    m, times = self.measure(f'ramp-slots-{lead}', variant)
                    advance = lead if variant == 'wrist_probe' else 0
                    self.assertEqual(times, [t - advance for t in slots])
                    self.assertEqual((m['peakPwm'], m['absPwmMs']), (100, 28620 + 100 * advance))
                    self.assertEqual((m['cutoffMs'], m['terminalMs'], m['terminal']), (550, 554, 'timed_out'))
                    self.assertFalse(m['validPulse'])

    def test_periodic_loop_and_millis_wrap(self):
        for variant, first, step, area in [('dual', 8, 56, 29000), ('wrist_probe', 4, 52, 31460)]:
            for schedule in ('periodic', 'wrap'):
                with self.subTest(variant=variant, schedule=schedule):
                    m, times = self.measure('ramp-' + schedule, variant)
                    self.assertEqual(times, list(range(first, 550, step)))
                    self.assertEqual((m['absPwmMs'], m['cutoffMs'], m['terminalMs']), (area, 550, 552))
                    self.assertFalse(m['validPulse'])

    def test_dense_loop_and_late_terminal(self):
        for case in ('550', '600', 'late', 'stalled'):
            with self.subTest(case=case):
                baseline, candidate = [self.measure('wrist-' + case, v) for v in self.variants]
                self.assertEqual(baseline, candidate)
                self.assertEqual(candidate[0]['validPulse'], case in ('550', '600'))

    def test_stop_precedes_due_step_and_no_restart(self):
        for case, reason in [('pending-stop', 'operator_override'), ('cancel', 'cancelled'),
                             ('fault', 'safety_blocked'), ('deadman', 'operator_override'),
                             ('stall', 'state_changed')]:
            with self.subTest(case=case):
                baseline, candidate = [self.measure('ramp-' + case, v) for v in self.variants]
                self.assertEqual(baseline, candidate)
                m, times = candidate
                self.assertEqual(times, [5])
                self.assertEqual(m['reason'], reason)
                self.assertEqual(m['firstZeroMs'], 155 if case == 'stall' else 55)
                self.assertFalse(m['validPulse'])

    def test_interval_starts_after_delayed_write(self):
        _, times = self.measure('ramp-write-delay', 'wrist_probe')
        self.assertEqual(times, [17, 67])
        _, times = self.measure('ramp-post-delay', 'wrist_probe')
        self.assertEqual(times, [10, 60])

    def test_extra_slot_only_after_safety_and_before_sensor_io(self):
        loop = (ROOT / 'src/main.cpp').read_text().split('void loop() {', 1)[1]
        check = 'BoundedActions::tickAfterSafety(commandBus.hasPendingControlCommand())'
        self.assertEqual(loop.count(check), 1)
        self.assertLess(loop.index('safetyMonitor.update('), loop.index(check))
        self.assertLess(loop.index(check), loop.index('shoulderAngleSensor.update('))
        self.assertLess(loop.index('dispatcher.dispatchPending('), loop.index('motorControl.update()'))

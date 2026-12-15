"""주 루프의 종료 확인 기회와 실제 5축 정지 완료 시각을 독립적으로 비교한다."""
import unittest

from tests.test_bounded_service_native import ROOT
from tests.test_wrist_ramp_probe import WristProbeFixture


class WristFinishProbeTest(WristProbeFixture, unittest.TestCase):
    variants = ('dual', 'wrist_finish')

    def pair(self, case):
        old, new = [self.measure('finish-' + case, v) for v in self.variants]
        self.assertEqual(old[1], new[1])
        for metrics, _ in (old, new):
            if case not in ('cancel', 'stall', 'late-cut'):
                self.assertEqual((metrics['firstPwmMs'], metrics['absPwmMs'], metrics['peakPwm'],
                                  metrics['cutoffMs']), (23, 28620, 100, 550))
        return old[0], new[0]

    def test_bench_replay_and_possible_checkpoints(self):
        old, new = self.pair('blocked')
        self.assertEqual(old, new)
        self.assertEqual((old['terminalMs'], old['terminal']), (554, 'timed_out'))
        for delta in range(5):
            with self.subTest(delta=delta):
                a, b = self.pair('slot-' + str(delta))
                self.assertEqual(a, old)
                self.assertEqual(b['terminalMs'], 550 + delta)
                self.assertEqual(b['validPulse'], delta == 0)
                self.assertEqual(b['terminal'], 'timed_out' if delta else 'completed')

    def test_three_checkpoints_over_eight_possible_phases(self):
        for offset in range(8):
            with self.subTest(offset=offset):
                old, new = self.pair('phase-' + str(offset))
                self.assertEqual(old['terminalMs'], 550 + offset)
                self.assertEqual(new['terminalMs'], 550 if offset >= 5 else 550 + offset)
                self.assertEqual(old['validPulse'], offset == 0)
                self.assertEqual(new['validPulse'], offset in (0, 5, 6, 7))

    def test_stop_latency_late_cutoff_and_rollover(self):
        old, new = self.pair('slow-stop')
        self.assertEqual((old['terminalMs'], new['terminalMs']), (559, 555))
        self.assertEqual([m['terminal'] for m in (old, new)], ['timed_out'] * 2)
        old, new = self.pair('late-cut')
        self.assertEqual(old, new)
        self.assertEqual((new['cutoffMs'], new['terminalMs'], new['validPulse']), (552, 554, False))
        old, new = self.pair('wrap')
        self.assertEqual((old['terminalMs'], new['terminalMs'], new['validPulse']), (554, 550, True))

    def test_interruption_at_deadline_and_lease_not_renewed(self):
        for case, reason in [('pending', 'operator_override'), ('deadman', 'operator_override'),
                             ('manual', 'operator_override'), ('fault', 'state_changed'),
                             ('regular-fault', 'state_changed'), ('stall', 'state_changed'),
                             ('cancel', 'cancelled')]:
            with self.subTest(case=case):
                old, new = self.pair(case)
                self.assertEqual((new['terminal'], new['reason'], new['validPulse']),
                                 ('cancelled', reason, False))
                if case == 'stall':
                    self.assertEqual((old['cutoffMs'], new['cutoffMs']), (545, 545))
                if case == 'cancel':
                    self.assertEqual(old, new)
                    self.assertEqual(new['terminalMs'], 549)
                if case == 'regular-fault':
                    self.assertEqual((old['terminal'], old['reason'], old['validPulse']),
                                     ('cancelled', 'state_changed', False))

    def test_stop_first_recognized_after_checkpoint_is_still_honored(self):
        for v, state in zip(self.variants, ('cancelled', 'completed')):
            cap, rec, ring = self.run_case('finish-stop-after-check', v)
            self.assertFalse(cap['active'])
            self.assertEqual((rec['state'], rec['elapsedMs'], rec['outputOff']), (state, 550, True))
            entries = ring['entries']
            self.assertEqual([e['motor'] for e in entries[-11:]], [2, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5])
            self.assertEqual([e['actionOrdinal'] for e in entries[-11:]], [1] * 6 + [0] * 5)
            self.assertTrue(all(e['pwm'] == 0 for e in entries[-11:]))

    def test_unconfirmed_stop_remains_unknown(self):
        for v in self.variants:
            cap, rec, _ = self.run_case('finish-unknown', v)
            self.assertTrue(cap['active'])
            self.assertTrue(rec['outputOff'])
            self.assertEqual(rec['state'], 'outcome_unknown')

    def test_normal_pulse_stall_and_early_faults(self):
        for case in ('wrist-550', 'wrist-600', 'wrist-late', 'wrist-stalled',
                     'ramp-cancel', 'ramp-fault', 'ramp-deadman', 'ramp-pending-stop'):
            with self.subTest(case=case):
                old, new = [self.measure(case, v) for v in self.variants]
                self.assertEqual(old, new)
                self.assertEqual(new[0]['validPulse'], case in ('wrist-550', 'wrist-600'))

    def test_loop_interleaves_checks_with_io_only_after_dispatch(self):
        loop = (ROOT / 'src/main.cpp').read_text().split('void loop() {', 1)[1]
        slots = loop.split('BoundedActions::finishWristIfDue();')
        self.assertEqual(len(slots), 4)
        self.assertIn('dispatcher.dispatchPending(commandBus)', slots[0])
        self.assertIn('motorControl.update()', slots[0])
        for section, call in zip(slots[1:], ('serialCommand', 'wifiAP', 'webServer')):
            self.assertIn(call + '.update()', section)
        self.assertIn('BoundedActions::tick();', slots[-1])

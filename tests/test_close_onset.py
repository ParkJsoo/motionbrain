"""실물 출력 없이 초기 가림·불일치·정지·시간 경계 재생."""
from dataclasses import replace
from unittest import TestCase
from unittest.mock import patch

from PIL import Image

from learning.close_onset import CloseOnset, JawSample

START = JawSample((949, 712), 733, (89, 117), (223, 115), (28, 41),
                  (869, 654, 59, 186), (124, 99, 51, 80))


def moving(d):
    return replace(START, front=(949-d, 712+d), bottom=733+d,
                   left=(89+d, 117+d), right=(223-d, 115+d),
                   contours=(28-d, 41-d))


class OnsetTest(TestCase):
    def setUp(self):
        self.trace = CloseOnset(START.side_box, command=('close', 1.3))
        self.previous = None
        self.index = 0
        self.image = Image.new('RGB', (1, 1))
        extraction = patch('learning.close_onset._sample')
        self.addCleanup(extraction.stop)
        self.extract = extraction.start()

    def pair(self, sample, **updates):
        i = self.index
        self.index += 1
        t = 1+i*.16
        clock = dict(sourceEarliest=t, sourceLatest=t+.03, availableAt=t+.05)
        row = dict(decidedAt=t+.07, frameId=f'camera:{i}', nearFrameId=f'near:{i}',
                   extClock=clock, nearClock=clock, activeCommandId='close' if i >= 2 else None,
                   activeAcknowledgedAt=1.3 if i >= 2 else None, closeCommandId=None,
                   previousPair=self.previous)
        row.update(updates)
        self.previous = row
        self.extract.return_value = sample
        result = self.trace.observe(row, self.image, self.image)
        self.assertFalse(result['controlEligible'] or result['trainingEligible'])
        return result

    def start(self):
        for _ in range(2):
            self.assertEqual(self.pair(START)['reason'], 'reference')

    def test_stationary_first_and_after_progress(self):
        self.start()
        self.assertEqual(self.pair(START)['reason'], 'stationary')
        self.assertEqual(self.pair(moving(4))['reason'], 'bilateral_closing')
        self.assertEqual(self.pair(moving(4))['reason'], 'stationary')

    def test_slow_contraction_and_later_pause(self):
        self.start()
        reasons = [self.pair(moving(i))['reason'] for i in range(1, 9)]
        self.assertEqual(reasons, ['stationary', 'incomplete_onset']*4)
        self.assertEqual(self.pair(moving(8))['reason'], 'stationary')

    def test_slow_drift_after_clear_progress(self):
        self.start()
        self.pair(moving(4))
        for shift in (1, 2, 3):
            v = self.pair(replace(moving(4), front=(945-shift, 716)))
        self.assertEqual(v['reason'], 'incomplete_onset')

    def test_direct_overlap_independent_of_motion(self):
        self.start()
        first = self.pair(moving(4))
        self.assertFalse(first['directOverlap'])
        self.assertEqual(first['reason'], 'bilateral_closing')
        second = self.pair(replace(moving(8), edge=(72, 73, 72)))
        self.assertTrue(second['directOverlap'])
        self.assertEqual(second['reason'], first['reason'])

    def test_one_sided_or_frozen_measurements(self):
        for field in ('left', 'right', 'front', 'bottom', 'contours'):
            with self.subTest(field=field):
                trace = CloseOnset(START.side_box)
                trace.first = trace.start = trace.last = START
                sample = replace(moving(6), **{field: getattr(START, field)})
                if field in ('front', 'bottom'):
                    with self.assertRaisesRegex(ValueError, 'front_motion_disagreement'):
                        trace._measure(sample)
                else:
                    self.assertEqual(trace._measure(sample)[0], 'incomplete_onset')

    def test_single_contour_does_not_confirm_contact(self):
        self.start()
        verdict = self.pair(replace(moving(7), contours=(4, 41)))
        self.assertTrue(verdict['brake'])
        self.assertEqual(verdict['reason'], 'incomplete_onset')
        with self.assertRaisesRegex(ValueError, 'onset_ended'):
            self.pair(moving(10))

    def test_first_contact_stops_even_if_still_closing(self):
        self.start()
        self.assertTrue(self.pair(moving(24))['brake'])
        with self.assertRaisesRegex(ValueError, 'onset_ended'):
            self.pair(moving(25))

    def test_reversal_ends_segment(self):
        self.start()
        self.pair(moving(7))
        with self.assertRaisesRegex(ValueError, 'onset_reversal'):
            self.pair(moving(4))
        with self.assertRaisesRegex(ValueError, 'onset_ended'):
            self.pair(moving(10))

    def test_off_axis_motion(self):
        self.start()
        with self.assertRaisesRegex(ValueError, 'asymmetric_jaw_motion'):
            self.pair(replace(moving(9), left=(93, 126)))

    def test_target_drift(self):
        self.start()
        with self.assertRaisesRegex(ValueError, 'onset_object_moved'):
            self.pair(replace(moving(6), near_box=(127, 99, 51, 80)))

    def test_reference_must_be_stationary(self):
        self.pair(START)
        with self.assertRaisesRegex(ValueError, 'unstable_onset_reference'):
            self.pair(moving(3))

    def test_interrupted_or_wrong_epoch(self):
        for change in (dict(activeCommandId='other'), dict(activeAcknowledgedAt=1.29),
                       dict(closeCommandId='prior'), dict(fault=True), dict(decidedAt=2.2),
                       dict(nearFrameId='near:1'), dict(previousPair=None),
                       dict(frameId='new:3'), dict(extClock=dict(sourceEarliest=1.29,
                           sourceLatest=1.33, availableAt=1.37))):
            with self.subTest(change=change):
                self.trace = CloseOnset(START.side_box, command=('close', 1.3))
                self.index, self.previous = 0, None
                self.start()
                with self.assertRaises(ValueError):
                    self.pair(moving(6), **change)
                with self.assertRaisesRegex(ValueError, 'onset_ended'):
                    self.pair(moving(10))

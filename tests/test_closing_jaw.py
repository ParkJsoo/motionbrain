"""열린 턱의 세로 범위를 벗어난 닫기 동작만 양안으로 교차 확인한다."""
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from learning.open_side_approach import _paired_marker_tip
from learning.stationary_pick_policy import _closing_masks
from learning.table_grip import CLOSE, OPEN, _closing_progress
from tests.test_table_grip import opened, plan, policy


def jaw():
    rgb = np.full((195, 155, 3), 210, np.uint8)
    rgb[96:135, 65:150] = 35
    rgb[109:122, 84:97] = (220, 190, 20)
    return rgb


def masks(rgb):
    return _closing_masks(rgb, 65, 115, 25, 66, 135)


class ClosingTipTest(unittest.TestCase):
    def test_extra_window_has_two_limits_and_requires_unique_full_tip(self):
        im = np.full((1080, 1920, 3), 230, np.uint8)
        im[747:769, 920:1100] = 30
        with self.assertRaises(ValueError):
            _paired_marker_tip(im, 1100, 510, 75)
        self.assertEqual(_paired_marker_tip(im, 1100, 510, 75, closing=True), (920, 757.5))
        for y in (690, 760, 785):
            with self.subTest(y=y), self.assertRaises(ValueError):
                _paired_marker_tip(np.roll(im, y-747, 0), 1100, 510, 75, closing=True)
        im[520:550, 920:1100] = 30
        with self.assertRaisesRegex(ValueError, 'ambiguous'):
            _paired_marker_tip(im, 1100, 510, 75, closing=True)

    def test_single_pixel_is_not_counted_until_reconnected(self):
        rgb = jaw()
        rgb[114:117, 65:67] = 70
        rgb[115, 65] = 35
        low, mid, high = masks(rgb)
        self.assertFalse(low[55, 40])
        self.assertTrue(mid[55, 40] and high[55, 40])
        rgb[114:117, 65:67] = 85
        rgb[115, 65] = 35
        self.assertIsNone(masks(rgb))
        rgb[114:118, 65:67] = 70
        rgb[115:117, 65] = 35
        self.assertIsNone(masks(rgb))

    def test_missing_duplicate_and_displaced_marks_or_tip(self):
        self.assertEqual(len(masks(jaw())), 3)
        for offset in (0, 72, 93):
            rgb = jaw()
            rgb[109:122, 84:97] = 35
            if offset:
                rgb[109:122, offset:offset+13] = (220, 190, 20)
            self.assertIsNone(masks(rgb))
        rgb = jaw()
        rgb[109:122, 99:109] = (220, 190, 20)
        self.assertIsNone(masks(rgb))
        self.assertIsNone(_closing_masks(jaw(), 66, 115, 25, 66, 135))


class ClosingVoteTest(unittest.TestCase):
    def setUp(self):
        self.p = policy(plan())
        self.start = dict(opened(), sideTracking='paired_markers', contourDistances=[34., 30.])
        self.active = dict(label=CLOSE, startFeatures=self.start)
        self.now = dict(self.start, sx=12, sy=61, gap=124, distalDepth=[85]*3,
                        edgeOverlapDepth=[78]*3, contourDistances=[29., 25.])

    def vote(self, active, *, error='side_jaw_contour_missing_or_ambiguous', **changes):
        with patch.object(self.p, 'observe', side_effect=ValueError(error)), patch(
                'learning.table_grip.observe_table_side', return_value=dict(trackingMode='paired_markers')), patch.object(
                    self.p, '_features_from_side', return_value=dict(self.now, **changes)):
            return self.p.predict(Image.new('RGB', (1, 1)), None, active_action=active)

    def test_extension_only_during_active_close(self):
        for action in (None, dict(self.active, label=OPEN)):
            self.assertNotIn('motionDecision', self.vote(action))
        self.assertNotIn('motionDecision', self.vote(self.active, error='side_jaw_tip_clipped'))
        self.assertEqual(self.vote(self.active)['motionDecision'], 'continue')
        self.assertEqual(self.vote(self.active, gap=75, sx=-14, sy=87, distalDepth=[111]*3,
                                   contourDistances=[4., 1.])['motionDecision'],
                         'planned_stop')

    def test_progress_needs_both_views_and_a_stationary_object(self):
        self.assertTrue(_closing_progress(self.start, self.now))
        for change in [dict(sx=24), dict(sy=54), dict(gap=108), dict(contourDistances=[25., 30.]),
                       dict(nearBox=[128, 99, 48, 70]), dict(sideBox=[764, 640, 60, 180]),
                       dict(edgeOverlapDepth=[20]*3), dict(bothVisible=False), dict(distalDepth=None)]:
            with self.subTest(change=change):
                self.assertNotIn('motionDecision', self.vote(self.active, **change))
        self.start.pop('sideTracking')
        self.assertNotIn('motionDecision', self.vote(self.active))

    def test_gap_alone_cannot_hide_a_reversal(self):
        self.assertEqual(self.vote(self.active)['motionDecision'], 'continue')
        self.assertNotIn('motionDecision', self.vote(self.active, gap=123, sx=16, sy=57))

    def test_cannot_return_to_unchecked_window(self):
        self.assertEqual(self.vote(self.active)['motionDecision'], 'continue')
        for now in (self.now, dict(self.now, gap=105), dict(self.now, nearBox=[130, 99, 48, 70])):
            self.assertNotIn('motionDecision', self.p.decide(now, active_action=self.active))

    def test_one_view_cannot_stall_while_the_other_advances(self):
        self.assertEqual(self.vote(self.active)['motionDecision'], 'continue')
        self.assertEqual(self.vote(self.active)['motionDecision'], 'continue')
        self.assertNotIn('motionDecision', self.vote(self.active, gap=89, contourDistances=[11., 8.]))
        self.assertEqual(self.vote(self.active, sx=9, sy=64)['motionDecision'], 'continue')
        self.assertNotIn('motionDecision', self.vote(self.active, sx=7, sy=66, gap=123))

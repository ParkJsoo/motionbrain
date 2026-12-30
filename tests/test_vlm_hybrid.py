import unittest
from unittest.mock import Mock

import numpy as np

from learning import vlm_hybrid as hybrid


class HybridReadTest(unittest.TestCase):
    def setUp(self):
        self.image = np.full((795, 320, 3), 230, np.uint8)
        self.ref = self.image[-300:].copy()
        self.image[120:160, 140:180] = self.ref[85:205, 130:170] = [235, 38, 110]
        self.image[35:112, 100:120] = self.image[35:112, 200:220] = 20
        self.image[-300:] = self.ref
        self.image[-1, 0] = 228
        self.scores = Mock(return_value=np.array([1., 0., 0.]))

    def read(self):
        return hybrid.read_panel(self.image, self.ref, self.scores, inverse_temperature=7.)

    def test_only_confirm_a_visible_opening(self):
        result = self.read()
        self.assertEqual((result.pose, result.source), ('near_space', 'roi'))
        self.assertGreater(result.confidence, 0.90)
        self.scores.assert_called_once_with()

    def test_measured_gap_does_not_call_probe(self):
        self.image[112:155, 100:120] = self.image[112:155, 200:220] = 20
        result = self.read()
        self.assertEqual((result.pose, result.source), ('near_space', 'opencv'))
        self.scores.assert_not_called()

    def test_keep_opencv_recovery_when_jaws_merge_with_background(self):
        self.image.fill(230)
        self.image[100:144, 140:180] = self.image[572:692, 130:170] = [235, 38, 110]
        self.image[20:136, 119:139] = self.image[20:136, 181:201] = 30
        self.image[126:131, 24:119] = self.image[128:133, 201:292] = 85
        result = self.read()
        self.assertEqual((result.pose, result.source), ('above_flush', 'opencv'))
        self.scores.assert_not_called()

    def test_small_pink_fragment_below_the_visible_square(self):
        self.image[170:178, 140:180] = [235, 38, 110]
        self.assertEqual(self.read().reason, 'opening_uncertain')
        self.scores.assert_not_called()

    def test_disagreeing_uncertain_or_missing_roi(self):
        for scores, reason in (([0., 2., 0.], 'disagreement'), ([0., 0., 2.], 'disagreement'),
                               ([.1, 0., 0.], 'low_confidence'), (None, 'roi_missing')):
            with self.subTest(reason=reason):
                self.scores.return_value = None if scores is None else np.array(scores)
                result = self.read()
                self.assertEqual((result.pose, result.reason), ('unknown', reason))

    def test_occlusion_and_alignment_veto_even_a_confident_probe(self):
        for rows, cols, color, reason in (
            (slice(120, 145), slice(140, 180), 230, 'pillar_visibility'),
            (slice(120, 130), slice(140, 180), 230, 'opening_uncertain'),
            (slice(144, 149), slice(130, 190), 20, 'opening_uncertain'),
            (slice(106, 112), slice(108, 110), 230, 'opening_uncertain'),
            (slice(97, 112), slice(100, 115), 230, 'opening_uncertain'),
            (slice(65, 112), slice(200, 220), 230, 'jaw_visibility'),
            (slice(128, 135), slice(133, 134), 20, 'opening_uncertain'),
            (slice(106, 112), slice(100, 120), 230, 'opening_uncertain'),
            (slice(35, 112), slice(120, 135), 20, 'opening_uncertain'),
            (slice(-300, None), slice(None), 230, 'height_uncertain'),
        ):
            with self.subTest(reason=reason, rows=rows):
                before = self.image.copy()
                self.image[rows, cols] = color
                result = self.read()
                self.assertEqual((result.pose, result.reason), ('unknown', reason))
                self.image = before
        self.scores.assert_not_called()

    def test_thin_strand_cannot_bring_a_distant_square_within_range(self):
        self.image[120:160, 140:180] = 230
        self.image[156:196, 140:180] = self.image[152:156, 150] = [235, 38, 110]
        self.assertEqual(self.read().reason, 'opening_uncertain')
        self.scores.assert_not_called()

    def test_one_sided_gap_is_not_an_opening(self):
        self.image[35:155, 100:139] = self.image[35:155, 200:220] = 20
        result = self.read()
        self.assertEqual((result.pose, result.reason), ('unknown', 'ambiguous_clearance'))
        self.scores.assert_not_called()

    def test_bad_reference_and_scores(self):
        self.ref.fill(230)
        self.assertEqual(self.read().pose, 'invalid')
        self.scores.assert_not_called()
        self.ref = self.image[-300:].copy()
        with self.assertRaisesRegex(ValueError, 'repeated'):
            self.read()
        self.ref[-1, 0] = 230
        for scores in (np.zeros((1, 3)), np.array([np.nan, 1., 2.])):
            self.scores.return_value = scores
            with self.assertRaises(ValueError):
                self.read()

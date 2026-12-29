"""표식 계측은 실패 프레임을 보존하고 복귀·학습 권한을 만들지 않는다."""
import unittest

import cv2
import numpy as np

from learning.m3_marker_replay import TipReference, compare
from tests.test_m3_pose_return_vision import scene, VIEW


class MarkerReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rgb = np.array(scene()[0])
        cls.frames = [cls.frame(i) for i in range(4)]
        cls.ref = TipReference.fit(cls.frames, VIEW)

    @classmethod
    def frame(cls, i=4):
        frame = cls.rgb.copy()
        frame[0, 0] = i
        return frame

    def test_holdout_and_reuse(self):
        result = compare(self.frame(), VIEW, self.ref)
        self.assertTrue(result['agrees'])
        self.assertFalse(result['controlEligible'])
        self.assertFalse(result['trainingEligible'])
        self.assertLess(result['errorPx'], 1e-6)
        self.assertTrue(np.allclose(result['fromMidPx'], np.subtract(result['yellow'], [1159, 402])))
        reused = compare(self.frames[1].copy(), VIEW, self.ref)
        self.assertFalse(reused['agrees'])
        self.assertEqual(reused['reason'], 'reference_frame')

    def test_missing_or_extra_yellow_keeps_contour_without_prediction(self):
        missing = np.array(scene(sticker=None)[0])
        duplicate = self.frame()
        cv2.circle(duplicate, (785, 650), 6, (240, 200, 25), -1)
        for rgb in (missing, duplicate):
            result = compare(rgb, VIEW, self.ref)
            self.assertFalse(result['agrees'])
            self.assertIn('contour', result)
            self.assertNotIn('predicted', result)

    def test_no_contour_keeps_independent_marker(self):
        rgb = self.frame()
        rgb[600:780, 780:960][rgb[600:780, 780:960].max(axis=2) < 90] = 225
        result = compare(rgb, VIEW, self.ref)
        self.assertIn('predicted', result)
        self.assertNotIn('contour', result)
        self.assertFalse(result['agrees'])

    def test_marker_shift_and_background_blob(self):
        rgb = np.array(scene(sticker=None)[0])
        cv2.circle(rgb, (871, 704), 9, (240, 200, 25), -1)
        result = compare(rgb, VIEW, self.ref)
        self.assertEqual(result['reason'], 'tip_disagreement')
        self.assertGreater(result['errorPx'], 2)
        outside = np.array(scene(sticker=None)[0])
        cv2.circle(outside, (841, 724), 8, (240, 200, 25), -1)
        self.assertEqual(compare(outside, VIEW, self.ref)['reason'], 'marker_outside_jaw')

    def test_dark_yellow_cannot_fill_its_own_boundary(self):
        rgb = np.array(scene(sticker=None)[0])
        rgb[701:731, 858:890] = 225
        cv2.circle(rgb, (868, 711), 10, (80, 65, 10), -1)
        result = compare(rgb, VIEW, self.ref)
        self.assertLess(result['errorPx'], 2)
        self.assertEqual(result['reason'], 'marker_outside_jaw')
        self.assertFalse(result['agrees'])
        with self.assertRaises(ValueError):
            TipReference.fit(self.frames[:3]+[rgb], VIEW)

    def test_separate_black_patch_with_same_left_edge(self):
        rgb = np.array(scene(sticker=None)[0])
        rgb[470:780, 750:1060] = 225
        for a, b in [((828, 699), (844, 699)), ((844, 629), (846, 699)),
                     ((840, 615), (1050, 645)), ((828, 701), (890, 728))]:
            cv2.rectangle(rgb, a, b, (31, 31, 31), -1)
        cv2.circle(rgb, (868, 711), 8, (240, 200, 25), -1)
        result = compare(rgb, VIEW, self.ref)
        self.assertLess(result['errorPx'], 2)
        self.assertEqual(result['reason'], 'marker_jaw_tip_mismatch')
        self.assertFalse(result['agrees'])

    def test_no_reference_preserves_measurements_only(self):
        result = compare(self.frame(), VIEW, None)
        self.assertEqual(result['reason'], 'invalid_marker_reference')
        self.assertIn('yellow', result)
        self.assertNotIn('predicted', result)
        self.assertFalse(result['agrees'])

    def test_invalid_reference_and_view(self):
        for batch in (self.frames[:3], [self.frame()]*4,
                      self.frames[:3]+[np.array(scene(dx=4)[0])]):
            with self.assertRaises(ValueError):
                TipReference.fit(batch, VIEW)
        with self.assertRaises(ValueError):
            TipReference((float('nan'), 0.), self.ref.sources)
        for frame, view in ((self.frame(), 'other'), (self.frame()[:480], VIEW),
                            (np.zeros_like(self.rgb), VIEW)):
            self.assertFalse(compare(frame, view, self.ref)['agrees'])

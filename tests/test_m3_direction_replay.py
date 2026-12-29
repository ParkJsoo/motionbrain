"""저장 영상의 방향 비교와 고정점 진단은 제어 판정을 대체하지 않는다."""
from dataclasses import replace
import unittest

import cv2
import numpy as np

from learning.m3_direction_replay import DirectionReference, anchor_evidence, compare_direction
from tests.test_m3_pose_return_vision import scene, VIEW


def synthetic(i, dx=0, dy=0):
    rgb = np.array(scene(dx=dx, dy=dy)[0])
    rgb[0, 0] = i
    for p, color in [((1002+dx, 613+dy), (171, 90, 137)), ((1025+dx, 588+dy), (85, 150, 97))]:
        cv2.circle(rgb, p, 10, color, -1)
    return rgb


class DirectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.frames = [synthetic(i) for i in range(4)]
        cls.ref = DirectionReference.fit(cls.frames, VIEW)

    def test_same_translation_and_disjoint_support(self):
        d = compare_direction(synthetic(5, 3, -4), VIEW, self.ref)
        self.assertTrue(d['agrees'])
        self.assertLess(d['errorPx'], 1e-6)
        self.assertAlmostEqual(d['wristDeg'], -47.39, places=2)
        self.assertAlmostEqual(d['jawDeg'], -53.09, places=2)
        self.assertGreater(d['upperEdge'][0][0], d['baseline']['contour'][0]+4)
        self.assertFalse(d['controlEligible'] or d['trainingEligible'])

    def test_edge_shift_changes_only_corrected_estimate(self):
        rgb = synthetic(6)
        for x in range(856, 875):
            y = np.where(rgb[605:753, x].max(axis=1) < 90)[0][0]+605
            rgb[y:y+6, x] = 225
        d = compare_direction(rgb, VIEW, self.ref)
        self.assertTrue(d['baseline']['agrees'])
        self.assertAlmostEqual(d['rotatedErrorPx'], 0)
        self.assertGreater(d['errorPx'], 3)
        self.assertFalse(d['agrees'])

    def test_missing_ambiguous_or_inconsistent_wrist(self):
        absent = np.array(scene()[0])
        extra = synthetic(6)
        cv2.circle(extra, (1056, 591), 10, (85, 150, 97), -1)
        cv2.circle(extra, (1031, 616), 10, (171, 90, 137), -1)
        wrong = synthetic(7)
        wrong[575:603, 1012:1040] = 225
        cv2.circle(wrong, (1034, 605), 10, (85, 150, 97), -1)
        for rgb, reason in ((absent, 'wrist_pair_missing_or_ambiguous'),
                            (extra, 'wrist_pair_missing_or_ambiguous'),
                            (wrong, 'jaw_direction_inconsistent')):
            d = compare_direction(rgb, VIEW, self.ref)
            self.assertFalse(d['agrees'])
            self.assertEqual(d['reason'], reason)
            self.assertNotIn('predicted', d)

    def test_missing_lower_edge_and_unverified_marker(self):
        blank = synthetic(7)
        blank[605:753, 891] = 225
        self.assertEqual(compare_direction(blank, VIEW, self.ref)['reason'], 'jaw_strip_missing')
        absent = synthetic(8)
        absent[695:727, 854:886] = 30
        d = compare_direction(absent, VIEW, self.ref)
        self.assertIn('jawDeg', d)
        self.assertNotIn('predicted', d)
        self.assertFalse(d['agrees'])

    def test_no_reuse_and_no_replacement_reference(self):
        self.assertEqual(compare_direction(self.frames[2], VIEW, self.ref)['reason'], 'reference_frame')
        for rgb, view, ref in [(synthetic(5), VIEW, None), (synthetic(5), 'other', self.ref),
                               (synthetic(5)[:480], VIEW, self.ref)]:
            d = compare_direction(rgb, view, ref)
            self.assertFalse(d['agrees'])
            self.assertNotIn('predicted', d)
        with self.assertRaises(ValueError):
            DirectionReference.fit(self.frames[:3]+self.frames[:1], VIEW)
        with self.assertRaises(ValueError):
            replace(self.ref, inset=float('nan'))

    def test_reference_requires_combined_two_dimensional_stability(self):
        rgb = synthetic(6)
        y, x = np.where(rgb[690:730, 850:890, 0] == 240)
        x += 850
        y += 690
        rgb[y, x] = 31
        rgb[y-1, x+1] = (240, 200, 25)
        for col in range(857, 876):
            row = np.where(rgb[605:753, col].max(axis=1) < 90)[0][0]+605
            rgb[row:row+3, col] = 225
        d = compare_direction(rgb, VIEW, self.ref)
        self.assertLess(d['rotatedErrorPx'], 2)
        self.assertGreater(d['errorPx'], 2)
        with self.assertRaisesRegex(ValueError, 'unstable_direction_reference'):
            DirectionReference.fit(self.frames[:3]+[rgb], VIEW)

    def test_anchor_does_not_follow_other_yellow_pixels(self):
        rgb = synthetic(8)
        valid = anchor_evidence(rgb, VIEW)
        self.assertTrue(valid['pixelYellow'])
        self.assertEqual(valid['reason'], 'anchor_color_only')
        rgb[695:770, 1552:1607] = 35
        rgb[752:770, 1552:1607] = (240, 200, 25)
        clipped = anchor_evidence(rgb, VIEW)
        self.assertFalse(clipped['pixelYellow'])
        self.assertEqual(clipped['reason'], 'm3_yellow_patch_clipped_or_changed')
        self.assertNotIn('center', clipped)
        rgb[695:770, 1552:1607] = 35
        cv2.circle(rgb, (1570, 730), 9, (240, 200, 25), -1)
        self.assertEqual(anchor_evidence(rgb, VIEW)['reason'], 'm3_anchor_identity_changed')

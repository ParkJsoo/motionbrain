"""가려진 뒤 턱의 위치 추정과 보류 조건. 장치나 촬영 자료를 사용하지 않는다."""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from learning.occluded_jaw import JawCorrespondence


def scene(x, y, *, cover=False, marker=True):
    rgb = np.full((1080, 1920, 3), 238, np.uint8)
    body = np.int32([[0, 0], [190, -180], [215, -133], [45, 25], [23, 15]]) + [x, y]
    cv2.fillPoly(rgb, [np.int32(body)], (37, 37, 37))
    rng = np.random.default_rng(71)
    for _ in range(150):
        dx, dy = rng.integers(8, 143), rng.integers(-21, 16)
        cv2.circle(rgb, (x+38+dx, y+3-dx+dy), 2, (13, 13, 13), -1)
    if marker:
        cv2.circle(rgb, (x+38, y+3), 9, (197, 159, 28), -1)
    if cover:
        rgb[y-10:y+180, x-43:x+12] = [235, 23, 106]
    return rgb


class ReferenceTests(unittest.TestCase):
    def test_clipped_reference_with_nonpink_edge_is_not_visible(self):
        upper, lower = scene(850, 600), scene(865, 630)
        for rgb, x, y in [(upper, 850, 600), (lower, 865, 630)]:
            for i in range(2):
                cv2.circle(rgb, (x+376+60*i, y-150-24*i), 15, (80, 140, 80), -1)
        JawCorrespondence(upper, lower)
        upper[590:785, 802:855] = [235, 23, 106]
        upper[590:785, 855:857] = [239, 219, 185]
        with self.assertRaisesRegex(ValueError, 'occluded_reference'):
            JawCorrespondence(upper, lower)


class CorrespondenceTests(unittest.TestCase):
    def setUp(self):
        # 전완 표식 판독은 기존 관측기에서 담당한다.
        tip = patch('learning.occluded_jaw.observe_side_tip')
        self.read = tip.start()
        self.addCleanup(tip.stop)
        self.read.side_effect = [((850, 600), 'paired_markers'), ((865, 630), 'paired_markers')]
        self.model = JawCorrespondence(scene(850, 600), scene(865, 630))
        self.read.side_effect = None
        self.read.return_value = ((880, 650), 'paired_markers')

    def test_visible_tip_is_a_check_not_the_prediction(self):
        self.read.return_value = ((881, 650), 'paired_markers')
        r = self.model.observe(scene(880, 650))
        self.assertFalse(r['covered'])
        self.assertAlmostEqual(r['visibleError'], 1, delta=.2)
        self.assertFalse(r['controlEligible'])
        self.assertNotIn('action', r)
        self.read.return_value = ((886, 650), 'paired_markers')
        with self.assertRaisesRegex(ValueError, 'visible_tip_disagreement'):
            self.model.observe(scene(880, 650))

    def test_hidden_tip_estimated_from_mark_and_flow(self):
        self.read.return_value = ((892, 642), 'paired_markers')
        r = self.model.observe(scene(880, 650, cover=True))
        self.assertTrue(r['covered'])
        self.assertIsNone(r['visibleError'])
        self.assertFalse(r['controlEligible'])
        self.assertNotIn('action', r)
        np.testing.assert_allclose(r['estimatedRear'], [880, 650], atol=.2)
        self.assertEqual(r['depth'], [35]*3)

    def test_reject_occluded_reference_and_invalid_span(self):
        with self.assertRaisesRegex(ValueError, 'invalid_pose_span'):
            JawCorrespondence(scene(880, 650), scene(880, 650))
        self.read.return_value = ((892, 642), 'paired_markers')
        with self.assertRaisesRegex(ValueError, 'occluded_reference'):
            JawCorrespondence(scene(880, 650, cover=True), scene(880, 650, cover=True))

    def test_no_fallback_for_failure(self):
        with self.assertRaisesRegex(ValueError, 'front_mark_missing'):
            self.model.observe(scene(880, 650, marker=False))
        with patch('learning.occluded_jaw.cv2.estimateAffinePartial2D', return_value=(None, None)):
            with self.assertRaisesRegex(ValueError, 'flow_fit_failed'):
                self.model.observe(scene(880, 650))
        self.read.return_value = ((880, 670), 'paired_markers')
        with self.assertRaisesRegex(ValueError, 'outside_local_range'):
            self.model.observe(scene(880, 670))

    def test_unrelated_dark_region_rejected(self):
        self.read.return_value = ((892, 642), 'paired_markers')
        rgb = scene(880, 650, cover=True)
        rgb[705:770, 898:967] = 12
        with self.assertRaisesRegex(ValueError, 'unverified_occluded_depth'):
            self.model.observe(rgb)

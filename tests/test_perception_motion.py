"""원본 없이 저장 영상의 변화 진단을 검증하는 모의 사례."""
import json
import unittest

import numpy as np

from learning.perception_motion import compare_views


class MotionTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(42)
        mask = np.zeros((240, 320), dtype=np.uint8)
        mask[90:165, 130:180] = 1
        self.ref = dict(
            nearMask=mask,
            sideGray=rng.integers(30, 200, (1080, 1920), dtype=np.uint8),
            nearGray=rng.integers(30, 200, (240, 320), dtype=np.uint8),
            sideBox=[870, 600, 60, 170], sideTip=[915, 645], nearBox=[130, 90, 50, 75],
            left=[80, 115], right=[230, 115], inner=[90, 220], axisDeg=[5, -5])

    def check(self, expected, **kwargs):
        vote = compare_views(self.ref, dict(self.ref, **kwargs))
        json.dumps(vote, allow_nan=False)
        self.assertEqual(vote['state'], expected, vote)
        return vote['reasons']

    def test_light_and_bounded_measurement_noise(self):
        self.check('stable', sideGray=self.ref['sideGray']+20,
                   nearGray=self.ref['nearGray']+np.arange(240, dtype=np.uint8)[:, None]//10,
                   inner=[89, 221], axisDeg=[-175, -4])

    def test_camera_shift_distinct_from_relative_motion(self):
        reasons = self.check('changed', sideGray=np.roll(self.ref['sideGray'], 5, axis=1),
                             sideBox=[875, 600, 60, 170], sideTip=[920, 645])
        self.assertEqual(reasons, ['backgroundPx'])

    def test_object_jaw_scale_and_gap(self):
        for values in (dict(nearBox=[130, 95, 50, 75]), dict(sideBox=[870, 600, 66, 187]),
                       dict(sideTip=[915, 650]), dict(axisDeg=[2, -5]),
                       dict(left=[82, 115], right=[228, 115]), dict(inner=[92, 218])):
            with self.subTest(values):
                self.check('changed', **values)

    def test_occlusion_or_missing_is_not_stability(self):
        image = self.ref['nearGray'].copy()
        image[90:140, 60:105] = 0
        self.assertIn('left_edges_unverified', self.check('unknown', nearGray=image))
        corner = self.ref['nearGray'].copy()
        corner[145:190, 160:200] = 0
        self.assertIn('nearBox_edges_unverified', self.check('unknown', nearGray=corner))
        self.assertIn('fragmented_object', self.check('unknown', fragments=2))
        self.assertIn('near_method_changed', self.check('unknown', nearMethod='linked_jaws_v1'))
        self.assertIn('missing_mask', self.check('unknown', nearMask=None))
        self.assertIn('table_reference_unverified', self.check('unknown', tableFailure='table_prism_moved'))
        side = self.ref['sideGray'].copy()
        side[650:720, 880:920] = 0
        self.assertIn('sideBox_interior_unverified', self.check('unknown', sideGray=side))
        self.check('unknown', sideGray=np.zeros_like(self.ref['sideGray']))
        for values in (dict(inner=None), dict(left=[np.nan, 0]), dict(sideTip=[0, 1080]),
                       dict(nearBox=[310, 95, 50, 75]), dict(nearGray=image[:100])):
            self.check('unknown', **values)
        self.assertEqual(compare_views(None, self.ref)['state'], 'unknown')

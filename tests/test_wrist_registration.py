from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np
from PIL import Image

from learning.wrist_registration import WristRegistration, check_pair
from tests.test_forearm_cross_check import approach_frame
from tests.test_preclose_timing import scene
from tests.test_relative_response_policy import artifact
from tests.test_wrist_evaluation import example, reference


class RegistrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rgb = np.random.default_rng(7).integers(0, 256, (1080, 1920, 3), dtype=np.uint8)
        cls.ref = dict(reference(), backgroundSha256=sha256(cls.rgb.tobytes()).hexdigest())
        cls.registration = WristRegistration(cls.ref, cls.rgb)

    def test_small_shift_keeps_independent_object_motion(self):
        image = self.rgb.copy()
        image[650:780, 810:870] = 255
        moved = cv2.warpAffine(image, np.float32([[1, 0, 3], [0, 1, -2]]), (1920, 1080))
        corrected, record = self.registration.align(moved)
        np.testing.assert_allclose(record['matrix'], [[1, 0, -3], [0, 1, 2]], atol=.15)
        self.assertTrue((corrected[652:778, 812:868] == 255).all())

    def test_large_shift_and_missing_background_are_rejected(self):
        with self.assertRaises(ValueError):
            self.registration.align(np.roll(self.rgb, 10, axis=1))
        with self.assertRaises(ValueError):
            self.registration.align(np.zeros_like(self.rgb))
        with self.assertRaisesRegex(ValueError, 'reference_changed'):
            WristRegistration(self.ref, np.roll(self.rgb, 1, axis=0))

    def test_centered_zoom_can_move_outer_corners_beyond_work_area_limit(self):
        matrix = cv2.getRotationMatrix2D((960, 540), 0, 1.008)
        zoomed = cv2.warpAffine(self.rgb, matrix, (1920, 1080))
        _, record = self.registration.align(zoomed)
        np.testing.assert_allclose(record['matrix'], cv2.invertAffineTransform(matrix), atol=.2)

    def test_scale_diagnostics_always_use_original_reference_and_do_not_unlock_alignment(self):
        for factor in (1.004, 1.012, .996, 1.0):
            matrix = cv2.getRotationMatrix2D((960, 540), 0, factor)
            frame = cv2.warpAffine(self.rgb, matrix, (1920, 1080))
            result = self.registration.diagnose_scale(frame)
            self.assertAlmostEqual(result['imageScale'], factor, delta=.0005)
            self.assertFalse(result['controlEligible'] or result['trainingEligible'])
            self.assertFalse(result['poseConsistent'])  # 임의 무늬에는 유효한 기둥·턱이 없다.
            self.assertIsNone(result['offsetChangePx'])
            if factor == 1.012:
                self.assertFalse(result['similarity']['withinLimits'])
                self.assertFalse(result['scaleOnly']['withinLimits'])
                with self.assertRaisesRegex(ValueError, 'excessive_camera_shift'):
                    self.registration.align(frame)
            else:
                self.assertTrue(result['similarity']['withinLimits'])

    def test_scale_correction_does_not_hide_panning_or_missing_background(self):
        result = self.registration.diagnose_scale(np.roll(self.rgb, 5, axis=1))
        self.assertAlmostEqual(result['imageScale'], 1., delta=.0005)
        self.assertFalse(result['adjusted']['backgroundOk'])
        with self.assertRaises(ValueError):
            self.registration.diagnose_scale(np.zeros_like(self.rgb))

    def test_registered_pair_cannot_hide_an_invalid_pose_or_camera_motion(self):
        raw = example(1, self.ref)['before']
        raw['rows'][0]['background'][0][1] = 3
        corrected = deepcopy(raw)
        corrected['rows'][0]['background'][0][1] = 0
        fits = [dict(matrix=np.eye(2, 3).tolist()) for _ in range(2)]
        check_pair(raw, corrected, fits, self.ref)
        for key, value in [('sy', -12), ('nx', 2), ('sideBox', [795, 660, 56, 190])]:
            altered = deepcopy(raw)
            altered['rows'][0]['features'][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'pose_disagreement'):
                check_pair(altered, corrected, fits, self.ref)
        with self.assertRaisesRegex(ValueError, 'background_changed'):
            check_pair(raw, raw, fits, self.ref)
        fits[1]['matrix'][1][2] = 1.5
        with self.assertRaisesRegex(ValueError, 'camera_moved'):
            check_pair(raw, corrected, fits, self.ref)

    def test_repeated_or_unbound_raw_images_fail(self):
        aligned = example(1, self.ref)['before']
        fits = [dict(matrix=np.eye(2, 3).tolist()) for _ in range(2)]
        for i in (0, 1):
            raw = deepcopy(aligned)
            raw['rows'][1]['hashes'][i] = raw['rows'][0]['hashes'][i]
            with self.assertRaisesRegex(ValueError, 'reused_frame'):
                check_pair(raw, aligned, fits, self.ref)

    def test_live_decoder_keeps_raw_pixels_and_near_view(self):
        side, near = approach_frame(), scene()[1]
        for x, y in [(100, 100), (350, 400), (450, 700), (220, 600), (1450, 280), (1500, 760)]:
            patch = np.s_[y-52:y+52, x-52:x+52]
            side[patch] = self.rgb[patch][:, :, :1]
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name)/'observer.json'
        path.write_text(json.dumps(artifact()))
        ref = dict(self.ref, box=[785, 660, 60, 190], observerSha256=sha256(path.read_bytes()).hexdigest(),
                   backgroundSha256=sha256(side.tobytes()).hexdigest())
        w = example(0, ref)['before']
        binding = dict(artifact=str(path), sha256=ref['observerSha256'],
                       approachEvaluation='close_coordinates', openStartApproach=True)
        info = dict(plan=dict(external=ref['external'], responsePolicy=binding, profiles={},
                              controllerBootId=w['proof']['boot'], gripperBootId='camP'),
                    proof=w['proof'], bindings={})
        for r in w['rows']:
            r['frameId'], r['nearFrameId'] = r['frameIds']
            info['bindings'][r['nearFrameId']] = (None, {'record': {'context': {
                'cameraIdentity': {'camera': 'gripper', 'cameraBootId': 'camP'}}}})
        calls = []

        def decode(data, row):
            calls.append(row['frameId'])
            moved, local = np.roll(side, 3, axis=1), near.copy()
            moved[4:10, 80:100] = local[0, 0] = len(calls)
            return Image.fromarray(moved), Image.fromarray(local), None

        registration = WristRegistration(ref, side)
        result = registration.observe(info, w['rows'], decode, ref, side)
        self.assertEqual(len(calls), 2)
        for a, b in zip(result['raw']['rows'], result['aligned']['rows'], strict=True):
            self.assertEqual(a['background'][0][1], 3)
            self.assertEqual(b['background'][0][1], 0)
            self.assertNotEqual(a['hashes'][0], b['hashes'][0])
            self.assertEqual(a['hashes'][1], b['hashes'][1])

        # 실제로 이동한 기둥을 배율 변화로 흡수하면 안 된다.
        moved = side.copy()
        moved[655:860, 765:855] = side[655:860, 777:867]
        matrix = cv2.getRotationMatrix2D((960, 540), 0, 1.006)
        sample = registration.diagnose_scale(cv2.warpAffine(moved, matrix, (1920, 1080)))
        self.assertTrue(sample['adjusted']['backgroundOk'])
        self.assertFalse(sample['poseConsistent'])
        self.assertAlmostEqual(sample['adjusted']['pose']['box'][0], 773, delta=1)
        self.assertAlmostEqual(sample['adjusted']['pose']['toolPoint'][0], 852, delta=1)

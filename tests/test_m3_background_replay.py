"""저장 영상의 배경 후보 비교. 합성 이동과 모터 출력은 구분한다."""
import unittest

import cv2
import numpy as np
from PIL import Image

from learning.m3_background_replay import BackgroundReplay, DirectionReference
from tests.test_m3_direction_replay import VIEW, synthetic


def frame(i, dx=0, dy=0):
    rgb = synthetic(i, dx, dy)
    rgb[750:887, 430:550] = rgb[750:887, 60:180]
    return Image.fromarray(rgb)


class BackgroundTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        images = [frame(i) for i in range(4)]
        cls.direction = DirectionReference.fit([np.asarray(im) for im in images], VIEW)
        cls.replay = BackgroundReplay(images[0], VIEW, cls.direction)

    def test_reference_frames_never_count_as_evaluation(self):
        for i in range(4):
            d = self.replay.check(frame(i), VIEW)
            self.assertEqual(d['reason'], 'reference_frame' if not i else 'direction_reference')
        with self.assertRaisesRegex(ValueError, 'direction_source_mismatch'):
            BackgroundReplay(frame(7), VIEW, self.direction)

    def test_tip_against_fixed_background(self):
        self.assertEqual(self.replay.check(frame(8), VIEW)['reason'], 'no_resolved_change')
        d = self.replay.check(frame(9, -4, 3), VIEW)
        self.assertEqual(d['reason'], 'tip_change_only')
        self.assertAlmostEqual(d['observedPx'], 5.)
        self.assertAlmostEqual(d['predictedPx'], 5.)
        self.assertFalse(d['trainingEligible'] or d['controlEligible'])

    def test_whole_image_shift_and_rotation_around_corner(self):
        rgb = np.asarray(frame(7))
        for matrix in (np.float32([[1, 0, 3], [0, 1, -2]]),
                       cv2.getRotationMatrix2D((498, 818), .1, 1)):
            moved = cv2.warpAffine(rgb, matrix, (1920, 1080), borderMode=cv2.BORDER_REPLICATE)
            d = self.replay.check(Image.fromarray(moved), VIEW)
            self.assertIn('registrationError', d)
            self.assertEqual(d['reason'], 'background_unverified')
        self.assertTrue(d['patches']['corner']['stable'])

    def test_occlusion_does_not_refresh_template(self):
        image = frame(7, -4, 3)
        image.paste((230, 230, 230), (440, 760, 555, 875))
        d = self.replay.check(image, VIEW)
        self.assertFalse(d['patches']['corner']['stable'])
        self.assertEqual(d['reason'], 'background_unverified')
        self.assertEqual(self.replay.check(frame(9, -4, 3), VIEW)['reason'], 'tip_change_only')

    def test_weak_template_invalid_input_and_missing_direction(self):
        plain = BackgroundReplay(Image.fromarray(synthetic(1)), VIEW)
        d = plain.check(Image.fromarray(synthetic(2)), VIEW)
        self.assertEqual(d['patches']['corner']['template'], 'm3_anchor_contrast')
        d = BackgroundReplay(frame(1), VIEW).check(frame(5), VIEW)
        self.assertEqual(d['reason'], 'direction_unverified')
        with self.assertRaises(ValueError):
            BackgroundReplay(frame(0), VIEW, corner=(900, 720))
        for image, view in ((frame(7), 'other'), (frame(7).convert('L'), VIEW), (None, VIEW)):
            with self.assertRaises(ValueError):
                self.replay.check(image, view)

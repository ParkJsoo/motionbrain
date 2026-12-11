import unittest

import numpy as np
from PIL import Image

from learning.preclose_timing import _upper_face, compare_preclose_timing
from learning.relative_response_policy import RelativeResponsePolicy
from tests.test_relative_response_policy import artifact
from tests.test_stationary_pick_policy import marked_jaw


def scene():
    side = np.full((1080, 1920, 3), 180, np.uint8)
    marked_jaw(side, 890, 618, 672)
    side[650:830, 934:960] = (240, 20, 100)
    side[672:830, 900:934] = (240, 20, 100)
    near = np.full((240, 320, 3), 180, np.uint8)
    near[20:127, 93:108] = near[20:127, 213:228] = 30
    near[78:118, 140:180] = (240, 20, 100)
    return side, near


class PrecloseTimingTests(unittest.TestCase):
    def setUp(self):
        self.policy = RelativeResponsePolicy(artifact(), approach_evaluation='close_coordinates')
        self.side, self.near = scene()

    def compare(self, **kwargs):
        return compare_preclose_timing(self.policy, Image.fromarray(self.side),
                                       Image.fromarray(self.near), **kwargs)

    def test_upper_face_changes_only_replayed_class(self):
        result = self.compare()
        self.assertEqual((result['baseline'], result['candidate']), ('approach', 'close'))
        self.assertNotIn('action', result)
        vote = self.policy.predict(Image.fromarray(self.side), Image.fromarray(self.near))
        self.assertEqual(vote['action'], 'wrist/down')

    def test_no_expansion_of_allowed_actions(self):
        self.assertEqual(self.compare(eligible=['wrist/down'])['candidate'], 'approach')
        self.assertEqual(self.compare(eligible=[])['candidate'], 'hold')
        with self.assertRaises(ValueError):
            self.compare(eligible='wrist/down,gripper/close')

    def test_no_profile_from_narrow_or_disjoint_dark_rows(self):
        mask = np.zeros((135, 60), bool)
        mask[:18, ::2] = True
        self.assertFalse(_upper_face([mask]*3, 180, 60))
        mask[:6, :15] = True
        self.assertTrue(_upper_face([mask]*3, 180, 60))
        self.assertFalse(_upper_face([mask, mask, np.roll(mask, 15, axis=1)], 180, 60))
        mask[5] = False
        self.assertFalse(_upper_face([mask]*3, 180, 60))

    def test_limited_vertical_overlap_blocks_close(self):
        self.near[78:118, 140:180] = 180
        self.near[102:142, 140:180] = (240, 20, 100)
        result = self.compare()
        self.assertEqual(result['baselineAction'], 'wrist/down')
        self.assertEqual(result['candidate'], 'hold')
        self.assertEqual(result['reason'], 'insufficient_bilateral_profile')

    def test_one_missing_finger_is_unreadable(self):
        self.near[:, 213:228] = 180
        result = self.compare()
        self.assertTrue(result['baselineUnreadable'])
        self.assertTrue(result['candidateUnreadable'])
        self.assertEqual(result['candidate'], 'hold')

    def test_roi_clipping_and_small_pink_print_cannot_qualify_as_a_full_face(self):
        for y, bottom, x, right in [(30, 68, 140, 180), (100, 108, 155, 165),
                                     (50, 100, 140, 180)]:
            with self.subTest(y=y):
                self.near[:] = scene()[1]
                self.near[78:118, 140:180] = 180
                self.near[y:bottom, x:right] = (240, 20, 100)
                result = self.compare()
                self.assertFalse(result['baselineUnreadable'])
                self.assertEqual(result['baseline'], 'approach')
                self.assertTrue(result['candidateUnreadable'])
                self.assertEqual(result['candidate'], 'hold')

    def test_no_close_when_object_is_outside_the_jaw_face(self):
        self.side[:] = 180
        marked_jaw(self.side, 980, 618, 672)
        self.side[650:830, 900:960] = (240, 20, 100)
        self.assertEqual(self.compare()['candidate'], 'approach')

    def test_unmarked_black_print_cannot_create_a_positive(self):
        self.side[:, 1100:] = 180
        self.side[600:790, 880:900] = 180
        self.assertEqual(self.compare()['candidate'], 'hold')

    def test_nearly_closed_gripper_is_not_an_open_start(self):
        self.near[:, :140] = self.near[:, 180:] = 180
        self.near[20:127, 110:125] = self.near[20:127, 195:210] = 30
        self.assertEqual(self.compare()['candidate'], 'hold')

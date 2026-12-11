import unittest
from unittest.mock import patch

import cv2
import numpy as np
from PIL import Image

from learning.open_side_approach import LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW, observe_cross_checked_side
from learning.preclose_timing import compare_preclose_timing
from learning.relative_response_policy import RelativeResponsePolicy
from tests.test_relative_response_policy import artifact
from tests.test_preclose_timing import scene as preclose_scene


def approach_frame():
    side = np.full((1080, 1920, 3), 238, np.uint8)
    side[660:850, 785:845] = (235, 23, 106)
    # 전완 한 쌍과 물체보다 아래를 가리키는 별도 녹색 한 쌍.
    for center in ((1244, 513), (1308, 482), (1679, 948), (1747, 916)):
        cv2.circle(side, center, 15, (85, 150, 97), -1)
    side[620:652, 852:1120] = 38
    cv2.ellipse(side, (1051, 635), (15, 8), 0, 0, 360, (141, 87, 121), -1)
    cv2.circle(side, (891, 636), 6, (210, 166, 23), -1)
    return side


class ForearmCrossCheckTests(unittest.TestCase):
    def setUp(self):
        self.policy = RelativeResponsePolicy(artifact(), approach_evaluation='close_coordinates',
                                             open_start_approach=True)
        self.side = approach_frame()
        self.near = preclose_scene()[1]

    def compare(self, **kwargs):
        return compare_preclose_timing(self.policy, Image.fromarray(self.side),
                                       Image.fromarray(self.near), **kwargs)

    def test_recovery_is_offline_opt_in_and_keeps_the_original_observation(self):
        original = self.compare()
        self.assertTrue(original['candidateUnreadable'])
        result = self.compare(cross_check_forearm=True)
        self.assertTrue(result['baselineUnreadable'])
        self.assertFalse(result['candidateUnreadable'])
        self.assertEqual(result['recoveredTip'], [852, 635.5])
        self.assertEqual(result['recoveredBox'], [785, 660, 60, 190])
        self.assertEqual(result['candidate'], 'approach')
        self.assertNotIn('action', result)
        self.assertEqual(self.compare(), original)
        self.assertEqual(self.compare(cross_check_forearm=1), original)

    def test_recovered_observation_is_not_an_action_approval(self):
        result = self.compare(cross_check_forearm=True, eligible=[])
        self.assertFalse(result['candidateUnreadable'])
        self.assertEqual(result['candidate'], 'hold')
        self.assertEqual(result['reason'], 'no_executable_approach')

    def test_missing_near_finger_still_holds(self):
        self.near[:, 210:230] = 180
        result = self.compare(cross_check_forearm=True)
        self.assertTrue(result['candidateUnreadable'])
        self.assertEqual(result['candidate'], 'hold')

    def test_missing_wrist_or_yellow_mark_and_disconnected_lead_are_rejected(self):
        for region in (np.s_[620:652, 1030:1070], np.s_[620:652, 880:901],
                       np.s_[620:652, 950:960]):
            with self.subTest(region=region):
                self.side = approach_frame()
                self.side[region] = 238
                result = self.compare(cross_check_forearm=True)
                self.assertTrue(result['candidateUnreadable'])
                self.assertEqual(result['candidate'], 'hold')

    def test_competing_visible_pair_is_not_resolved_by_order(self):
        cv2.circle(self.side, (1372, 451), 15, (85, 150, 97), -1)
        with self.assertRaises(ValueError):
            observe_cross_checked_side(self.side, view_id=LEGACY_SIDE_VIEW)

    def test_thin_lead_connected_to_the_jaw_is_not_a_tip(self):
        self.side[620:652, 880:900] = 38
        cv2.circle(self.side, (876, 636), 6, (210, 166, 23), -1)
        self.side[633:636, 838:856] = 30
        result = self.compare(cross_check_forearm=True)
        self.assertEqual(result['reason'], 'side_jaw_edge_too_thin')
        self.assertTrue(result['candidateUnreadable'])
        self.assertEqual(result['candidate'], 'hold')

    def test_loop_of_wire_attached_to_jaw_is_not_a_tip(self):
        self.side[620:652, 880:900] = 38
        cv2.circle(self.side, (876, 636), 6, (210, 166, 23), -1)
        loop = np.array([[854, 633], [840, 625], [840, 641], [854, 648]], np.int32)
        cv2.polylines(self.side, [loop], False, (30, 30, 30), 3)
        result = self.compare(cross_check_forearm=True)
        self.assertEqual(result['reason'], 'side_jaw_edge_too_thin')
        self.assertTrue(result['candidateUnreadable'])
        self.assertEqual(result['candidate'], 'hold')

    def test_upper_face_rechecks_the_same_marker_path(self):
        self.side[660:850, 785:845] = 238
        self.side[620:652, 880:900] = 38
        cv2.circle(self.side, (876, 636), 6, (210, 166, 23), -1)
        self.side[630:810, 896:922] = self.side[652:810, 862:896] = (240, 20, 100)
        crossed = self.compare(cross_check_forearm=True)
        self.side[890:] = 238
        direct = self.compare()
        self.assertEqual(crossed['recoveredTip'], [852, 635.5])
        self.assertEqual(crossed['reason'], 'two_view_upper_face')
        self.assertEqual(crossed['candidate'], direct['candidate'])
        self.assertFalse(crossed['candidateUnreadable'])

    def test_clipped_window_reaching_above_object_bottom_vetoes_recovery(self):
        self.side[890:] = 238
        for center in ((1679, 770), (1747, 738)):
            cv2.circle(self.side, center, 15, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'search_region_clipped'):
            observe_cross_checked_side(self.side, view_id=LEGACY_SIDE_VIEW)

    def test_tip_disagreement_rejects_both(self):
        with patch('learning.open_side_approach._single_marker_tip', return_value=(855, 635.5)):
            result = self.compare(cross_check_forearm=True)
            self.assertEqual(result['reason'], 'side_wrist_forearm_disagree')
            self.assertEqual(result['candidate'], 'hold')

    def test_never_reinterpret_single_pair_wrong_view_or_missing_object(self):
        with self.assertRaisesRegex(ValueError, 'legacy_view'):
            observe_cross_checked_side(self.side, view_id=WIDE_SIDE_VIEW)
        self.side[890:] = 238
        with self.assertRaisesRegex(ValueError, 'multiple_forearm_pairs'):
            observe_cross_checked_side(self.side, view_id=LEGACY_SIDE_VIEW)
        self.side[660:850] = 238
        self.assertEqual(self.compare(cross_check_forearm=True), self.compare())

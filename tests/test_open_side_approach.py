import unittest

import cv2
import numpy as np

from learning.open_side_approach import (LEGACY_SIDE_VIEW, observe_open_side, observe_open_start_side,
                                         observe_side_tip, observe_table_side)


def scene(object_x=849, object_y=662, object_height=206):
    frame = np.full((1080, 1920, 3), 238, np.uint8)
    for center in ((1154, 353), (1218, 322)):
        cv2.circle(frame, center, 15, (85, 150, 97), -1)
    frame[460:492, 762:1030] = 38
    frame[object_y:object_y+object_height, object_x:object_x+60] = (235, 23, 106)
    return frame


class OpenSideApproachTest(unittest.TestCase):
    def test_table_uses_current_prism_and_jaw_across_partial_occlusion(self):
        frame = scene()
        args = dict(view_id=LEGACY_SIDE_VIEW, anchor_box=[849, 662, 60, 206])
        self.assertEqual(observe_table_side(frame, **args),
                         observe_open_side(frame, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True))
        frame = scene(747, 385, 186)
        frame[451:507, 762:1030] = 38
        with self.assertRaisesRegex(ValueError, 'single_upright_prism'):
            observe_open_side(frame, view_id=LEGACY_SIDE_VIEW, check_repeated_tip=True)
        args['anchor_box'] = [746, 386, 61, 185]
        self.assertEqual(observe_table_side(frame, **args),
                         dict(box=[747, 385, 60, 186], toolPoint=[762, 478.5],
                              trackingMode='paired_markers', sideOffsetPx=[-15, 93.5]))
        args['anchor_box'] = [742, 385, 60, 186]
        with self.assertRaisesRegex(ValueError, 'table_prism_moved'):
            observe_table_side(frame, **args)

    def test_table_requires_connected_upright_ends_and_real_jaw(self):
        args = dict(view_id=LEGACY_SIDE_VIEW, anchor_box=[747, 385, 60, 186])
        for case in ('absent', 'gap', 'thin', 'tilt', 'top', 'bottom', 'gray', 'other', 'markers'):
            with self.subTest(case=case):
                frame = scene(747, 385, 186)
                frame[451:507, 762:1030] = 38
                if case == 'absent':
                    frame[385:571, 747:807] = 238
                    frame[451:507, 762:1030] = 38
                elif case == 'gap':
                    frame[451:507, 747:762] = 238
                elif case == 'thin':
                    frame[451:507, 747:758] = 238
                elif case == 'tilt':
                    frame[385:408, 747:757] = frame[551:571, 797:807] = 238
                elif case == 'top':
                    frame[385:408, 747:765] = 238
                elif case == 'bottom':
                    frame[551:571, 747:765] = 238
                elif case == 'gray':
                    frame[425:451, 762:807] = 148
                elif case == 'other':
                    frame[200:386, 150:210] = (235, 23, 106)
                elif case == 'markers':
                    cv2.circle(frame, (1282, 291), 15, (85, 150, 97), -1)
                with self.assertRaises(ValueError):
                    observe_table_side(frame, **args)

    def test_unknown_view_abstains_even_when_legacy_scene_is_visible(self):
        frame = scene()
        self.assertEqual(observe_side_tip(frame), observe_side_tip(frame, view_id=LEGACY_SIDE_VIEW))
        with self.assertRaisesRegex(ValueError, 'unregistered_side_view'):
            observe_side_tip(frame, view_id='typo')

    def test_target_moves_but_tool_does_not(self):
        for x, y, height in [(350, 635, 177), (849, 662, 206), (1150, 540, 196)]:
            result = observe_open_side(scene(x, y, height))
            self.assertEqual(result['toolPoint'], [762, 475.5])
            self.assertEqual(result['box'], [x, y, 60, height])
            self.assertEqual(result['sideOffsetPx'], [762-x-30, 475.5-y])

    def test_ambiguous_forearm_or_tool_does_not_produce_a_point(self):
        frame = scene()
        cv2.circle(frame, (1282, 291), 15, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'forearm_pair'):
            observe_open_side(frame)
        frame = scene()
        frame[526:549, 774:1035] = 35
        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            observe_open_side(frame)

    def test_endpoint_near_marker_boundary_still_requires_unique_contour(self):
        frame = scene()
        frame[460:492, 762:854] = 238
        self.assertEqual(observe_open_side(frame)['toolPoint'], [854, 475.5])
        frame[526:549, 855:1035] = 35
        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            observe_open_side(frame)
        frame[526:549, 855:1035] = 238
        frame[460:492, 854:858] = 238
        with self.assertRaisesRegex(ValueError, 'jaw_contour'):
            observe_open_side(frame)

    def test_open_start_can_reject_background_markers_by_original_jaw_region(self):
        frame = scene(object_y=682, object_height=180)
        for center in ((1679, 948), (1747, 916)):
            cv2.circle(frame, center, 17, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'forearm_pair'):
            observe_open_side(frame)
        self.assertEqual(observe_open_start_side(frame)['toolPoint'], [762, 475.5])
        frame = scene(object_y=520, object_height=180)
        for center in ((1679, 948), (1747, 916)):
            cv2.circle(frame, center, 17, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'forearm_pair'):
            observe_open_start_side(frame)

    def test_open_start_preserves_a_clipped_candidate_above_the_table(self):
        frame = scene(object_y=682, object_height=180)
        for center in ((1679, 770), (1747, 738)):
            cv2.circle(frame, center, 17, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'side_jaw_search_region_clipped'):
            observe_open_start_side(frame)

    def test_single_forearm_mark_needs_wrist_and_connected_jaw(self):
        for hidden in ((1154, 353), (1218, 322)):
            frame = scene()
            cv2.circle(frame, hidden, 20, (238, 238, 238), -1)
            with self.assertRaisesRegex(ValueError, 'single_marker_jaw'):
                observe_open_side(frame)
            cv2.ellipse(frame, (961, 475), (15, 8), 0, 0, 360, (141, 87, 121), -1)
            result = observe_open_side(frame)
            self.assertEqual(result['trackingMode'], 'single_marker_wrist_contour')
            self.assertEqual(result['toolPoint'], [762, 475.5])
            frame[452:495, 929:941] = 238
            with self.assertRaisesRegex(ValueError, 'single_marker_jaw'):
                observe_open_side(frame)

    def test_unrelated_pink_object_or_disconnected_wrist_cannot_stand_in_for_jaw(self):
        frame = scene()
        cv2.circle(frame, (1218, 322), 20, (238, 238, 238), -1)
        cv2.ellipse(frame, (961, 503), (15, 8), 0, 0, 360, (141, 87, 121), -1)
        with self.assertRaisesRegex(ValueError, 'single_marker_jaw'):
            observe_open_side(frame)

    def test_missing_target_and_wrong_image_contract(self):
        frame = scene()
        frame[662:870] = 238
        with self.assertRaisesRegex(ValueError, 'upright_prism'):
            observe_open_side(frame)
        with self.assertRaisesRegex(ValueError, '1080p_rgb'):
            observe_open_side(frame[::2, ::2])

    def test_clipped_competitor_cannot_disambiguate_a_visible_contour(self):
        frame = scene()
        frame[337:393, 740:1030] = 38
        with self.assertRaisesRegex(ValueError, 'tip_clipped'):
            observe_open_side(frame)
        frame = scene()
        frame[530:552, 620:1030] = 38
        with self.assertRaisesRegex(ValueError, 'tip_clipped'):
            observe_open_side(frame)

    def test_truncated_marker_cannot_locate_search_window(self):
        frame = scene()
        frame[300:380] = 238
        cv2.circle(frame, (1845, 353), 15, (85, 150, 97), -1)
        cv2.circle(frame, (1919, 322), 25, (85, 150, 97), -1)
        with self.assertRaisesRegex(ValueError, 'marker_clipped'):
            observe_open_side(frame)

    def test_wide_green_core_diagnostic_still_requires_visible_jaw(self):
        from learning.open_side_approach import WIDE_SIDE_VIEW

        rgb = np.full((1080, 1920, 3), 220, np.uint8)
        rgb[469:500, 782:1010] = 48
        cv2.ellipse(rgb, (940, 480), (13, 8), 0, 0, 360, (141, 87, 121), -1)
        green = (85, 150, 97)
        cv2.ellipse(rgb, (968, 480), (10, 9), 0, 0, 360, green, -1)
        ambiguous = rgb.copy()
        ambiguous[550:610] = rgb[450:510]
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(ambiguous, view_id=WIDE_SIDE_VIEW, diagnose_green_core=True)
        cv2.line(rgb, (975, 475), (986, 466), green, 1)
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(rgb, view_id=WIDE_SIDE_VIEW)
        result = observe_side_tip(rgb, view_id=WIDE_SIDE_VIEW, diagnose_green_core=True)
        self.assertEqual(result, ((782, 484), 'wide_wrist_jaw_green_core'))
        rgb[450:510, 904:910] = 220
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(rgb, view_id=WIDE_SIDE_VIEW, diagnose_green_core=True)

    def test_wide_wrist_markers_require_connected_unclipped_distal_jaw(self):
        from learning.open_side_approach import WIDE_SIDE_VIEW, observe_side_tip
        rgb = np.full((1080, 1920, 3), 220, np.uint8)
        rgb[469:500, 782:1010] = 48
        cv2.ellipse(rgb, (940, 480), (13, 8), 0, 0, 360, (141, 87, 121), -1)
        cv2.ellipse(rgb, (968, 480), (10, 9), 0, 0, 360, (85, 150, 97), -1)
        tip, mode = observe_side_tip(rgb, view_id=WIDE_SIDE_VIEW)
        self.assertEqual((tip, mode), ((782, 484), 'wide_wrist_jaw_contour'))
        with self.assertRaises(ValueError):
            observe_side_tip(rgb)
        # Rotation changes the physical digit that forms the leftmost corner.
        rotated = cv2.warpAffine(rgb, cv2.getRotationMatrix2D((940, 480), 80, 1),
                                 (1920, 1080), borderValue=(220, 220, 220))
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(rotated, view_id=WIDE_SIDE_VIEW)
        # A 45-pixel wrist patch occurs in the stationary wide near-object view.
        wide_patch = rgb.copy()
        cv2.ellipse(wide_patch, (940, 480), (22, 8), 0, 0, 360, (141, 87, 121), -1)
        self.assertEqual(observe_side_tip(wide_patch, view_id=WIDE_SIDE_VIEW), (tip, mode))
        wide_patch[450:510, 904:910] = 220
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(wide_patch, view_id=WIDE_SIDE_VIEW)
        clipped = np.roll(rgb, -785, axis=1)
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(clipped, view_id=WIDE_SIDE_VIEW)
        rgb[450:510, 904:910] = 220
        with self.assertRaisesRegex(ValueError, 'wide_wrist_jaw'):
            observe_side_tip(rgb, view_id=WIDE_SIDE_VIEW)

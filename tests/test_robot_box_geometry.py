from unittest import TestCase
from unittest.mock import patch

import cv2
import numpy as np

from learning.robot_box_geometry import GripperGeometry, pillar_outline
from learning.robot_yolo import Box, iou
from tools.replay_robot_yolo_tracking import location_comparison


class GeometryTest(TestCase):
    def setUp(self):
        self.frame = np.full((640, 640, 3), 200, np.uint8)
        self.p = Box('pink_pillar', 210, 320, 36, 120, .77)
        self.g = Box('gripper', 260, 200, 180, 110, .7)
        patch_image = self.frame[200:310, 260:440]
        patch_image[:] = 40
        rng = np.random.default_rng(145)
        for x, y, r in rng.integers([4, 4, 2], [177, 107, 7], (140, 3)):
            cv2.circle(patch_image, (int(x), int(y)), int(r), (160, 160, 160), -1)
        self.train = [('jaw', self.frame, [self.p, self.g])]

    def test_rotated_partial_target_without_yolo_and_next_blank(self):
        model = GripperGeometry(self.train, ['jaw'])
        matrix = cv2.getRotationMatrix2D((350, 255), 22, 1.)
        matrix[:, 2] += (65, 40)
        moved = cv2.warpAffine(self.frame, matrix, (640, 640))
        moved[:, :396] = 200
        result = model.refine(moved, [self.p])
        self.assertEqual(result[0], self.p)
        self.assertEqual(len(result), 2)
        self.assertIsNone(result[1].score)
        self.assertGreater(iou(result[1], Box('gripper', 311, 210, 208, 170)), .90)
        self.assertEqual(model.refine(np.zeros_like(moved), []), [])

    def test_unknown_duplicate_and_textureless_templates_fail(self):
        for names in ([], ['unknown'], ['jaw', 'jaw']):
            with self.assertRaises(ValueError):
                GripperGeometry(self.train, names)
        self.frame[:] = 200
        with self.assertRaises(ValueError):
            GripperGeometry(self.train, ['jaw'])

    def test_conflicts_and_visible_tip_do_not_shorten_the_gripper(self):
        model = GripperGeometry(self.train, ['jaw'])
        short = Box('gripper', 299, 207, 160, 105)
        remote = Box('gripper', 35, 21, 172, 99)
        with patch.object(model, 'candidates') as found:
            found.return_value = [(25, short)]
            self.assertEqual(model.refine(self.frame, [self.g]), [self.g])
            self.assertEqual(model.refine(self.frame, [self.g, remote]), [self.g, remote])
            found.return_value = [(25, short), (12, remote)]
            self.assertEqual(model.refine(self.frame, []), [])
            found.return_value = [(8, short)]
            self.assertEqual(model.refine(self.frame, []), [])
            found.return_value = [(25, remote)]
            self.assertEqual(model.refine(self.frame, [self.g]), [self.g])

    def test_split_pillar_requires_unique_support_and_retains_other_boxes(self):
        self.frame[320:440, 210:246] = (96, 25, 213)
        self.frame[360:382, 210:246] = 20
        hint = Box('pink_pillar', 198, 320, 48, 120, .6)
        for old, proposals in [([self.g], [hint]), ([self.g, hint], [])]:
            out = pillar_outline(self.frame, old, proposals)
            self.assertEqual(iou(out[0], self.p), 1.)
            self.assertEqual(out[1], self.g)
        for hints in ([], [hint, self.p]):
            self.assertEqual(pillar_outline(self.frame, [], hints), [])
        self.frame[350:410, 210:246] = 20
        self.assertEqual(pillar_outline(self.frame, [], [hint]), [])
        self.frame[320:440, 210:246] = 180
        self.assertEqual(pillar_outline(self.frame, [], [hint]), [])

    def test_missing_or_duplicate_is_zero_and_center_uses_common_frames_only(self):
        m = location_comparison([[self.p, self.g]] * 3, [[self.g], [], [self.g, self.g]],
                                [[self.p, self.g]] * 3)
        self.assertEqual(m['gripper']['paired'], 1)
        self.assertEqual(m['gripper']['scaleCheck']['meanIoU'], 1/3)
        self.assertEqual(m['gripper']['geometry']['at75'], 3)
        self.assertIsNone(m['pink_pillar']['geometry']['pairedMeanCenterPx'])

    def test_measure_extended_tip_with_plate_and_mark_then_abstain_on_blank(self):
        model = GripperGeometry(self.train, ['jaw'])
        scene = np.full_like(self.frame, 200)
        scene[230:248, 210:387] = 35
        scene[196:201, 333:426] = (10, 160, 205)
        scene[256:264, 352:368] = (110, 55, 122)
        with patch.object(model, 'candidates', return_value=[]):
            result = model.refine(scene, [self.g])
            find_points = cv2.findNonZero
            for shape in ((-1, 2), (-1, 1, 2)):
                with patch.object(cv2, 'findNonZero', side_effect=lambda m: find_points(m).reshape(shape)):
                    self.assertEqual(model.refine(scene, [self.g]), result)
            self.assertEqual(len(result), 1)
            self.assertEqual(result[0].x, 210)
            self.assertIsNone(result[0].score)
            scene[230:248, 210:387] = 200
            scene[230:240, 180:193] = 35
            self.assertEqual(model.refine(scene, []), [])
            # A connection outside the expected jaw cannot bridge the gap.
            scene[230:311, 180:193] = 35
            scene[230:311, 322:335] = 35
            scene[300:311, 180:335] = 35
            self.assertEqual(model.refine(scene, []), [])
            scene[:] = 180
            self.assertEqual(model.refine(scene, [self.p, self.g]), [self.p])
            strong = Box('gripper', 260, 200, 180, 110, .9)
            self.assertEqual(model.refine(scene, [strong]), [strong])

    def test_mark_elsewhere_cannot_confirm_a_camera_detection(self):
        model = GripperGeometry(self.train, ['jaw'])
        scene = np.full_like(self.frame, 200)
        scene[256:264, 512:528] = (110, 55, 122)
        self.assertEqual(model.refine(scene, [self.g]), [])

    def test_shared_hsv_matches_separate_passes_between_frame_changes(self):
        model = GripperGeometry(self.train, ['jaw'])
        for image in (self.frame, np.full_like(self.frame, 190), self.frame):
            expected = model.refine(image, pillar_outline(image, [self.p, self.g], []))
            with patch('cv2.cvtColor', wraps=cv2.cvtColor) as convert:
                result = model.refine_frame(image, [self.p, self.g], [])
                self.assertEqual(expected, result)
                self.assertEqual(sum(c.args[1] == cv2.COLOR_BGR2HSV
                                     for c in convert.call_args_list), 1)

    def test_cropped_mark_measurements_keep_absolute_coordinates_and_edge_components(self):
        from learning.robot_box_geometry import _marks
        hsv = np.zeros_like(self.frame)
        self.assertEqual(_marks(hsv), [])
        hsv[402:407, 120:140] = (145, 112, 130)
        self.assertEqual(_marks(hsv), [])
        hsv[402:410, 120:140] = (145, 112, 130)
        self.assertEqual(_marks(hsv), [(130, 406)])
        hsv[:8, :10] = (145, 112, 130)
        hsv[-10:, -12:] = (145, 112, 130)
        self.assertCountEqual(_marks(hsv), [(5, 4), (130, 406), (634, 635)])

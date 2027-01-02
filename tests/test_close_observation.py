"""합성 원본으로 V2 접근 투표와 닫기 전 기하의 차이를 확인한다."""
import unittest
from unittest.mock import patch

from PIL import Image

from learning.action_execution import V2_CLOSE_PREFIX
from learning.close_observation import observe_close
from learning.sequence_approach import SequenceApproachPolicy
from learning.table_grip import CLOSE, OPEN
from learning.visual_servo import VisualServo
from tests.test_closed_gripper_perception import near_image, side_image
from tests.test_relative_response_policy import artifact
from tests.test_sequence_approach import scene
from tests.test_table_grip import plan, policy


def images(offset=-44, shift=0, rise=0):
    side = side_image(offset=offset, groove=0, rise=rise)
    near = near_image(left=94+shift, right=226+shift, end=112)
    return Image.fromarray(side), Image.fromarray(near[:, :, ::-1])


def approach(cls=SequenceApproachPolicy):
    model = artifact()
    model['closeGoals'] = [dict(point=[.4, .3, -.05, .14], source='test', profile='observed_deep')]
    if cls is VisualServo:
        a = dict(scene(sx=18, sy=0, nx=-4, ny=23, gap=133), distalDepth=[20]*3)
        b = dict(a, sx=21, sy=11, distalDepth=[31]*3)
        model['descentResponses'] = [dict(source='test', before=[a, a], after=[b, b])]
    return cls(model, approach_evaluation='close_coordinates')


def table():
    config = plan()
    config['tableGrip']['openReference'].update(
        sideBox=[900, 650, 54, 180], width=54, sx=17, sy=67.5, nx=0, ny=17.5, gap=132,
        objectWidth=40, objectHeight=62, nearTop=-14, nearBox=[140, 98, 40, 62],
        leftMargin=38, rightMargin=38, contourDistances=[39, 39], distalDepth=[85]*3,
        edgeOverlapDepth=[86]*3, sideOverlapDepth=[86]*3, sideTracking='paired_markers')
    return policy(config)


class CloseObservationTest(unittest.TestCase):
    def test_legacy_reference_does_not_override_observed_tracking(self):
        p = table()
        p.anchor.pop('sideTracking')
        observed = observe_close(p, *images(), eligible=[CLOSE])
        self.assertEqual(observed['vote']['action'], CLOSE)
        self.assertEqual(observed['features']['sideTracking'], 'paired_markers')
        p.anchor['sideTracking'] = 'single_marker_wrist_contour'
        self.assertIn('reference_scene_mismatch', observe_close(p, *images(), eligible=[CLOSE])['blockers'])

    def test_same_images_keep_approach_vote_without_making_a_reference(self):
        pair = images()
        baseline = observe_close(table(), *pair, eligible=[CLOSE])
        self.assertTrue(baseline['referenceBound'])
        self.assertEqual(baseline['vote']['action'], CLOSE)
        self.assertEqual(baseline['blockers'], [])
        for cls in (SequenceApproachPolicy, VisualServo):
            p = approach(cls)
            original = p.predict(*pair, eligible=[])
            result = observe_close(p, *pair, eligible=[])
            self.assertEqual(result['vote'], original)
            self.assertEqual(result['vote']['reason'], 'preclose_ready')
            self.assertEqual(result['features'], baseline['features'])
            self.assertFalse(result['referenceBound'])
            self.assertEqual(result['blockers'], [])
            self.assertFalse(hasattr(p, 'anchor') or hasattr(p, 'grip_geometry'))
            self.assertEqual(p.predict(*pair, eligible=[]), original)

    def test_direct_edge_center_and_balance_have_separate_blockers(self):
        p = approach()
        for change, expected in [
                (dict(shift=5), ['center_offset']),
                (dict(shift=7), ['center_offset', 'contour_imbalance']),
                (dict(offset=-53), ['direct_edge_overlap', 'side_edge_clearance'])]:
            with self.subTest(change=change):
                result = observe_close(p, *images(**change), eligible=[])
                self.assertEqual(result['vote']['reason'], 'preclose_ready')
                self.assertEqual(result['blockers'], expected)
        p.goals[0]['point'][0] = -1
        result = observe_close(p, *images(), eligible=[])
        self.assertIn('approach_not_ready', result['blockers'])

    def test_table_uses_original_reference_and_candidate_menu(self):
        p = table()
        for rise, menu, expected in [(0, [], 'close_not_selected'), (3, [CLOSE], 'reference_unstable'),
                                     (8, [CLOSE], 'reference_scene_mismatch')]:
            with self.subTest(rise=rise, menu=menu):
                pair = images(rise=rise)
                result = observe_close(p, *pair, eligible=menu)
                self.assertEqual(result['vote'], p.predict(*pair, eligible=menu))
                self.assertEqual(result['vote']['action'], 'hold')
                self.assertIn(expected, result['blockers'])
                self.assertTrue(result['referenceBound'])

    def test_missing_or_inconsistent_measurement_keeps_original_vote(self):
        p, pair = approach(), images()
        original = p.predict(*pair, eligible=[])
        with patch('learning.table_grip._marked_jaw_projection', return_value=None):
            failed = observe_close(p, *pair, eligible=[])
        self.assertEqual(failed['vote'], original)
        self.assertIsNone(failed['features'])
        self.assertIn('direct_geometry_unavailable', failed['blockers'])
        with patch('learning.close_observation._ApproachObservation.observe',
                   return_value=dict(original['features'], nx=1)):
            changed = observe_close(p, *pair, eligible=[])
        self.assertIsNone(changed['features'])
        self.assertIn('observation_mismatch', changed['blockers'])

    def test_unavailable_image_or_unregistered_policy_cannot_pass(self):
        side, near = images()
        missing = observe_close(approach(), side, Image.new('RGB', near.size), eligible=[])
        self.assertIsNone(missing['features'])
        self.assertIn('observation_unavailable', missing['blockers'])
        wrong_view = approach()
        wrong_view.calibrated_view = 'other'
        for p in (wrong_view, policy(plan(OPEN, V2_CLOSE_PREFIX+'0'*24)), object()):
            result = observe_close(p, side, near, eligible=[CLOSE])
            self.assertIsNone(result['features'])
            self.assertIn('unsupported_policy', result['blockers'])

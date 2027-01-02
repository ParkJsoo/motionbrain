"""말단 검출창과 하단 여유 회복 전용 양안 판단."""
import unittest

import numpy as np

from learning.edge_clearance import EdgeClearancePolicy, UP, cleared, stable, tracked_depth
from learning.dual_view_policy import VisualControl, _VisualStep
from tests.test_dual_view_policy import pair
from tests.test_relative_response_policy import artifact
from tests.test_sequence_approach import scene


def edge_policy():
    model = artifact()
    model['centeringBandPx'] = 5.7
    model['closeGoals'][0]['profile'] = 'observed_deep'
    for label, delta in [(UP, [-4, -17, -1, -4, 0]), ('elbow/down', [8, 31, 2, 8, 0]),
                         ('wrist/down', [6, 30, 0, 12, 0]), ('wrist/up', [-5, -26, 0, -11, 0])]:
        model['responses'][label].update(delta=delta, progressChannels=[1, 3])
    policy = EdgeClearancePolicy(model, approach_evaluation='close_coordinates')
    policy.timings = {UP: dict(clearanceReviewMs=440)}
    return policy


def edge_scene():
    return dict(scene(sx=94, sy=-14, nx=5.6, ny=83, gap=130), sideTracking='paired_markers',
                nearBottomMargin=3, distalDepth=[12]*3, leftMargin=39, rightMargin=27, nearTop=58)


def withdrawn(f):
    return dict(f, sx=87, sy=-27, ny=77, nearBottomMargin=10, nearTop=52, distalDepth=[-2]*3)


class EdgeTest(unittest.TestCase):
    def test_tight_descent_does_not_mask_independently_selected_withdrawal(self):
        p, f = edge_policy(), edge_scene()
        p.timings['elbow/down'] = dict(nearReviewMs=400)
        self.assertLess(p.descent_side_room(f, 'elbow/down'), 0)
        self.assertEqual(p.decide(f, eligible=p.labels)['action'], UP)
        self.assertEqual(p.decide(f, eligible=['elbow/down'])['action'], 'hold')
        self.assertEqual(p.decide(f, eligible=p.labels, compare_goal_set=True)['action'], 'hold')

    def test_track_contour_and_reject_unrelated_clipped_or_ambiguous_components(self):
        rgb = np.full((240, 320, 3), 255, dtype=np.uint8)
        rgb[90:111, 200:239] = 20
        rgb[110:127, 216:235] = 20
        # 기둥의 x에 묶인 예전 창보다 오른쪽에 있는 턱.
        self.assertEqual(tracked_depth(rgb, (200, 100), 114), [12]*3)
        for tip in [(9, 100), (260, 100), (200, 59), (200, 200), (205, 100), (200, 103)]:
            self.assertIsNone(tracked_depth(rgb, tip, 114))
        for y, x, level in [(slice(55, 70), slice(210, 230), 20),
                            (slice(119, 127), slice(216, 235), 90),
                            (slice(122, 127), slice(233, 264), 20),
                            (slice(122, 142), slice(220, 230), 20)]:
            bad = rgb.copy()
            bad[y, x] = level
            self.assertIsNone(tracked_depth(bad, (200, 100), 114))

    def test_both_sides_of_center_boundary_use_demonstrated_slopes(self):
        p, f = edge_policy(), edge_scene()
        for nx in (5.52, 5.77, 6.35):
            vote = p.decide(dict(f, nx=nx), eligible=p.labels)
            self.assertEqual((vote['action'], vote['reason']), (UP, 'clear_before_descent'))
        self.assertEqual(p.decide(f, eligible=['elbow/down'])['action'], 'hold')
        p.responses['wrist/down']['delta'][0] = 10
        self.assertEqual(p.decide(f)['action'], 'hold')

    def test_incomplete_margin_and_geometry_fail_closed(self):
        p, f = edge_policy(), edge_scene()
        for change in (dict(sy=1), dict(nx=9), dict(nearBottomMargin=2), dict(nearBottomMargin=17),
                       dict(ny=44), dict(sx=30), dict(sideTracking='other'), dict(distalDepth=None),
                       dict(distalDepth=[11, 12, 14]), dict(distalDepth=[12, 19, 12]), dict(leftMargin=10)):
            self.assertEqual(p.decide(dict(f, **change))['action'], 'hold', change)

    def test_review_wakes_before_next_poll_and_late_first_pair_cannot_rescue(self):
        ack = 1.
        now = ack
        sample = pair(UP, .91, 1)
        control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
        step = object.__new__(_VisualStep)
        step.trace, step.timing = [], dict(earlyReviewMs=440)
        check = control.feedback(UP, .5, step.trace, sequence_v2=True, near_review_ms=440, edge_review=True)
        now = 1.43
        self.assertEqual(check(dict(commandId='test'), ack), 'continue')
        self.assertEqual(step.feedback_wakeup(), 1.44)
        sample = dict(pair(UP, 1.445, 2), activeCommandId='test', activeAcknowledgedAt=ack,
                      lastUnsafeHold=0., motionDecision='continue', modelAction=UP)
        now = 1.45
        self.assertEqual(check(dict(commandId='test'), ack), 'cancel')
        self.assertEqual(step.trace[-1]['reason'], 'clearance_observation_missing')

    def test_active_veto_braking_and_two_view_gain(self):
        p, a = edge_policy(), edge_scene()
        def motion(f):
            return p.decide(f, active_action=dict(label=UP, startFeatures=a))
        self.assertEqual(motion(a)['motionDecision'], 'continue')
        b = withdrawn(a)
        self.assertEqual(motion(b)['motionDecision'], 'planned_stop')
        for change in (dict(sx=97), dict(ny=86), dict(distalDepth=[15]*3),
                       dict(nearBottomMargin=0), dict(sideBox=[740, 640, 60, 180])):
            self.assertNotIn('motionDecision', motion(dict(a, **change)))
        self.assertTrue(cleared(a, b))
        self.assertTrue(stable(a, a))
        self.assertFalse(stable(a, dict(a, nearBottomMargin=6)))
        for change in (dict(sy=-14), dict(ny=83), dict(sx=94), dict(nearBottomMargin=5),
                       dict(distalDepth=None), dict(distalDepth=[10]*3)):
            self.assertFalse(cleared(a, dict(b, **change)))

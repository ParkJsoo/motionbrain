"""일반 시각 서보의 M4 하강 전·중·후 닫기 여유 검사."""
import unittest

from learning.visual_servo import DOWN, UP, VisualServo, reserves, transition_error
from tests import test_sequence_approach as sequence
from tests.test_relative_response_policy import artifact


near = sequence.VisualSequenceTest.near


class DescentRoomTest(unittest.TestCase):
    def setUp(self):
        data = artifact()
        data['closeGoals'].append(dict(profile='observed_deep', point=[.5, .28, -.02, .24], source='deep'))
        data['responses'][DOWN].update(delta=[-2, 12, 0, .92, -.5], progressChannels=[1])
        data['responses'][UP].update(delta=[-5, -26, .36, -11, .27], progressChannels=[1, 3])
        # 시연 방향과 반대로 오른쪽으로 4px 밀리는 하강. 측면 기울기 1/4, 중심 편차 0.75.
        a, b = near(13, 0, -1.5), near(17, 16, -2.25)
        data['descentResponses'] = [dict(source='step', before=[a, a], after=[b, b])]
        self.policy = VisualServo(data, approach_evaluation='close_coordinates')
        self.policy.timings = {DOWN: dict(visualServo=True)}
        self.assertEqual(self.policy.descent_limits, (.25, .75, 0))

    def test_no_descent_or_new_withdrawal_on_projected_edge_or_center_loss(self):
        for f in (near(18, 10, 0), near(17, 10, -3.51), near(17, 10, 3.51)):
            self.assertGreaterEqual(min(reserves(f, self.policy.descent_limits)), 0)
            vote = self.policy.decide(f, eligible=[UP, DOWN])
            self.assertEqual((vote['action'], vote['reason']), ('hold', 'descent_close_clearance_unverified'))
        for f in (near(17.5, 10, -3.5), near(-6, 10, 3.5)):
            self.assertEqual(self.policy.decide(f, eligible=[UP, DOWN])['action'], DOWN)
            self.assertEqual(self.policy.decide(f, eligible=[UP])['action'], 'hold')
        self.assertEqual(self.policy.decide(near(28, 10, -5), eligible=[UP, DOWN])['action'], UP)

    def test_active_projection_brakes_before_loss_and_unverified_context_never_passes(self):
        start = near(17.5, 10, -3.5)
        active = dict(label=DOWN, startFeatures=start, descentLimits=self.policy.descent_limits)
        self.assertEqual(self.policy.decide(start, active_action=active)['motionDecision'], 'continue')
        for f in (dict(start, nx=-3.6), dict(start, width=59, sideBox=[760, 640, 59, 180])):
            vote = self.policy.decide(f, active_action=active)
            self.assertEqual((vote['reason'], vote['motionDecision']), ('visual_brake', 'planned_stop'))
        for f in (dict(start, nx=-4.26), dict(start, width=61), dict(start, sx=28)):
            vote = self.policy.decide(f, active_action=active)
            self.assertEqual(vote['action'], 'hold')
            self.assertNotIn(vote.get('motionDecision'), ('continue', 'planned_stop'))
        tightened = dict(active, descentLimits=(.25, 1, 0))
        self.assertEqual(self.policy.decide(start, active_action=tightened)['reason'], 'visual_motion_context_changed')

    def test_settled_pair_uses_worst_drift_even_if_last_start_looks_safe(self):
        first, last = near(13, 0, -1), near(13, 0, -1.5)
        limits = self.policy.descent_limits
        prior = dict(label=DOWN, start=last, starts=[first, last], limits=limits)
        for offset, expected in ((-2.625, None), (-2.63, 'observed_drift_exceeds_clearance')):
            pair = [self.policy.decide(near(15, 11, nx), eligible=[DOWN]) for nx in (-2.5, offset)]
            self.assertEqual([v['action'] for v in pair], [DOWN, DOWN])
            self.assertEqual(transition_error(prior, pair, limits), expected)
        outside = dict(action='hold', features=near(16, 11, -4.26))
        self.assertEqual(transition_error(prior, [outside]*2, limits), 'observed_drift_exceeds_clearance')

    def test_old_off_center_servo_path_stops_before_first_shoulder_submission(self):
        run = sequence.VisualSequenceTest()
        path = [near(18, 0, -4.5), near(20, 11, -6), near(22, 22, -6.3)]
        self.assertEqual(run.servo_run(path, [217.7, 217, 216.3]), 'hold_or_uncommissioned')
        self.assertEqual(run.rows, [])

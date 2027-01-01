"""가상 학습의 입력 분리, 정지 관측 및 다음 행동 차단을 검증한다."""
import unittest

import numpy as np

from learning import pick_feedback as fb
from tests.test_pick_reach import example


SAMPLES = {'shoulder/down': [[-.8, -.6, -.35], [-1., -.6, -.9], [-1., -.6, -.8]],
           'wrist/up': [[2., .5, -4.], [3., 1., -7.]]}


class FeedbackTest(unittest.TestCase):
    def setUp(self):
        self.scene = example(chain=[[1500,600],[1500,270],[1130,420],[800,550]],
                             depth=-25, shoulder=214.98)

    def test_fit_excludes_last_from_development_and_bad_direction(self):
        a = fb.fit(SAMPLES)
        b = fb.fit(dict(SAMPLES, **{'shoulder/down': SAMPLES['shoulder/down'][:2]}))
        self.assertEqual(a['shoulder/down']['developmentSlope'], b['shoulder/down']['allSlope'])
        self.assertIsNone(a['wrist/up']['developmentError'])
        for bad in [[-1, 0, np.nan], [1, 1, 1], [0, 0, 0]]:
            with self.assertRaises(ValueError):
                fb.fit(dict(SAMPLES, **{'shoulder/down': [bad]*2}))

    def test_no_future_input_and_vote_boundaries(self):
        obs = np.zeros((1, 6))
        policy = np.zeros((1, 6), dtype=int), np.array([[0, 5, 0]])
        self.assertEqual(fb.decide(policy, obs)[0], fb.DOWN)
        self.assertEqual(fb.decide(policy, obs+100)[0], fb.STILL)
        policy[1][0, 2] = 5
        self.assertEqual(fb.decide(policy, obs)[0], fb.STILL)
        with self.assertRaises(ValueError):
            fb.decide(policy, obs+np.nan)

    def test_reobserve_and_halt(self):
        p, delta = fb.environment(self.scene, 0, 7, SAMPLES)
        plan = [fb.DOWN] * fb.STEPS
        for flag in [dict(stall=0), dict(servo=True)]:
            q, actions, failed, blocked = fb.episode(None, p, delta, fixed=plan, **flag)
            self.assertTrue((failed | blocked).all())
            self.assertFalse(actions[1:].any() or q.any())
            self.assertEqual(actions[0].any(), 'stall' in flag)
        p, delta = fb.environment(example(), 0, 7, SAMPLES)
        self.assertFalse(fb.episode(None, p, delta, fixed=plan)[1].any())

    def test_progression_and_independent_draws(self):
        p, delta = fb.environment(self.scene, 0, 100, SAMPLES)
        other, later = fb.environment(self.scene, 0, 101, SAMPLES)
        self.assertFalse(np.array_equal(delta, later))
        self.assertTrue(np.all(delta[fb.DOWN, :, 1] < 0))
        self.assertTrue(np.all(delta[fb.UP, :, 3] > 0))
        x, labels = fb.examples(p, delta)
        self.assertEqual(x.shape, (len(labels), 6))
        self.assertTrue(set(labels) <= {fb.UP, fb.DOWN, fb.STILL})
        self.assertIn(fb.DOWN, labels)
        self.assertIn(fb.UP, labels)
        q, action, _, _ = fb.episode(None, other, later, fixed=[fb.DOWN]*fb.STEPS, stall=2)
        self.assertTrue(action[:2].any())
        self.assertFalse(action[3:].any())
        np.testing.assert_array_equal(q[2], q[-1])

    def test_last_step_crossing_servo_limit_is_blocked_even_at_goal(self):
        scene = example(shoulder=215.45, depth=64)
        p, delta = fb.environment(scene, 0, 7, SAMPLES)
        q, actions, _, blocked = fb.episode(None, p, delta, fixed=[fb.DOWN]*fb.STEPS, servo=True)
        self.assertTrue(blocked.any() and not blocked.all())
        np.testing.assert_array_equal(blocked, scene.shoulder + q[1, :, 1] < fb.SERVO_MIN)
        self.assertFalse(actions[1:, blocked].any())

    def test_teacher_rejects_steps_without_progress(self):
        scene = example(chain=[[1500,600],[1500,270],[820,420],[800,550]],
                        depth=-25, shoulder=214.98)
        p, delta = fb.environment(scene, 0, 7, SAMPLES)
        observations, actions = fb.examples(p, delta)
        self.assertGreater(len(observations), 0)
        self.assertNotIn(fb.UP, actions)
        with self.assertRaisesRegex(ValueError, 'no_valid_training_cells'):
            fb.train(example(near=[2,-50,130,12,12,50]), SAMPLES, 7)

"""실행기와 연결되지 않는 양안 투영 탐색과 두 엔진의 공통 입력 계약."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from learning import pick_reach as pick
from learning.gazebo_parallel_arm import _replay


def example(**changes):
    data = dict(chain=[[1500, 600], [1500, 270], [1130, 420], [800, 650]],
                box=[750, 600, 60, 190], depth=75, near=[2, 28, 130, 30, 26, 50],
                shoulder=215)
    return pick.Scene(**dict(data, **changes))


class PickReachTest(unittest.TestCase):
    def test_bad_observations(self):
        for kw in [dict(chain=[[0, 0]]*4), dict(near=[0]*5), dict(depth=100),
                   dict(shoulder=float('nan')), dict(box=[750, 600, -1, 190])]:
            with self.assertRaises(ValueError):
                example(**kw)

    def test_zero_pose_and_displacement(self):
        p = pick.Projection(example(), 0, 37, 100)
        q = np.zeros((2, 100, 4))
        end, rejected, miss = p.score(q)
        np.testing.assert_allclose(end[:, :4], np.tile([20, 50, 2, 28], (100, 1)))
        self.assertFalse(rejected.any() or miss.any())
        q[1, :, 2] = 3.
        self.assertTrue(np.all(p.project(q)[1][1] < 50))
        other = pick.Projection(example(), 1, 37, 100)
        np.testing.assert_allclose(p.project(q)[0]-other.project(q)[0], 60)
        self.assertTrue(np.all(other.score(q)[2] > 0))

    def test_clipped_shift_and_non_driven_joint_noise(self):
        scene = example(chain=[[1500, 600], [1500, 270], [1600, 420], [1919, 650]],
                        box=[1860, 600, 60, 190], near=[2, 55, 130, 30, 26, 50])
        q = np.zeros((2, 100, 4))
        self.assertTrue(pick.Projection(scene, .5, 37, 100).score(q)[1].all())
        p = pick.Projection(example(shoulder=219.46), 0., 37, 100)
        q[1, :, 1] = 1e-9
        self.assertFalse(p.score(q)[1].any())
        q[1, :, 1] = .01
        self.assertTrue(p.score(q)[1].all())

    def test_weak_replay_only_reduces_elbow_up(self):
        plans = np.zeros((len(pick.CASES), pick.STEPS), dtype=int)
        plans[:, :3] = [3, 7, 4]
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(pick, 'mujoco_replay', side_effect=lambda d: np.cumsum(d, axis=1)) as replay:
                result = pick.evaluate('mujoco', Path(folder), example(), plans, 2)
            normal, weak = np.split(replay.call_args.args[0], 2)
            np.testing.assert_allclose(weak[:, 0]*7, normal[:, 0])
            np.testing.assert_array_equal(weak[:, 1:], normal[:, 1:])
            self.assertEqual(len(result['cases']), len(pick.CASES))

    def test_return_to_goal_cannot_erase_invalid_path(self):
        p = pick.Projection(example(), 0, 31, 100)
        for axis, displacement in [(0, .4), (1, 6), (2, 16), (3, -31)]:
            q = np.zeros((3, 100, 4))
            q[1, :, axis] = displacement
            _, rejected, miss = p.score(q)
            self.assertFalse(miss.any())
            self.assertTrue(rejected.all())
        q[1] = 0
        q[1, :, 0] = 1e-9
        self.assertFalse(p.score(q)[1].any())

    def test_search_separates_scenes_and_honors_menu(self):
        p = pick.Projection(example(), 0, 17, 2)
        other = pick.Projection(example(), 0, 18, 100)
        self.assertFalse(np.array_equal(p.gain, other.gain[:2]))
        for name, _, menu in pick.CASES:
            with self.subTest(menu=menu):
                plan = pick.search(p, menu, 41, robust=name.endswith('_robust'))
                self.assertTrue(set(plan) <= set(menu))
                self.assertTrue(np.all(plan == 0))
                self.assertEqual(pick.integrate(plan, other).shape, (pick.STEPS+1, 100, 4))

    def test_gazebo_restarts_each_batch_and_carries_measured_position(self):
        requests = np.zeros((2, 2, 100, 4))
        requests[0, 0, :, 3] = 2.
        requests[1, 0, :, 0] = -.4
        seq = _replay(requests)
        start, axes, delta = next(seq)
        self.assertTrue((start == 0).all() and (axes == 3).all() and (delta == 2).all())
        measured = start.copy()
        measured[:, 3] = 1.999
        np.testing.assert_array_equal(seq.send(measured)[0], measured)
        start, axes, delta = seq.send(measured)
        self.assertTrue((start == 0).all() and (axes == 0).all() and (delta == -.4).all())

    def test_corrupt_engine_result_is_not_scored(self):
        with tempfile.TemporaryDirectory() as folder:
            plans = np.zeros((len(pick.CASES), pick.STEPS), dtype=int)
            for value in [np.nan, .025]:
                with patch.object(pick, 'mujoco_replay', side_effect=lambda d: np.full_like(d, value)):
                    with self.assertRaises(ValueError):
                        pick.evaluate('mujoco', Path(folder), example(), plans, 2)
            self.assertFalse(list(Path(folder).iterdir()))

    def test_reversal_weakens_only_the_upward_leg(self):
        p = pick.Projection(example(), 0, 17, 100)
        path = pick.integrate(np.array([3, 7]), p)
        nominal = path[-1, :, 2]
        weak = pick.weak_up(np.diff(path, axis=0)).sum(0)
        np.testing.assert_allclose(nominal, 0)
        np.testing.assert_allclose(weak[:, 2], -3*p.gain[:, 2]*6/7)

    def test_preclose_is_separate_from_shoulder_band(self):
        plans = np.zeros((len(pick.CASES), pick.STEPS), dtype=int)
        with tempfile.TemporaryDirectory() as folder:
            with patch.object(pick, 'mujoco_replay', side_effect=lambda d: np.cumsum(d, axis=1)):
                result = pick.evaluate('mujoco', Path(folder), example(shoulder=205), plans, 2)
            for case in result['cases'].values():
                self.assertEqual(case['precloseInServoBand'], 0)
            self.assertEqual(result['cases']['current_robust']['bothResponses'], 100)

    def test_servo_limits_ignore_only_numeric_noise(self):
        plans = np.zeros((len(pick.CASES), pick.STEPS), dtype=int)
        for angle, sign in [(214.5, -1), (218.5, 1)]:
            def measure(d):
                measured = np.zeros_like(d)
                measured[:, 0, :50, 1] = sign * 1e-9
                measured[:, 0, 50:, 1] = sign * .01
                return measured
            with tempfile.TemporaryDirectory() as folder:
                with patch.object(pick, 'mujoco_replay', side_effect=measure):
                    r = pick.evaluate('mujoco', Path(folder), example(shoulder=angle), plans, 2)
                self.assertEqual(r['cases']['current_robust']['precloseInServoBand'], 50)

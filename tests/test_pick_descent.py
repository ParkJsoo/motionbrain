import unittest
from unittest.mock import patch

import numpy as np

from tests.test_pick_reach import example
from tests.test_pick_transfer import SAMPLES, clear

try:
    from learning import pick_descent as d
except ModuleNotFoundError as exc:
    if exc.name != 'mujoco':
        raise
    d = None


@unittest.skipIf(d is None, 'MuJoCo required')
class DescentTest(unittest.TestCase):
    def setUp(self):
        self.scene = example(chain=[[1564,593],[1587,257],[1211,412],[891,645.5]],
                             box=[885,650,65,196], shoulder=214.98, depth=22,
                             near=[3.67,7.67,130,41,31,59])
        self.samples = {**SAMPLES, 'wrist/down': [[-3.033,.52,6.35]]}
        self.p = d.Descent(self.scene, self.samples, 5, 5.709)

    def test_direction_and_distinct_camera_responses(self):
        for bad in [[], [[3,0,1]], [[-2,0,np.nan]]]:
            with self.assertRaises(ValueError):
                d.Descent(self.scene, {**self.samples, 'wrist/down': bad}, 5, 5.709)
        q = self.p.steps[d.LOWER_WRIST]+self.p.steps[d.LIFT_WRIST]
        obs, _, _ = self.p.state(q)
        np.testing.assert_allclose(obs[:, 2:4], q[:, 4:]+self.scene.near[:2])
        self.assertFalse(q[:, :3].any())
        # 집게 영상 변화량(px)을 관절 한도(°)로 해석하지 않는다.
        q[:, 5] = 31
        self.assertFalse(self.p.state(q)[1].any())
        q[:, 3] = -31
        self.assertTrue(self.p.state(q)[1].all())

    def test_comparison_and_progress(self):
        policy = d.train(self.p, clear)
        for a in [d.LOWER, d.LOWER_WRIST]:
            row = d.compare(self.p, policy, clear, a)
            self.assertTrue(all(r[0] == a for r in row['actions']))
            self.assertEqual(sum(row['counts'].values()), 100)
            row = d.compare(self.p, policy, clear, a, stall=True)
            self.assertEqual(row['counts'], {'short': 100})
            self.assertEqual(row['later'], 0)

    def test_center_and_contact_rejections(self):
        def hit(*args):
            return ('optical_hold',)*4+('approach_table',)
        policy = d.train(self.p, hit)
        self.assertFalse(policy[1][:, [d.LOWER, d.LIFT_WRIST, d.LOWER_WRIST]].any())
        self.assertEqual(d.compare(self.p, policy, hit, d.LOWER_WRIST)['counts'],
                         {'approach_rejected': 100})
        self.p.band = 4.
        self.assertEqual(d.compare(self.p, policy, clear, d.LOWER_WRIST)['counts'],
                         {'outside': 100})

    def test_no_pass_or_advance_from_terminal_without_vote(self):
        with patch.object(d, 'decide', return_value=np.full(100, d.CHECK)):
            self.assertEqual(d.compare(self.p, None, clear)['counts'], {'hold': 100})
        p = d.Descent(example(), self.samples, 5, 5.709)
        with patch.object(d, 'decide', return_value=np.full(100, d.LOWER)):
            self.assertEqual(d.compare(p, None, clear, d.LOWER_WRIST)['counts'], {'hold': 100})

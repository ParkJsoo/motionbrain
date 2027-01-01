import unittest
from unittest.mock import Mock

import numpy as np

from tests.test_pick_reach import example
from tests.test_pick_transfer import SAMPLES, clear

try:
    from learning import pick_detour as d
except ModuleNotFoundError as exc:
    if exc.name != 'mujoco':
        raise
    d = None


@unittest.skipIf(d is None, 'MuJoCo required')
class DetourTests(unittest.TestCase):
    def population(self, *, y=657, nx=3.39):
        scene = example(chain=[[1564, 593], [1587, 257], [1211, 412], [902, y]],
                        box=[885, 650, 65, 197], shoulder=214.98, depth=y-622,
                        near=[nx, 11.25, 130, 39, 30, 53])
        samples = {**SAMPLES, 'wrist/down': [[-2.50, .18, 4.60]]}
        return d.Detour(scene, samples, 20270129, 5.709)

    def test_pitch_is_unchanged_and_starts_without_early_alignment(self):
        p = self.population()
        for label in d.PITCH:
            step = p.increment(label)
            np.testing.assert_allclose(p.project(step), d.Descent.project(p, step))
        r = d.audit(p, clear, d.ROUTES['elbow_first'])
        self.assertEqual(r['trace'][0]['aligned'], 0)
        self.assertEqual(r['trace'][1]['aligned'], 100)
        self.assertTrue(0 < r['trace'][1]['optical'] < 100)
        self.assertEqual(r['trace'][2]['reached'], 100-r['trace'][1]['optical'])
        self.assertFalse(r['controlEligible'])

    def test_overlapping_sweep_cannot_return(self):
        query = Mock(side_effect=clear)
        for name in ('left_right', 'right_left'):
            r = d.audit(self.population(), query, d.ROUTES[name])
            self.assertEqual(r['counts'], {'sweep_blocked': 100})
            self.assertEqual(r['entered'], 0)
            self.assertEqual(len(r['trace']), 2)
        self.assertTrue(query.called)
        self.assertTrue(all(call.args[1] == call.args[2] for call in query.call_args_list))

    def test_invalid_start_cannot_count_as_optical(self):
        from learning.pick_transfer import contact_oracle
        scene = example(chain=[[1500, 600], [1500, 270], [900, 780], [800, 650]])
        p = d.Detour(scene, {**SAMPLES, 'wrist/down': [[-2.50, .18, 4.60]]}, 20270129, 5.709)
        r = d.audit(p, contact_oracle(scene), d.ROUTES['elbow_first'])
        self.assertEqual(r['counts'], {'contact_or_limit': 100})
        self.assertEqual(r['entered'], 0)
        self.assertEqual(r['trace'][0]['optical'], 0)

    def test_opposite_legs_retain_gain_and_are_not_collapsed(self):
        p = self.population(y=600, nx=0)
        a, b = p.increment('left'), p.increment('right_long')
        self.assertTrue((p.project(a)[2] > 0).all())
        self.assertTrue((p.project(a+b)[2] < 0).all())
        self.assertTrue((p.project(a)[2] > p.band).all())
        r = d.audit(p, clear, ('left', 'right_long'))
        self.assertEqual(r['trace'][2]['reached'], 100)
        self.assertEqual(r['entered'], 0)
        r = d.audit(p, clear, ('left', 'left'))
        self.assertEqual(r['counts'], {'yaw_limit': 100})

    def test_stop_on_contact_stall_or_invalid_start(self):
        p = self.population()
        route = d.ROUTES['wrist_reverse']
        def contact(shift, start, end, closing):
            self.assertFalse(closing)
            if start == end:
                return clear(shift, start, end, closing)
            return ('optical_hold',)*4+('approach_table',)
        self.assertEqual(d.audit(p, contact, route)['counts'], {'contact_or_limit': 100})
        p.steps[d.LIFT_WRIST] = 0
        self.assertEqual(d.audit(p, clear, route)['counts'], {'short': 100})
        self.assertEqual(d.audit(self.population(nx=7), clear, route)['counts'], {'invalid_start': 100})

    def test_unknown_steps_rejected_even_after_an_early_stop(self):
        for route in ([], ('right', 'close'), ('left', '20deg')):
            with self.assertRaisesRegex(ValueError, 'unsupported_detour'):
                d.audit(self.population(), clear, route)

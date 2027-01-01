import unittest
from unittest.mock import Mock

import numpy as np

from tests.test_pick_reach import example
from tests.test_pick_transfer import SAMPLES, clear

try:
    from learning import pick_visibility as v
except ModuleNotFoundError as exc:
    if exc.name != 'mujoco':
        raise
    v = None


@unittest.skipIf(v is None, 'MuJoCo required')
class VisibilityTest(unittest.TestCase):
    def setUp(self):
        self.samples = {**SAMPLES, 'wrist/down': [[-2.5, .18, 4.6]],
                        'shoulder/down': [[-.62, -.6, -.5]]}
        self.scene = example(shoulder=214.98)
        self.policy = Mock()
        self.policy.decide.return_value = dict(reason='preclose_ready')
        self.mask = np.zeros((135, 60), bool)
        self.mask[58, 58:] = True
        self.mark = [828, 657]
        pair = v.witness([self.mask]*3, self.scene.box, self.mark)
        self.trace = np.array([pair, pair+[-4, 8], pair+[-8, 20]])
        self.near = [[30, 36], [20, 28], [6, 18]]
        self.anchor = dict(bothVisible=True, sideTracking='paired_markers',
                           objectWidth=50, objectHeight=100, contourDistances=[31, 31])

    def audit(self, route=(), query=clear, shift=10, delta=None, **options):
        if delta is None:
            delta = np.zeros((100, 2))
        p = v.Visibility(self.scene, self.samples, 17, shift_px=shift, near_delta=delta)
        return p.audit(route, query, self.policy, self.mark, self.trace, self.anchor, self.near, **options)

    def test_requires_two_real_columns_at_each_threshold(self):
        np.testing.assert_array_equal(self.trace[0, 0], [[-20, 2], [-18, 2]])
        for m in [self.mask[:, ::2], np.roll(self.mask, 5, 0), self.mask & False]:
            with self.assertRaises(ValueError):
                v.witness([self.mask, self.mask, m], self.scene.box, self.mark)
        self.trace[1, 1, 1, 0] += 1
        with self.assertRaisesRegex(ValueError, 'invalid_visibility'):
            self.audit()

    def test_visible_at_open_must_last_through_closing(self):
        r = self.audit()
        self.assertEqual(r['lanes'], list(range(100)))
        self.assertEqual(self.policy.decide.call_args.args[0]['objectWidth'], 50)
        self.assertFalse(r['controlEligible'] or r['trainingEligible'])
        self.trace[1, 2, :, 0] += 13
        self.assertEqual(self.audit()['joint'], 0)
        self.assertEqual(self.audit(margin=0)['joint'], 100)
        self.trace[1, 2, :, 1] += 5
        self.assertEqual(self.audit(margin=0)['joint'], 0)

    def test_rear_alignment_cannot_substitute_for_front(self):
        query = Mock(side_effect=clear)
        r = self.audit(shift=0, query=query)
        self.assertEqual((r['optical'], r['visible'], r['joint']), (100, 0, 0))
        self.assertTrue(all(not call.args[-1] for call in query.call_args_list))
        self.assertEqual(self.audit(shift=2)['joint'], 100)
        self.assertEqual(self.audit(shift=1.99)['joint'], 0)
        self.policy.decide.return_value = dict(reason='outside_demonstrated_visual_extent')
        self.assertEqual(self.audit()['joint'], 0)

    def test_shift_coupled_to_near_view_and_all_contact_offsets(self):
        with self.assertRaisesRegex(ValueError, 'placement'):
            v.Visibility(self.scene, self.samples, 17, shift_px=10)
        delta = np.zeros((100, 2))
        delta[:10, 0] = 3
        delta[10:20, 1] = -21
        self.assertEqual(self.audit(delta=delta)['lanes'], list(range(20, 100)))

        def partial(shift, start, end, closing):
            self.assertEqual(shift, 10/60)
            return (*clear(shift, start, end, closing)[:-1], 'close_miss' if closing else 'optical_hold')
        r = self.audit(query=partial)
        self.assertEqual((r['joint'], r['bilateral']), (100, 0))

    def test_early_brake_and_bad_measurements(self):
        self.near[1][0] = 6
        self.anchor['contourDistances'] = [28, 31]
        self.assertEqual(self.audit()['joint'], 0)
        self.near[1][0] = 4
        with self.assertRaisesRegex(ValueError, 'history'):
            self.audit()

    def test_real_crop_clipping_and_unverified_near_history(self):
        self.trace[2, ..., 1] += 61
        self.assertEqual(self.audit()['visible'], 0)
        self.trace[2, ..., 1] -= 61
        self.scene = example(box=[1820, 600, 60, 190],
                             chain=[*self.scene.chain[:-1], [1870, 650]])
        self.mark[0] += 1070
        self.assertEqual(self.audit()['path'], 0)
        self.near[1][0] = 36
        with self.assertRaisesRegex(ValueError, 'history'):
            self.audit()
        self.near[1][0] = 20
        self.anchor['sideTracking'] = 'unverified'
        with self.assertRaisesRegex(ValueError, 'history'):
            self.audit()
        self.anchor['sideTracking'] = 'paired_markers'
        self.anchor['bothVisible'] = False
        with self.assertRaisesRegex(ValueError, 'history'):
            self.audit()

    def test_forbidden_shoulder_and_intermediate_contact(self):
        self.assertEqual(self.audit([v.SHOULDER])['path'], 0)
        with self.assertRaisesRegex(ValueError, 'route'):
            self.audit([v.SHOULDER, 'left'])
        with self.assertRaisesRegex(ValueError, 'shoulder_sample'):
            v.Visibility(self.scene, {**self.samples, v.SHOULDER: [[1, 0, 0]]}, 17)

        def hit(shift, start, end, closing):
            self.assertFalse(closing)
            if start != end:
                self.assertEqual(start, (0.,)*4)
                return ('approach_table',)*5
            return clear(shift, start, end, closing)
        self.assertEqual(self.audit(['wrist/up', 'wrist/down'], query=hit)['path'], 0)

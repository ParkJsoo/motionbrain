"""검증 범위 내 가상 전이와 실패 후 정지를 확인한다."""
import unittest
from unittest.mock import patch

import numpy as np

from tests.test_pick_reach import example

try:
    from learning import pick_transfer as tr
except ModuleNotFoundError as exc:
    if exc.name != 'mujoco':
        raise
    tr = None


SAMPLES = {'elbow/down': [[-2.96, -1.42, 12.34], [-2.42, 1.35, 11.48]],
           'wrist/up': [[3.08, .75, -7.16], [2.04, 1.31, -4.88]]}


def clear(shift, start, end, closing):
    return ('close_bilateral' if closing else 'optical_hold',)*len(tr.OFFSETS)


@unittest.skipIf(tr is None, 'MuJoCo required')
class TransferTest(unittest.TestCase):
    def setUp(self):
        self.scene = example(chain=[[1564,593],[1587,257],[1211,412],[880,629.5]],
                             box=[757,648,62,197], shoulder=214.98, depth=7,
                             near=[4,81,130,38,30,7])

    def test_limits_and_axes(self):
        for angle in (214.49, 218.51):
            with self.assertRaisesRegex(ValueError, 'outside_shoulder_band'):
                tr.worlds(example(shoulder=angle), SAMPLES, 0, 1)
        for invalid in ([2, 0, 1], [-1, 0, np.nan], [-.2, 1, 1]):
            with self.assertRaisesRegex(ValueError, 'invalid_response'):
                tr.worlds(self.scene, {**SAMPLES, 'elbow/down': [invalid]*2}, 2, 3)
        _, steps = tr.worlds(self.scene, SAMPLES, 2, 1)
        self.assertFalse(steps[:, :, :2].any())
        self.assertTrue(np.all(steps[tr.LOWER, :, 2] < 0))
        self.assertTrue(np.all(steps[tr.LIFT_WRIST, :, 3] > 0))

    def test_any_failed_offset_removes_teacher_path(self):
        _, labels = tr.votes(self.scene, SAMPLES, 13, clear)
        self.assertGreater(labels[:, tr.CHECK].sum(), 0)
        for fail in (True, False):
            def collision(shift, start, end, closing):
                statuses = clear(shift, start, end, closing)
                if closing == fail:
                    return (*statuses[:-1], 'close_miss' if closing else 'approach_table')
                return statuses
            _, labels = tr.votes(self.scene, SAMPLES, 13, collision)
            self.assertFalse(labels[:, [tr.LOWER, tr.LIFT_WRIST]].any())
            if fail:
                self.assertFalse(labels[:, tr.CHECK].any())

    def test_failure_prevents_next_action(self):
        def hit(*args):
            return ('approach_table',)*len(tr.OFFSETS)
        for stall, query in [(True, clear), (False, hit)]:
            row = tr.replay(self.scene, SAMPLES, 2., 14, None, query, stall=stall)
            self.assertEqual(row['acted'], 100)
            self.assertEqual(row['later'], 0)
            self.assertEqual(row["approachRejected"], 0 if stall else 100)
            self.assertEqual(row['checked'], 0)

    def test_no_close_without_optical_pass(self):
        with patch.object(tr, 'decide', return_value=np.full(100, tr.CHECK)):
            row = tr.replay(self.scene, SAMPLES, 0., 14, (), clear)
        self.assertEqual(row['checked'], 0)

    def test_resampled_response_and_unknown_cells(self):
        policy = tr.votes(self.scene, SAMPLES, 15, clear)
        row = tr.replay(self.scene, SAMPLES, 2., 16, policy, clear, resample=True)
        self.assertGreater(row['robust'], 0)
        self.assertEqual(row['checked'], row['robust'])
        self.assertEqual(tr.replay(self.scene, SAMPLES, 0., 16, policy, clear)['acted'], 0)

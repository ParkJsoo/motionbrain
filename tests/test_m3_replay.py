import json
from pathlib import Path
import tempfile
import unittest

try:
    import numpy as np
    from learning import parallel_arm as arm
    from learning.m3_replay import Replay
except ModuleNotFoundError as exc:
    if exc.name != 'numpy':
        raise
    np = None


@unittest.skipIf(np is None, 'numpy required')
class ReplayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.path = self.root / 'motion.json'
        windows = self.root / 'windows.json'
        windows.write_text(json.dumps(dict(fit={'a': [[0]*5]}, evaluation={'b': [[0]*5]},
                                           offsets_s={'b': [[0., .1, .2, .3, .4]]})))
        self.args = dict(mode='evaluate', rounds=1, seed=77, stress='combined',
                         observer='filtered', timing='settled', windows=windows,
                         motion_replay=self.path, output=self.root / 'result',
                         policy=self.root / 'policy.json')
        self.rows = []
        for duration in (350, 450):
            for direction in ('down', 'up'):
                track = dict(along=1., arc=1., cross=0., jitter=0.)
                motion = dict(lk=track, corr=track, ends=[[400, 200], [300, 200]], tip_x=200)
                self.rows.append(dict(direction=direction, duration_ms=duration,
                                      percent=60, response='small', motion=motion))

    def run_loop(self, action=5):
        self.path.write_text(json.dumps(self.rows))
        q = np.zeros(arm.SHAPE)
        q[:, :, action] = 1.
        policy = self.args['policy']
        policy.write_text(json.dumps(dict(schema=arm.SCHEMA, actions=arm.ACTIONS,
                                          values=q.tolist())))
        frozen = policy.read_bytes()
        loop = arm.experiment(engine='test', **self.args)
        angles, axis, delta = next(loop)
        while True:
            measured = angles.copy()
            measured[np.arange(arm.COUNT), axis] += delta
            try:
                angles, axis, delta = loop.send(measured)
            except StopIteration as result:
                metrics = result.value
                break
        self.assertEqual(frozen, policy.read_bytes())
        with np.load(self.args['output'] / 'episodes.npz') as data:
            trace = data['trace']
            columns = data['columns'].tolist()
        active = trace[trace[:, :, columns.index('active')] == 1]
        self.assertEqual(len(active), metrics['transitions'])
        self.assertEqual(metrics['episodes'], 1200)
        if action == 5:
            self.assertTrue((active[:, columns.index('sample')] == 1).all())
        self.assertAlmostEqual(metrics['mean_wait_s'], .4 * len(active) / 1200)
        duration = arm.SETTLE[active[:, columns.index('action')].astype(int)] + .4
        self.assertAlmostEqual(metrics['mean_elapsed_s'], duration.sum() / 1200)
        return metrics['comparison'], {k: active[:, i] for i, k in enumerate(columns)}

    def test_paired_replay_and_response_scale(self):
        groups, t = self.run_loop()
        for group in groups.values():
            self.assertEqual(group['wrist']['flag'], 100)
            self.assertEqual(group['wrist']['small_stop'], 100)
            self.assertEqual(group['radius']['small_stop'], 0)
            self.assertEqual(group['radius'], group['tip'])
        self.assertTrue((t['step'][t['verdict'] == 1] == 0).all())
        self.assertTrue((t['done'][t['verdict'] == 1] == 1).all())
        first = t['step'] == 0
        shifts = (t['next3'] - t['m3'])[first].reshape(4, 3, 100)
        np.testing.assert_allclose(shifts[:, 1] * 4, shifts[:, 2])
        np.testing.assert_allclose(shifts[0], shifts[3])

    def test_absent_motion_and_hold_block_next_action(self):
        for row in self.rows:
            row.update(response='unconfirmed', motion=dict(lk=None, corr=None))
        groups, t = self.run_loop()
        for group in groups.values():
            self.assertEqual(group['shadow']['later'], 100)
            for gate in ('wrist', 'radius', 'tip'):
                self.assertEqual(group[gate]['hold'], 100)
                self.assertEqual(group[gate]['later'], 0)
        np.testing.assert_array_equal(t['m3'], t['next3'])
        self.assertEqual(len(t['step']), 300 * (arm.HORIZON + 3))

    def test_no_reversal_after_zero_motion(self):
        # 450ms 하강 무응답 직후 첫 실제 하강은 같은 방향 반복 보정을 받으면 안 된다.
        self.rows[2]['response'] = 'normal'
        self.rows.append(dict(self.rows[2], response='unconfirmed'))
        _, t = self.run_loop(action=6)
        first = (t['episode'] == 0) & (t['step'] == 0)
        second = (t['episode'] == 0) & (t['step'] == 1)
        previous = t['kind'][first][t['lane'][second].astype(int)]
        after_miss = (previous == 0) & (t['kind'][second] == 2)
        repeated = (previous == 2) & (t['kind'][second] == 2)
        self.assertTrue(after_miss.any() and repeated.any())
        np.testing.assert_array_equal(t['reversal_delta'][second][after_miss], 0.)
        self.assertTrue((t['reversal_delta'][second][repeated] > 0).all())

    def test_action_matching_and_bad_inputs(self):
        self.path.write_text(json.dumps(self.rows))
        replay = Replay.load(self.path)
        ids, kind = replay.sample(np.arange(8), np.zeros(8))
        self.assertEqual(ids.tolist(), [-1]*4 + [0, 1, 2, 3])
        self.assertEqual(kind.tolist(), [-1]*4 + [1]*4)
        self.assertEqual(replay.verdict(ids, 1).tolist(), [0]*4 + [1]*4)
        for changes in (dict(mode='train', policy=None), dict(timing='rolling'),
                        dict(observer='window'), dict(rounds=499)):
            with self.assertRaises(ValueError):
                next(arm.experiment(engine='test', **(self.args | changes)))
        for rows in (self.rows[:-1], [dict(self.rows[0], percent=70)] + self.rows,
                     [dict(self.rows[0], motion={})] + self.rows):
            self.path.write_text(json.dumps(rows))
            with self.assertRaises(ValueError):
                next(arm.experiment(engine='test', **self.args))
        self.assertFalse(self.args['output'].exists())

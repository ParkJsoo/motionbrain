import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

try:
    import numpy as np
    from learning import parallel_arm as arm
    from learning.arm_windows import Windows, estimate
    from learning.gazebo_parallel_arm import world_xml
except ModuleNotFoundError as exc:
    if exc.name != 'numpy':
        raise
    np = None

try:
    import mujoco
except ModuleNotFoundError:
    mujoco = None


def ideal(mode, output, rounds=1, policy=None, **kwargs):
    loop = arm.experiment(mode, output, rounds, 42, policy, engine='test', **kwargs)
    request = next(loop)
    while True:
        start, axes, change = request
        measured = start.copy()
        measured[np.arange(arm.COUNT), axes] += change
        try:
            request = loop.send(measured)
        except StopIteration as finished:
            return finished.value


@unittest.skipIf(np is None, 'numpy required')
class ParallelTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name)

    def test_independent_lanes_and_split(self):
        start, goal, gain = arm.scenarios(42, 0, True)
        self.assertTrue((np.abs(start - goal) > arm.TOL).all())
        for values, held in zip((start, goal, gain), arm.scenarios(42, 0, False)):
            self.assertEqual(len(np.unique(values, axis=0)), 100)
            self.assertFalse(np.array_equal(values, held))
        actions = np.arange(100) % len(arm.ACTIONS)
        before = arm.displacement(start, actions, gain)
        gain[1] *= .5
        after = arm.displacement(start, actions, gain)
        self.assertGreater(before[1], after[1])
        np.testing.assert_array_equal(before[2:], after[2:])
        self.assertTrue((before[actions == 0] == 0).all())

    def test_shared_table_averages_duplicates_without_terminal_bootstrap(self):
        q = np.ones(arm.SHAPE)
        s = np.zeros((2, 2))
        arm.update(q, s, s, np.array([3, 3]), np.array([1., 5.]), s,
                   np.array([True, False]), 1.)
        self.assertAlmostEqual(q[8, 6, 3], (1 + 5 + .93) / 2)
        self.assertEqual(np.count_nonzero(q != 1), 1)

    def test_failed_feedback_cannot_publish_success(self):
        for i, bad in enumerate((np.zeros((99, 4)), np.full((100, 4), np.nan), np.zeros((100, 4)))):
            dest = self.base / str(i)
            loop = arm.experiment('train', dest, 1, 0, engine='test')
            next(loop)
            with self.assertRaises(ValueError):
                loop.send(bad)
            self.assertFalse(list(dest.iterdir()))
            with self.assertRaises(FileExistsError):
                ideal('train', dest)

    def test_frozen_policy_and_trace(self):
        trained = ideal('train', self.base / 'fit', 60)
        self.assertEqual(trained['active_arms'], 100)
        self.assertGreater(trained['learned_entries'], 100)
        policy = self.base / 'fit/policy.json'
        original = policy.read_bytes()
        first = ideal('evaluate', self.base / 'first', 3, policy)
        second = ideal('evaluate', self.base / 'second', 3, policy)
        self.assertEqual(first, second)
        self.assertEqual(original, policy.read_bytes())
        self.assertFalse((self.base / 'first/policy.json').exists())
        baseline = ideal('greedy', self.base / 'greedy', 3)
        self.assertGreater(first['success'], baseline['success'])
        with np.load(self.base / 'first/episodes.npz') as data:
            trace = data['trace']
            self.assertEqual(data['outcomes'].shape, (3, 100))
            active = trace[:, :, 13] == 1
            terminal = trace[active & (trace[:, :, 14] == 1)]
            self.assertEqual(len(terminal), 300)
            self.assertEqual(first['transitions'], active.sum())
            self.assertTrue((trace[~active, 10] == 0).all())
            success = terminal[terminal[:, 10] == 10]
            self.assertEqual(len(success), first['success'])
            self.assertTrue((success[:, 9] == 0).all())
            self.assertTrue((np.abs(success[:, 5:7] - success[:, 11:13]) <= arm.TOL).all())

    def test_reject_mismatched_policy_and_arguments(self):
        path = self.base / 'wrong.json'
        path.write_text(json.dumps(dict(schema=arm.SCHEMA, actions=arm.ACTIONS[::-1],
                                        values=np.zeros(arm.SHAPE).tolist())))
        for mode, n, policy in [('evaluate', 1, path), ('evaluate', 1, None),
                                ('train', 1, path), ('random', 0, None)]:
            with self.assertRaises(ValueError):
                ideal(mode, self.base / 'fail', n, policy)

    def test_stress_is_evaluation_only(self):
        for mode, name, seed in [('train', 'combined', 0), ('random', 'vision', 0),
                                 ('greedy', 'unknown', 0), ('greedy', 'vision', -1),
                                 ('greedy', None, 1)]:
            with self.assertRaises(ValueError):
                ideal(mode, self.base / 'fail', stress=name, stress_seed=seed)
        self.assertFalse((self.base / 'fail').exists())

    def test_reversal_history_is_per_lane_and_axis(self):
        noise = arm.Stress('reversal', 0, 0)
        actions = np.full(100, 1)
        actions[0] = 2
        _, _, change = noise.apply(actions, arm.NOMINAL[actions], 0)
        np.testing.assert_array_equal(change, 0.)
        noise.apply(np.full(100, 7), np.full(100, -1.), 1)
        delta, _, change = noise.apply(np.full(100, 1), np.full(100, 10.), 2)
        self.assertLess(delta[0], 10.)
        self.assertGreater(delta[1], 10.)
        self.assertAlmostEqual(change[1] - change[0], 1.031163)
        delta, _, _ = noise.apply(np.full(100, 6), np.full(100, .01), 3)
        np.testing.assert_array_equal(delta, 0.)

    def test_stalls_are_terminal_only_for_short_up(self):
        policy = self.base / 'test.json'
        q = np.zeros(arm.SHAPE)
        q[:, :, 5] = 1.
        arm.write_json(policy, dict(schema=arm.SCHEMA, actions=arm.ACTIONS, values=q.tolist()))
        result = ideal('evaluate', self.base / 'stall', policy=policy, stress='stall')
        with np.load(self.base / 'stall/episodes.npz') as data:
            t = data['trace']
            missed = t[:, :, 16] == 1
            self.assertGreater(missed.sum(), 0)
            self.assertEqual(result['stalled'], missed.sum())
            np.testing.assert_array_equal(missed.any(axis=0), data['outcomes'][0] == 5)
            np.testing.assert_array_equal(t[missed, 3:5], t[missed, 11:13])
            self.assertTrue((t[missed, 14] == 1).all())
            self.assertTrue((t[1:, :, 13][missed[:-1]] == 0).all())
        noise = arm.Stress('stall', 0, 0)
        noise.misses[:] = True
        actions = np.arange(100) % len(arm.ACTIONS)
        _, flags, _ = noise.apply(actions, arm.NOMINAL[actions], 0)
        np.testing.assert_array_equal(flags, actions == 5)

    def test_corrupt_observation_never_drives_scoring_or_initial_state(self):
        ideal('train', self.base / 'fit', 60)
        policy = self.base / 'fit/policy.json'
        frozen = policy.read_bytes()
        for kind in ('vision', 'combined', 'bias'):
            ideal('evaluate', self.base / kind, 2, policy, stress=kind)
            with np.load(self.base / kind / 'episodes.npz') as data:
                t = data['trace']
                first = t[t[:, 0, 2] == 0]
                np.testing.assert_array_equal(first[0, :, 3:5], arm.scenarios(42, 0, False)[0])
                if kind == 'vision':
                    reference = first[:, :, 15]
                np.testing.assert_array_equal(reference, first[:, :, 15])
                if kind == 'bias':
                    e = t[:, :, 15] - t[:, :, 4]
                    np.testing.assert_allclose(e, e[np.flatnonzero(t[:, 0, 2] == 0)[t[:, 0, 0].astype(int)]])
                stops = t[(t[:, :, 13] == 1) & (t[:, :, 9] == 0)]
                actual = (np.abs(stops[:, 11:13] - stops[:, 5:7]) <= arm.TOL).all(axis=1)
                np.testing.assert_array_equal(stops[:, 10] == 10, actual)
                self.assertTrue(((~actual) & (abs(stops[:, 15] - stops[:, 6]) <= .6)).any())
        self.assertEqual(policy.read_bytes(), frozen)

    def test_window_bias_and_prediction(self):
        frames = np.array([[32., 32., 32., 32., 37.], [31., 31., 31., 31., 36.]])
        np.testing.assert_array_equal(estimate(frames, 'raw', .25), [37, 36])
        np.testing.assert_array_equal(estimate(frames, 'corrected', .25), [36.75, 35.75])
        np.testing.assert_array_equal(estimate(frames, 'window', .25), [32.75, 31.75])
        prediction = estimate(frames, 'filtered', .25, np.array([31.75, 30.75]),
                              np.array([True, False]))
        np.testing.assert_allclose(prediction, [32.15, 31.])
        with self.assertRaises(ValueError):
            estimate(frames[:, :4], 'window', .25)

    def test_separated_m3_calibration(self):
        bank = self.base / 'windows.json'
        fit = {'a': [[.2]*5, [.1]*5], 'b': [[.7]*5]}
        bank.write_text(json.dumps(dict(fit=fit)))
        train = Windows.load(bank, True)
        self.assertAlmostEqual(train.bias, .2)
        with self.assertRaises(ValueError):
            Windows.load(bank, False)
        for held in ({'a': [[1.]*5]}, {'c': [[1.]*4]}, {'c': [[float('nan')]*5]}, {}):
            bank.write_text(json.dumps(dict(fit=fit, evaluation=held)))
            with self.assertRaises(ValueError):
                Windows.load(bank, False)
        bank.write_text(json.dumps(dict(fit=fit, evaluation={'c': [[1.]*5]})))
        test = Windows.load(bank, False)
        self.assertEqual(test.contract(), train.contract())
        np.testing.assert_array_equal(test.residuals, [[1.]*5])

    def test_observed_training_and_frozen_reload(self):
        path = self.base / 'residuals.json'
        fit = {'a': [[.4]*5, [-.2]*5]}
        opts = dict(stress='combined', observer='filtered', windows=path)
        path.write_text(json.dumps(dict(fit=fit)))
        trained = ideal('train', self.base / 'fit', 3, **opts)
        self.assertGreater(trained['learned_entries'], 0)
        policy = self.base / 'fit/policy.json'
        frozen = policy.read_bytes()
        held = {'b': [[1.]*5]}
        path.write_text(json.dumps(dict(fit=fit, evaluation=held)))
        ideal('train', self.base / 'repeat', 3, **opts)
        self.assertEqual(frozen, (self.base / 'repeat/policy.json').read_bytes())
        result = ideal('evaluate', self.base / 'eval', policy=policy, **opts)
        self.assertEqual(result['windows'], 1)
        self.assertEqual(result['fit_sha256'], trained['fit_sha256'])
        self.assertEqual(frozen, policy.read_bytes())
        with np.load(self.base / 'eval/episodes.npz') as data:
            t = data['trace']
            np.testing.assert_allclose(t[0, :, 15], t[0, :, 4] + .9)
            for prev, now in zip(t, t[1:]):
                active = now[:, 13] == 1
                actions = prev[active, 9].astype(int)
                m3 = arm.AXES[actions] == 2
                prior = prev[active, 15] + np.where(m3, arm.NOMINAL[actions], 0.)
                expected = prior + np.where(m3, .4, .25) * (now[active, 4] + .9 - prior)
                np.testing.assert_allclose(now[active, 15], expected)
        with self.assertRaises(ValueError):
            ideal('evaluate', self.base / 'wrong', policy=policy)
        with self.assertRaises(ValueError):
            ideal('evaluate', self.base / 'wrong', policy=policy, **dict(opts, observer='raw'))
        path.write_text(json.dumps(dict(fit={'c': fit['a']}, evaluation=held)))
        with self.assertRaises(ValueError):
            ideal('evaluate', self.base / 'wrong', policy=policy, **opts)

    def test_learning_uses_observation_bins(self):
        from unittest.mock import patch
        path = self.base / 'windows.json'
        path.write_text(json.dumps({'fit': {'a': [[1.]*5, [-1.]*5]}}))
        with patch.object(arm, 'M3_ERRORS', np.array([])), \
                patch.object(arm, 'update', wraps=arm.update) as recorded:
            ideal('train', self.base / 'fit', stress='combined', observer='filtered', windows=path)
        with np.load(self.base / 'fit/episodes.npz') as data:
            trace = data['trace']
        self.assertEqual(recorded.call_count, len(trace))
        for step, call in enumerate(recorded.call_args_list):
            active = trace[step, :, 13] == 1
            np.testing.assert_array_equal(call.args[1][:, 1], trace[step, active, 15])
            if step + 1 < len(trace):
                continuing = ~call.args[6]
                np.testing.assert_array_equal(call.args[5][continuing, 1],
                                              trace[step + 1, active, 15][continuing])

    def test_capture_requires_aligned_increasing_times(self):
        path = self.base / 'windows.json'
        row = [0., .125, .25, .375, .5]
        data = dict(fit={'a': [[.1]*5]}, evaluation={'b': [[.3]*5]})
        for offsets in [None, {'a': [row]}, {'b': [row, row]}, {'b': [row[:4]]},
                        {'b': [[.1] + row[1:]]}, {'b': [[0]*5]}, {'b': [row[:4] + [np.nan]]}]:
            path.write_text(json.dumps(dict(data, offsets_s=offsets)))
            with self.assertRaises(ValueError):
                Windows.load(path, False, timed=True)
        for mode, obs in [('train', 'filtered'), ('greedy', 'raw')]:
            with self.assertRaises(ValueError):
                ideal(mode, self.base / 'invalid', stress='combined', windows=path,
                      observer=obs, timing='settled')

    def test_frame_positions_and_overlap(self):
        times = np.array([[0, .2, .35, .4875, .625], [0, .4, .5, .625, 1.],
                          [0, .1, .3, .4, .5]])
        actions = np.array([4, 5, 1])
        delta = np.array([1., -.7, 0.])
        wait, shift = arm.capture('rolling', times, actions, delta)
        np.testing.assert_allclose(wait, [0., .425, 0.])
        np.testing.assert_allclose(shift[0], [-1., -1., -1., -.5, 0.], atol=1e-12)
        np.testing.assert_allclose(shift[1], [.7, .7, .3, 0., 0.], atol=1e-12)
        np.testing.assert_array_equal(shift[2], 0.)
        wait, shift = arm.capture('settled', times, actions, delta)
        np.testing.assert_array_equal(wait, times[:, -1])
        self.assertIsNone(shift)

    def test_timed_replay_counts_active_decisions_only(self):
        path = self.base / 'windows.json'
        data = dict(fit={'a': [[.1]*5]}, evaluation={'b': [[.2]*5, [.3]*5]},
                    offsets_s={'b': [[0., .1, .2, .3, .4], [0., .2, .4, .6, .8]]})
        path.write_text(json.dumps(data))
        opts = dict(stress='combined', windows=path, observer='window')
        ideal('greedy', self.base / 'base', **opts)
        with np.load(self.base / 'base/episodes.npz') as f:
            baseline = f['trace']
        for timing in ('settled', 'rolling'):
            result = ideal('greedy', self.base / timing, timing=timing, **opts)
            with np.load(self.base / timing / 'episodes.npz') as f:
                t = f['trace']
            active = t[:, :, 13] == 1
            span, wait, decision, finish = t[:, :, -4:].transpose(2, 0, 1)
            np.testing.assert_array_equal(span[~active], 0.)
            np.testing.assert_array_equal(wait[~active], 0.)
            np.testing.assert_allclose(decision[0], span[0])
            np.testing.assert_allclose(decision[1:], finish[:-1] + wait[1:])
            np.testing.assert_allclose(finish, decision + arm.SETTLE[t[:, :, 9].astype(int)])
            self.assertAlmostEqual(result['mean_elapsed_s'], finish[-1].mean())
            self.assertAlmostEqual(result['mean_wait_s'], wait.sum() / arm.COUNT)
            if timing == 'settled':
                np.testing.assert_array_equal(t[:, :, :18], baseline)
                np.testing.assert_array_equal(span, wait)
                np.testing.assert_allclose(span[active], 4 * (baseline[active, 15] - baseline[active, 4]))
            else:
                self.assertTrue((wait < span).any())
                self.assertFalse(np.array_equal(t[:, :, :18], baseline))

    def test_gazebo_world(self):
        dest = self.base / 'arms.sdf'
        dest.write_bytes(world_xml())
        root = ET.fromstring(world_xml(dest))
        arms = root.findall('./world/model')
        self.assertEqual([a.get('name') for a in arms], [f'arm_{i}' for i in range(100)])
        for model in arms:
            self.assertEqual([j.get('name') for j in model.findall("joint[@type='revolute']")],
                             list(arm.JOINTS))
        dest.write_text('<sdf><world/></sdf>')
        with self.assertRaises(ValueError):
            world_xml(dest)

    @unittest.skipIf(mujoco is None, 'mujoco required')
    def test_mujoco_train_and_reload(self):
        model = arm.mujoco_model()
        fit = arm.run_mujoco(model, mode='train', rounds=2, seed=42, output=self.base / 'fit')
        self.assertEqual(fit['episodes'], 200)
        self.assertGreater(fit['transitions'], 200)
        result = arm.run_mujoco(model, mode='evaluate', rounds=1, seed=42,
                                output=self.base / 'eval', policy=self.base / 'fit/policy.json')
        self.assertEqual(result['active_arms'], 100)
        self.assertEqual(result, json.loads((self.base / 'eval/result.json').read_text()))
        self.assertEqual(sum(result[k] for k in ('success', 'timeout', 'premature_stop',
                                                 'out_of_range')), 100)

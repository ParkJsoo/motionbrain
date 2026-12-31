import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree as ET

try:
    import numpy as np
    from learning import parallel_arm as arm
    from learning.gazebo_parallel_arm import world_xml
except ModuleNotFoundError as exc:
    if exc.name != 'numpy':
        raise
    np = None

try:
    import mujoco
except ModuleNotFoundError:
    mujoco = None


def ideal(mode, output, rounds=1, policy=None):
    loop = arm.experiment(mode, output, rounds, 42, policy, engine='test')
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

import unittest
from dataclasses import asdict, replace

import numpy as np

from learning import preclose_boundary as boundary
from learning import preclose_transition as tr


def sample(group):
    return [tr.Example(group, truth, (x, 0., 0., 0., .1), 'hold')
            for truth, x in zip(boundary.CLASSES, (0., 3., 1.5))]


class BoundaryTests(unittest.TestCase):
    def test_learns_boundary_separately_and_abstains_far_away(self):
        rows = sample(0)
        model = boundary.fit(rows)
        self.assertEqual(model, boundary.BoundaryTransition(**asdict(model)))
        for i, expected in enumerate(('close', 'approach', 'hold')):
            scores, choice = model.evaluate(rows[i].vector, eligible=tr.MENU)
            self.assertEqual(choice, expected)
            self.assertEqual(np.argmax(scores), i)
        self.assertEqual(model.evaluate((10.,)*5, eligible=tr.MENU)[1], 'hold')
        self.assertEqual(model.evaluate(None, eligible=tr.MENU), (None, 'hold'))
        incomplete = boundary.fit(rows[:2])
        self.assertEqual(incomplete.evaluate(rows[0].vector, eligible=tr.MENU), (None, 'hold'))

    def test_requires_margin_over_both_competitors(self):
        x = sample(0)[0].vector
        for weights, action in [((.7, .1, .6), 'hold'), ((.1, .7, .6), 'hold'),
                                ((.8, .8, .0), 'hold'), ((.0, .1, .8), 'hold'),
                                ((tr.CUTOFF, .0, .0), 'close'), ((.0, tr.CUTOFF, .0), 'approach')]:
            with self.subTest(weights=weights):
                model = boundary.BoundaryTransition([x], [weights])
                self.assertEqual(model.evaluate(x, eligible=tr.MENU), (weights, action))

    def test_rejects_broadcast_invalid_coefficients_and_changed_menu(self):
        x = sample(0)[0].vector
        for centers, weights in [([[0.]], [[1., 0., 0.]]), ([x], [[1.]]),
                                 ([x], [[0., np.nan, 1.]]), ([x], []), ([], [[1., 0., 0.]])]:
            with self.assertRaises(ValueError):
                boundary.BoundaryTransition(centers, weights)
        model = boundary.fit(sample(0))
        with self.assertRaises(ValueError):
            model.evaluate((0.,), eligible=tr.MENU)
        with self.assertRaises(ValueError):
            model.evaluate(None, eligible=tr.MENU[:-1])

    def test_class_group_weight_and_exclusions(self):
        rows = sample(0) + [replace(sample(1)[2], vector=(1., .1, .1, .0, .1))]
        model = boundary.fit(rows)
        self.assertEqual(model, boundary.fit([replace(r, baseline='close') for r in rows]))
        self.assertEqual(model, boundary.fit(rows + [replace(rows[0], truth='unreadable'),
                                                     replace(rows[1], vector=None)]))
        repeated = boundary.fit(rows + [rows[-1]]*10)
        for r in rows:
            np.testing.assert_allclose(model.evaluate(r.vector, eligible=tr.MENU)[0],
                                       repeated.evaluate(r.vector, eligible=tr.MENU)[0])

    def test_identical_held_group_and_no_cross_fold_training(self):
        rows = [sample(0)[0], *sample(1), *sample(0)[1:]]
        a, b = boundary.leave_one_group_out(rows, eligible=tr.MENU)
        self.assertEqual(a['indices'], [0, 4, 5])
        self.assertEqual(b['indices'], [1, 2, 3])
        self.assertEqual((a['binarySize'], a['candidateSize']), (2, 3))
        self.assertEqual(a['previous'], [tr.fit(sample(1)).propose(r.vector, eligible=tr.MENU)
                                         for r in sample(0)])
        self.assertEqual(a['candidate'], ['close', 'approach', 'hold'])
        rows[0] = replace(rows[0], truth='boundary')
        changed, other = boundary.leave_one_group_out(rows, eligible=tr.MENU)
        self.assertEqual(changed, a)
        self.assertEqual(other['candidateSize'], 0)
        self.assertEqual(other['candidate'], ['hold']*3)

    def test_boundary_denominators_include_observation_misses(self):
        rows = sample(0) + [tr.Example(1, 'boundary', None, 'hold'),
                            tr.Example(2, 'unreadable', None, 'hold')]
        previous = ['approach', 'close', 'close', 'hold', 'hold']
        candidate = ['close', 'hold', 'hold', 'hold', 'hold']
        result = boundary.compare(rows, previous, candidate)
        self.assertEqual(result['observationFailure'], dict(count=2, total=5, rate=.4))
        self.assertEqual(result['previous']['boundaryClose'], dict(count=1, total=2, rate=.5))
        self.assertEqual(result['candidate']['boundaryHold'], dict(count=2, total=2, rate=1))
        self.assertEqual(result['previous']['falseClose']['count'], 1)
        self.assertEqual(result['baseline']['missedClose']['count'], 1)
        self.assertEqual(result['candidate']['missedClose']['count'], 0)
        self.assertEqual(result['candidate']['hold']['count'], 4)
        self.assertIsNone(boundary.compare([], [], [])['candidate']['boundaryClose']['rate'])
        with self.assertRaises(ValueError):
            boundary.compare(rows, previous, candidate[:-1] + ['close'])

"""동결 특징 분류기의 합성 데이터 검사. 실물 영상이나 모델을 읽지 않는다."""
import unittest

import numpy as np

from learning import vlm_linear_probe as probe


class LinearProbeTest(unittest.TestCase):
    def test_dual_solution_matches_weighted_primal_with_intercept(self):
        rng = np.random.default_rng(32)
        x = rng.normal(size=(9, 5))
        y = np.repeat(probe.CLASSES, [2, 3, 4])
        model = probe.fit_probe(x, y)
        x = x / np.linalg.norm(x, axis=1, keepdims=True)
        w = np.diag([1 / (3 * list(y).count(v)) for v in y])
        target = np.eye(3)[[probe.CLASSES.index(v) for v in y]]
        z = np.column_stack([x, np.ones(len(y))])
        variance = 1 - np.linalg.norm(np.diag(w) @ x) ** 2
        penalty = 0.1 * variance * np.diag([1, 1, 1, 1, 1, 0])
        ref = np.linalg.solve(z.T @ w @ z + penalty, z.T @ w @ target)
        np.testing.assert_allclose(np.vstack([model.weights, model.bias]), ref, atol=1e-12)
        np.testing.assert_allclose(model.scores(x * 7), z @ ref, atol=1e-12)

    def test_session_exclusion_and_ambiguous_rows(self):
        ids = ['one'] * 3 + ['two'] * 3 + ['three', 'one', 'four']
        labels = list(probe.CLASSES) * 2 + [probe.UNCLEAR, 'near_space', 'near_space']
        folds = probe.session_folds(ids, labels, [True] * 8 + [False])
        self.assertEqual(len(folds), 4)
        seen = []
        for train, test in folds:
            self.assertFalse(set(np.array(ids)[train]) & set(np.array(ids)[test]))
            self.assertEqual(len(set(np.array(ids)[test])), 1)
            self.assertFalse(set(train) & {6, 8})
            seen.extend(test)
        self.assertEqual(sorted(seen), list(range(9)))
        np.testing.assert_array_equal(folds[0][0], [3, 4, 5])

    def test_incomplete_or_invalid_splits_fail(self):
        for ids, labels, mask in [
            ('run123', probe.CLASSES * 2, [True] * 6),
            (['x', 'x', 'x', 'y', 'y', 'y\0'], probe.CLASSES * 2, [True] * 6),
            (['x', 'y', 'y'], probe.CLASSES, [True] * 3),
            (['x', 'x', 'x', 'y', 'y', 'y'], probe.CLASSES * 2, [1] * 6),
            (['x', 'x', 'x', 'y', 'y', 'y '], probe.CLASSES * 2, [True] * 6),
            (['x', 'y'], ['near_space', 'other'], [True] * 2),
        ]:
            with self.assertRaises(ValueError):
                probe.session_folds(ids, labels, mask)

    def test_training_validation_and_margin_boundary(self):
        for x in (np.zeros((3, 3)), np.ones((3, 3)), np.full((3, 3), np.nan)):
            with self.assertRaises(ValueError):
                probe.fit_probe(x, probe.CLASSES)
        with self.assertRaises(ValueError):
            probe.fit_probe(np.eye(4), (*probe.CLASSES, probe.UNCLEAR))
        model = probe.fit_probe(np.eye(3), probe.CLASSES)
        np.testing.assert_array_equal(probe.decisions(model.scores(np.eye(3))), probe.CLASSES)
        scores = [[.75, .25, 0], [0, .74, .25], [.5, 0, .5]]
        np.testing.assert_array_equal(probe.decisions(scores), ['near_space', 'hold', 'hold'])
        with self.assertRaises(ValueError):
            probe.decisions([[0, 1, np.inf]])
        with self.assertRaises(ValueError):
            model.scores([[0, 0, 0]])


if __name__ == '__main__':
    unittest.main()

"""합성 점수와 회차를 사용한 선형 분류기 온도 보정 검사."""
import unittest
from unittest.mock import patch

import numpy as np

from learning import vlm_probe_calibration as cal
from learning.vlm_linear_probe import CLASSES, UNCLEAR, fit_probe


class CalibrationTest(unittest.TestCase):
    def test_all_correct_smoothing_has_finite_optimum(self):
        y = np.asarray(CLASSES)
        scale = cal._fit_scale(np.eye(3), y)
        self.assertAlmostEqual(scale, np.log(58))
        np.testing.assert_allclose(cal.probabilities(np.eye(3), scale),
                                   .95 * np.eye(3) + .05 / 3)
        self.assertEqual(cal._fit_scale(-np.eye(3), y), 0)
        self.assertEqual(cal._fit_scale(np.eye(3) * 1e-6, y), 100)

    def test_each_inner_session_is_held_out_together(self):
        x = np.column_stack([np.tile(np.eye(3), (3, 1)), np.repeat([1, 2, 3], 3)])
        ids = ['a'] * 3 + ['b'] * 3 + ['c'] * 3
        idx = [0, 4, 8, 1, 3, 7, 2, 5, 6]
        y = np.array(CLASSES * 3)
        with patch.object(cal, 'fit_probe', wraps=fit_probe) as fit:
            scale = cal.session_scale(x[idx], y[idx], np.array(ids)[idx])
        self.assertEqual(fit.call_count, 3)
        for i, call in enumerate(fit.call_args_list):
            self.assertEqual(set(call.args[0][:, -1]), {1, 2, 3} - {i + 1})
        self.assertGreater(scale, 0)
        self.assertAlmostEqual(scale, cal.session_scale(x, y, ids))

    def test_ineligible_training_is_rejected(self):
        with self.assertRaises(ValueError):
            cal.session_scale(np.eye(4), [*CLASSES, UNCLEAR], ['a', 'b', 'c', 'd'])
        with self.assertRaises(ValueError):
            cal.session_scale(np.eye(3), CLASSES, ['a', 'b', 'c'])
        with self.assertRaises(ValueError):
            cal.session_scale(np.eye(6), CLASSES * 2, 'run123')

    def test_score_shift_and_cutoff(self):
        z = np.array([[0., 1., 0.]])
        prob = cal.probabilities(z, 3)
        np.testing.assert_allclose(cal.probabilities(z + 10000, 3), prob)
        np.testing.assert_allclose(cal.probabilities(z, 0), 1/3)
        self.assertEqual(cal.calibrated_decisions(z, 3, min_confidence=prob.max())[0],
                         CLASSES[1])
        self.assertEqual(cal.calibrated_decisions(z, 3, min_confidence=.95)[0], 'hold')

    def test_agreement_only_fills_old_holds(self):
        a, b, weak = [.4, 0, 0], [0, .4, 0], [.1, 0, 0]
        roi = [a, a, weak, a, [0, 0, .5]]
        context = [a, b, a, weak, b]
        np.testing.assert_array_equal(cal.paired_decisions(roi, context, 10, 10),
                                      [CLASSES[0], 'hold', 'hold', 'hold', CLASSES[2]])
        np.testing.assert_array_equal(cal.paired_decisions([a], [a], 10, 0), ['hold'])
        with self.assertRaises(ValueError):
            cal.paired_decisions([a, a], [b], 10, 10)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            cal.calibrated_decisions(np.array([[complex(.4, np.nan), 0, 0]]), 10)
        with self.assertRaises(ValueError):
            cal.session_scale(np.eye(6, dtype=complex), CLASSES * 2, ['a'] * 3 + ['b'] * 3)
        for scores in ([], [[1, 2]], [[0, 0, np.inf]], [[0, np.nan, 1]]):
            with self.assertRaises(ValueError):
                cal.probabilities(scores, 1)
        for scale in [-1, 101, np.nan, np.inf, True, np.complex128(1)]:
            with self.assertRaises(ValueError):
                cal.probabilities(np.eye(3), scale)
        for confidence in [.5, 1.1, np.nan, np.bool_(True), .9 + 0j]:
            with self.assertRaises(ValueError):
                cal.calibrated_decisions(np.eye(3), 1, min_confidence=confidence)


if __name__ == '__main__':
    unittest.main()

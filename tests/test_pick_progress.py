import unittest

import numpy as np

from learning.pick_progress import expected_rise, rise_mask, stopped_rise


class ProgressTest(unittest.TestCase):
    def test_projection_sign_and_size(self):
        self.assertAlmostEqual(expected_rise([100, 100], [0, 100], 30), 50)
        self.assertLess(expected_rise([100, 100], [200, 100]), 0)
        for bad in [0, -3, np.nan, 31]:
            with self.assertRaises(ValueError):
                expected_rise([0, 0], [-1, 1], bad)

    def test_only_resolved_rise_counts(self):
        np.testing.assert_array_equal(
            rise_mask([30, 30, 30, 3, 0, np.nan, 30, 30], [5, 15, 16, 2, 5, 20, np.inf, -20]),
            [False, True, True, False, False, False, False, False])

    def test_all_pairs_and_corners_required(self):
        def check(y, radius):
            return stopped_rise([700, 200], [[100, 500]]*2, [[90, 480], [90, y]], radius)
        self.assertTrue(check(484, 0)['meetsHalf'])
        self.assertFalse(check(484, 25)['meetsHalf'])
        self.assertFalse(check(485, 0)['meetsHalf'])
        self.assertFalse(check(480, 0)['controlEligible'])
        for y, r in [(np.nan, 0), (480, -1), (480, 700)]:
            with self.assertRaises(ValueError):
                check(y, r)

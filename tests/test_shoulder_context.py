import unittest

try:
    import numpy as np
    from learning.shoulder_context import ContextModel, ShoulderContext, fit_context
    from learning.shoulder_profile import ShoulderProfile
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None


@unittest.skipIf(np is None, "numpy required")
class ShoulderContextTests(unittest.TestCase):
    def setUp(self):
        self.base = ShoulderProfile(1, (180., 240.), (.5, .5), (1., 12.), .4, .4, .2)
        self.rows = [
            (ShoulderContext(load, arm, hand), 190., 5.,
             200. - 2 * load - (arm - .5) - (hand - .5))
            for load in (False, True) for arm in (.2, .8) for hand in (.2, .8)
        ]
        self.model = fit_context(self.base, self.rows)

    def test_pose_geometry_and_invalid_measurements(self):
        p = ShoulderContext.from_side(True, (10, 0), (7, 4), (3, 7))
        self.assertEqual(p, ShoulderContext(True, .6, .8))
        for v in (np.nan, 1.2, -.1):
            with self.assertRaises(ValueError):
                ShoulderContext(False, v, .7)
        with self.assertRaises(ValueError):
            ShoulderContext.from_side(True, (1, 0), (1, 0), (3, 7))
        with self.assertRaises(ValueError):
            ShoulderContext("unknown")

    def test_three_independent_terms_and_fallback(self):
        empty, used = self.model.condition(ShoulderContext())
        self.assertEqual(empty, self.base)
        self.assertEqual(used, (False, False, False))
        for i in range(3):
            args = [None] * 3
            args[i] = True if i == 0 else .8
            p, mask = self.model.condition(ShoulderContext(*args))
            self.assertEqual(mask, tuple(j == i for j in range(3)))
            self.assertLess(p.predict(190., 5., 7.)[0], 200.)
            self.assertEqual(p.duration_range, self.base.duration_range)
        self.assertEqual(self.model.condition(ShoulderContext(False, 1., .1))[1],
                         (True, False, False))

    def test_constant_pose_and_bounded_gain(self):
        six = fit_context(self.base, [(ShoulderContext(bool(i % 2), .8, .5), 190., 5., 200.)
                                      for i in range(6)])
        self.assertEqual(six.condition(ShoulderContext(False, .8, .5))[1], (True, False, False))
        model = fit_context(self.base, [(ShoulderContext(False, .3, .4), 190., 5., 200.)] * 4)
        self.assertEqual(model.condition(ShoulderContext(True, .3, .4))[0], self.base)
        model = ContextModel(self.base, (.5,) * 3, (0.,) * 3, (1.,) * 3, (100.,) * 3)
        profile, _ = model.condition(ShoulderContext(True, 1., 1.))
        np.testing.assert_allclose(profile.seconds_per_degree, [.4, .4])

    def test_reject_bad_calibration(self):
        for end in (190., 189., 190.4, 245., np.nan):
            with self.assertRaises(ValueError):
                fit_context(self.base, self.rows + [(self.rows[0][0], 190., 5., end)])
        with self.assertRaises(ValueError):
            fit_context(self.base, self.rows[:3])
        with self.assertRaises(ValueError):
            fit_context(self.base, self.rows + [(ShoulderContext(), 190., 5., 200.)])

    def test_down_direction(self):
        base = ShoulderProfile(-1, (180., 240.), (.5, .5), (1., 12.), .4, .4, .2)
        model = fit_context(base, [(c, 210., t, 400. - end) for c, _, t, end in self.rows])
        np.testing.assert_allclose(model.weights, self.model.weights)
        self.assertEqual(model.condition(ShoulderContext(True))[0].direction, -1)

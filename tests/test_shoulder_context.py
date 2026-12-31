import unittest

try:
    import numpy as np
    from learning.shoulder_context import ContextModel, ShoulderContext, fit_context, fit_pose_rates
    from learning.shoulder_plan import plan_hold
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

    def test_local_rates_use_gripper_and_start_pose_once(self):
        empty = ShoulderContext(False, .8, .8)
        loaded = ShoulderContext(True, .8, .8)
        rows = [(empty, 190., 5., 202.), (loaded, 190., 5., 198.),
                (empty, 198., 5., 206.), (empty, 190., 5., 202.)]
        model = fit_pose_rates(self.base, iter(rows), radius_deg=5.)
        self.assertEqual(model.context, fit_context(self.base, rows))
        for scene, start, gain, count in [(empty, 190., 1.2, 2), (loaded, 190., .8, 1),
                                          (empty, 198., .8, 1)]:
            prior = model.context.condition(scene)[0]
            expected = (0.5 / prior.seconds_per_degree[0] * gain**count)**(1 / (1 + count))
            result = plan_hold(model, start, scene, 5., [0., 6.])
            self.assertEqual(result.nearby_samples, count)
            self.assertAlmostEqual(result.stop_deg, start + 10. * expected)
            self.assertEqual(result.trajectory[-1], result.stop_deg)

    def test_missing_or_distant_pose_retains_context_prediction(self):
        model = fit_pose_rates(self.base, self.rows, radius_deg=5.)
        for start, scene in [(190., ShoulderContext(None, .8, .8)),
                             (190., ShoulderContext(False, None, .8)),
                             (190., ShoulderContext(True, .8, None)),
                             (190., ShoulderContext(False, .5, .8)),
                             (190., ShoulderContext(False, .8, .5)),
                             (195., ShoulderContext(False, .8, .8))]:
            profile, mask, n = model.condition_at(start, scene)
            self.assertEqual((profile, mask), self.model.condition(scene))
            self.assertEqual(n, 0)
        edge = model.condition_at(194.9999, ShoulderContext(False, .8, .8))[0]
        np.testing.assert_allclose(edge.seconds_per_degree, profile.seconds_per_degree)

    def test_local_rate_limits_and_reverse_direction(self):
        scene = ShoulderContext(False, .5, .5)
        for radius in (0, -1, np.inf, np.nan):
            with self.assertRaises(ValueError):
                fit_pose_rates(self.base, self.rows, radius_deg=radius)
        for sign in (-1, 1):
            base = ShoulderProfile(sign, (180., 240.), (.5, .5), (1., 12.), .4, .4, .2)
            for delta, speed in [(20., 1.25), (1., .8)]:
                rows = [(scene, 210., 5., 210. + sign * delta)] * 4
                model = fit_pose_rates(base, rows, radius_deg=5.)
                result = plan_hold(model, 210., scene, 5., [])
                self.assertAlmostEqual(result.stop_deg, 210. + sign * 10. * speed)
                with self.assertRaises(ValueError):
                    model.condition_at(np.nan, scene)

    def test_start_and_gripper_without_projection(self):
        partial = [(ShoulderContext(c.object_between_jaws), start, t, f)
                   for c, start, t, f in self.rows]
        model = fit_pose_rates(self.base, partial, radius_deg=5., use_projection=False)
        full = fit_pose_rates(self.base, self.rows, radius_deg=5., use_projection=False)
        self.assertEqual(model, full)
        result = model.condition_at(190., ShoulderContext(True))
        self.assertEqual(result, model.condition_at(190., ShoulderContext(True, .99, .01)))
        self.assertEqual(result[1:], ((True, False, False), 4))
        self.assertEqual(model.condition_at(195., ShoulderContext(False))[2], 0)
        self.assertEqual(model.condition_at(190., ShoulderContext()), (self.base, (False,) * 3, 0))
        with self.assertRaises(ValueError):
            fit_pose_rates(self.base, partial, radius_deg=5.)
        with self.assertRaises(ValueError):
            fit_pose_rates(self.base, [(ShoulderContext(), 190., 5., 200.)] * 4,
                           radius_deg=5., use_projection=False)
        with self.assertRaises(ValueError):
            fit_pose_rates(self.base, self.rows, radius_deg=5., use_projection=None)

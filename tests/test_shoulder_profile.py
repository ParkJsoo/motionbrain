import unittest

try:
    import numpy as np
    from learning.delayed_response import Motion, Trace
    from learning.shoulder_profile import ShoulderProfile, fit_shoulder
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None


@unittest.skipIf(np is None, "numpy required")
class ShoulderProfileTests(unittest.TestCase):
    def profile(self, direction=1, density=(.5, .5, .5)):
        return ShoulderProfile(direction, (190., 200., 210.), density, (1., 10.), .5, .3, .2)

    def test_ramp_coast_stop_and_sign(self):
        for direction in (1, -1):
            p = self.profile(direction)
            angle, speed, accel, outside = p.predict(200., 2., [-1., .5, 1., 2.3, 4.])
            np.testing.assert_allclose(angle, 200 + direction * np.array([0, .05, 1, 3.55, 3.6]))
            np.testing.assert_allclose(speed, direction * np.array([0, 1, 2, 1, 0]))
            np.testing.assert_allclose(accel, direction * np.array([0, 10, 0, -10, 0]))
            self.assertFalse(outside.any())

    def test_angle_derivatives_across_knots(self):
        for sign in (-1, 1):
            p = self.profile(sign, (.3, .6, .25))
            t = np.array([1., 2., 3., 4.])
            a, v, g, _ = p.predict(200. - sign * 3, 5., t)
            self.assertLess(a.min(), 200)
            self.assertGreater(a.max(), 200)
            step = 1e-5
            left = p.predict(200. - sign * 3, 5., t - step)
            right = p.predict(200. - sign * 3, 5., t + step)
            for i, actual in enumerate((v, g)):
                np.testing.assert_allclose((right[i] - left[i]) / (2 * step), actual, atol=1e-6)

    def test_edge_extension_and_duration_flag(self):
        p = self.profile()
        a, v, _, flag = p.predict(209., 3., [0., 2., 4.])
        np.testing.assert_allclose(a, [209., 212., 214.6])
        self.assertEqual(flag.tolist(), [False, True, True])
        self.assertAlmostEqual(v[1], 2.)
        self.assertTrue(p.predict(200., 11., 0.)[-1])
        self.assertTrue(p.predict(185., 5., 4.)[-1])

    def test_fit_recovers_constant_speed(self):
        def trace(start):
            t = (.1, .5, .75, 1., 1.4, 1.5)
            return start, Trace(Motion(1., 0., None), t, (0., .5, 1., 1.5, 2., 2.), 2.)
        p = fit_shoulder([trace(190), trace(191)], ramp=.2)
        np.testing.assert_allclose(p.seconds_per_degree, .5, atol=1e-7)
        self.assertAlmostEqual(p.predict(190., 1., 2.)[0], 192.)

    def test_sweep_replaces_speed_and_keeps_timing_limits(self):
        base = self.profile()
        p = base.with_sweep([10., 12., 13., 14.], [200., 204., 208., 216.])
        self.assertEqual(p.degrees, (200., 202., 206., 212., 216.))
        self.assertEqual(p.seconds_per_degree, (.5, .5, .25, .125, .125))
        self.assertEqual(base.degrees[-1], 210.)
        self.assertEqual(p.duration_range, base.duration_range)
        # 200→202에 1초, 202→206에 1.5초. 명령 시작 지연은 그대로다.
        angle, speed, _, outside = p.predict(200., 6., [1.5, 3., 6.5])
        np.testing.assert_allclose(angle, [202., 206., 229.4])
        np.testing.assert_allclose(speed, [2., 4., 0.])
        self.assertEqual(outside.tolist(), [False, False, True])
        self.assertTrue(p.predict(200., 11., 1.)[-1])
        self.assertTrue(p.predict(199., 4., 1.)[-1])

    def test_descending_sweep_preserves_density_order(self):
        p = self.profile(-1).with_sweep([0., 1., 3.], [220., 216., 212.])
        self.assertEqual(p.degrees, (212., 214., 218., 220.))
        self.assertEqual(p.seconds_per_degree, (.5, .5, .25, .25))
        angle, speed, _, _ = p.predict(220., 3., [1., 2.5])
        np.testing.assert_allclose(angle, [218., 214.])
        np.testing.assert_allclose(speed, [-4., -2.])

    def test_sweep_rejects_stops_reversals_and_bad_timestamps(self):
        for times, angles in [
            ([0, 1], [200, 201]), ([0, 1, 2], [200, 201]),
            ([0, 1, 2], [200, 201, 201]), ([0, 1, 2], [200, 202, 201]),
            ([0, 1, 2], [202, 201, 200]), ([0, 0, 1], [200, 201, 202]),
            ([0, 2, 1], [200, 201, 202]), ([0, np.nan, 2], [200, 201, 202]),
            ([0, 1, 2], [200, 201, np.inf]), ([[0, 1, 2]], [[200, 201, 202]]),
        ]:
            with self.subTest(times=times, angles=angles), self.assertRaises(ValueError):
                self.profile().with_sweep(times, angles)

    def test_invalid_support_and_times(self):
        with self.assertRaises(ValueError):
            self.profile(density=(.5, 0., .5))
        with self.assertRaises(ValueError):
            fit_shoulder([], shrinkage=0.)
        with self.assertRaises(ValueError):
            self.profile().predict(205., .1, [0., 1.])
        with self.assertRaises(ValueError):
            self.profile().predict(205., 1., [float("nan")])

import unittest
from dataclasses import replace

try:
    import numpy as np
    from learning.shoulder_profile import ShoulderProfile
    from learning.shoulder_replay import Reading, replay_early
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None


@unittest.skipIf(np is None, "numpy required")
class ReplayTests(unittest.TestCase):
    def setUp(self):
        self.p = ShoulderProfile(1, (180., 230.), (.5, .5), (1., 10.), .5, .3, .2)
        self.data = [Reading(100. + i, 1.6 + i, .1, 192.5 + i * 2.5, True)
                     for i in range(3)]
        self.times = np.array([0., 2., 4.25, 4.35, 5., 7., 8.])

    def run_case(self, readings):
        return replay_early(self.p, 190., 6., self.times, readings)

    def test_prefix_unchanged_and_no_future_leak(self):
        before = self.p.predict(190., 6., self.times)
        r = self.run_case(self.data)
        self.assertAlmostEqual(r.rate_ratio, 1.25)
        self.assertEqual(r.reason, "applied")
        later = self.run_case(self.data + [Reading(103., 4.26, .1, 0., False)])
        for baseline, v, w in zip(before, (r.angle, r.velocity, r.acceleration, r.outside),
                                  (later.angle, later.velocity, later.acceleration, later.outside)):
            np.testing.assert_array_equal(v[:3], baseline[:3])
            np.testing.assert_array_equal(v, w)
        self.assertAlmostEqual(r.velocity[4], 2.5)
        self.assertAlmostEqual(r.angle[-1], 190 + 2 * (5.8 + .25 * (5.8 - 3.75 - .1)))
        self.assertAlmostEqual(r.angle[-2], r.angle[-1])
        self.assertAlmostEqual(r.velocity[-1], 0.)

    def test_cutoff_roundoff_cannot_change_acceleration(self):
        p = replace(self.p, delay=.575, ramp=.30)
        r = replay_early(p, 190., 6., self.times, self.data)
        self.assertEqual(r.reason, "applied")
        prefix = self.times <= 4.25
        np.testing.assert_array_equal(r.acceleration[prefix], p.predict(190., 6., self.times[prefix])[2])

    def test_slow_descent_and_derivatives(self):
        p = replace(self.p, direction=-1, seconds_per_degree=(.3, .6))
        data = [replace(x, angle=218. - i) for i, x in enumerate(self.data)]
        def predict(step):
            return replay_early(p, 220., 6., np.array([4.35, 5., 6.31]) + step, data)
        r = predict(0.)
        self.assertEqual(r.rate_ratio, .75)
        self.assertTrue((r.velocity < 0).all())
        e = 1e-5
        l, h = predict(-e), predict(e)
        np.testing.assert_allclose((h.angle - l.angle) / (2 * e), r.velocity, atol=1e-6)
        np.testing.assert_allclose((h.velocity - l.velocity) / (2 * e), r.acceleration, atol=1e-6)

    def test_bad_or_missing_observations_fall_back(self):
        a, b, c = self.data
        for reason, data in [
            ("insufficient", []), ("insufficient", [a, b, replace(c, received=4.3)]),
            ("invalid", [a, replace(b, valid=False), c]),
            ("invalid", [a, replace(b, age_bound=.4), c]),
            ("invalid", [a, b, replace(c, angle=np.nan)]),
            ("order", [a, b, b, c]), ("order", [b, a, c]),
            ("timing", [a, b, replace(c, measured=103.)]),
            ("timing", [a, b, replace(c, measured=101.8)]),
            ("timing", [replace(x, received=x.received-.7) for x in self.data]),
            ("unsupported", [a, b, replace(c, angle=b.angle)]),
            ("unsupported", [a, b, replace(c, angle=191.)]),
            ("unsupported", [a, b, replace(c, angle=231.)]),
        ]:
            with self.subTest(reason=reason):
                r = self.run_case(data)
                self.assertEqual(r.reason, reason)
                np.testing.assert_array_equal(r.angle, self.p.predict(190., 6., self.times)[0])

    def test_short_and_limit(self):
        self.assertEqual(replay_early(self.p, 190., 4., self.times, []).reason, "short")
        r = self.run_case([replace(x, angle=192. + i * 8) for i, x in enumerate(self.data)])
        self.assertAlmostEqual(r.rate_ratio, 4 / 3)
        with self.assertRaises(ValueError):
            replay_early(self.p, 190., 4., [1.], [], cutoff=np.nan)

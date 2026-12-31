import unittest
from dataclasses import replace

try:
    import numpy as np
    from learning.shoulder_profile import ShoulderProfile
    from learning.shoulder_replay import Reading
    from learning.shoulder_rolling import replay_rolling
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None


@unittest.skipIf(np is None, "numpy required")
class RollingTests(unittest.TestCase):
    def setUp(self):
        self.profile = ShoulderProfile(1, (180., 230.), (.5, .5), (1., 15.), .5, .3, .2)
        self.data = [Reading(100. + i, 1.6 + i, .1, angle, True)
                     for i, angle in enumerate([192., 194., 196., 199., 203., 207., 211.])]
        self.t = np.arange(0, 12.1, .01)

    def replay(self, data, t=None, duration=10.):
        return replay_rolling(self.profile, 190., duration, self.t if t is None else t, data)

    def test_updates_only_change_later_trajectory(self):
        full = self.replay(self.data)
        updates = [c for c in full.changes if c.reason == "update"]
        self.assertEqual(len(updates), 5)
        self.assertGreater(updates[-1].target, updates[0].target)
        for i, r in enumerate(self.data):
            times = np.r_[self.t[self.t < r.received], r.received]
            left = self.replay(self.data[:i], times)
            right = self.replay(self.data, times)
            for key in ("angle", "velocity", "acceleration", "outside"):
                np.testing.assert_array_equal(getattr(left, key), getattr(right, key))
            self.assertTrue(all(c.received <= r.received for c in right.changes))
        self.assertTrue(np.all(np.diff(full.angle) >= -1e-10))
        self.assertAlmostEqual(full.velocity[-1], 0.)
        self.assertAlmostEqual(full.angle[-1], full.angle[-2])

    def test_release_late_samples_and_short_command(self):
        baseline = self.replay(self.data[:4], duration=5.6)
        after = self.replay(self.data, duration=5.6)
        self.assertEqual(after.changes, baseline.changes)
        np.testing.assert_array_equal(after.angle, baseline.angle)
        short = self.replay(self.data, duration=3.)
        self.assertEqual(short.changes, ())
        np.testing.assert_array_equal(short.angle, self.profile.predict(190., 3., self.t)[0])

    def test_stale_returns_to_nominal_without_resetting_position(self):
        r = self.replay(self.data[:5])
        self.assertEqual(r.changes[-1].reason, "stale")
        self.assertAlmostEqual(r.changes[-1].received, 6.75)
        self.assertAlmostEqual(r.velocity[750], 2.)
        self.assertGreater(r.angle[750], self.profile.predict(190., 10., 7.5)[0])
        self.assertEqual(self.replay(self.data[:4] + self.data[5:]).changes[-1].reason, "stale")

    def test_invalid_and_out_of_order_break_the_window(self):
        last = self.data[4]
        for bad in [replace(last, valid=False), replace(last, measured=103.),
                    replace(last, angle=199.), replace(last, angle=197.),
                    replace(last, age_bound=.26), replace(last, angle=np.nan),
                    replace(last, measured=103.8), replace(last, angle=360.)]:
            with self.subTest(bad=bad):
                r = self.replay(self.data[:4] + [bad] + self.data[5:])
                self.assertEqual(len(r.changes), 3)
                self.assertEqual(r.changes[-1].target, 1.)
                self.assertNotEqual(r.changes[-1].reason, "update")
        with self.assertRaises(ValueError):
            self.replay(self.data[::-1])
        with self.assertRaises(ValueError):
            self.replay([replace(last, received=np.nan)])

    def test_grid_independence_derivatives_and_direction(self):
        self.profile = replace(self.profile, direction=-1, seconds_per_degree=(.6, .3))
        data = [replace(r, angle=380. - r.angle) for r in self.data]
        r = self.replay(data)
        self.assertTrue(np.all(r.velocity <= 0))
        self.assertTrue(r.outside[-1])
        self.assertTrue(any(c.extrapolated for c in r.changes))
        t = np.array([3.71, 4.72, 5.42, 8.84, 10.33])
        h = 1e-5
        l, m, u = [self.replay(data, t + e) for e in (-h, 0., h)]
        np.testing.assert_allclose(m.velocity, (u.angle - l.angle) / (2*h), atol=1e-6)
        np.testing.assert_allclose(m.acceleration, (u.velocity - l.velocity) / (2*h), atol=1e-6)
        np.testing.assert_allclose(m.angle, r.angle[np.rint(t*100).astype(int)])

    def test_fresh_window_after_gap(self):
        new = [replace(r, received=r.received+1., measured=r.measured+1.) for r in self.data[4:]]
        r = self.replay(self.data[:4] + new)
        self.assertEqual([c.reason for c in r.changes], ["update", "update", "stale", "update", "stale"])
        self.assertEqual(r.changes[3].received, new[-1].received)

    def test_old_samples_and_clock_shift_after_expiry(self):
        first = self.data[:4]
        ref = self.replay(first)
        for delta in (0., 3.5):
            late = [replace(r, received=r.received + 5., measured=r.measured + delta)
                    for r in self.data[:3]]
            replay = self.replay(first + late)
            self.assertEqual(replay.changes, ref.changes)
            np.testing.assert_array_equal(replay.angle, ref.angle)

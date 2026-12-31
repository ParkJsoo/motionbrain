import unittest

try:
    import numpy as np
    from learning.shoulder_context import ContextModel, ShoulderContext
    from learning.shoulder_plan import EdgeTrend, Pulse, fit_hold_band, fit_pulses, plan_hold
    from learning.shoulder_profile import ShoulderProfile
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None


@unittest.skipIf(np is None, "numpy required")
class ShoulderPlanTests(unittest.TestCase):
    def model(self, direction=1, density=(.5, .4, .3)):
        base = ShoulderProfile(direction, (190., 200., 210.), density, (2., 9.), .5, .3, .2)
        return ContextModel(base, (.5,) * 3, (0.,) * 3, (1.,) * 3, (-.2, .05, .05))

    def test_compare_command_only_and_angle_conditioned(self):
        pulse = Pulse(-1, 25, 350)
        model = fit_pulses([(pulse, 200., 199.), (pulse, 210., 208.), (pulse, 220., 217.)])
        r = model.predict(205., pulse)
        self.assertAlmostEqual(r.degrees, 203.5)
        self.assertAlmostEqual(r.command_only_degrees, 203.)
        self.assertFalse(r.outside)
        far = model.predict(240., pulse)
        self.assertTrue(far.outside)
        self.assertEqual(far.degrees, 237.)
        for other in (Pulse(1, 25, 350), Pulse(-1, 20, 350), Pulse(-1, 25, 500)):
            with self.assertRaises(ValueError):
                model.predict(205., other)

    def test_sparse_and_invalid_pulses(self):
        pulse = Pulse(1, 50, 650)
        model = fit_pulses([(pulse, 200., 201.), (pulse, 210., 213.)])
        self.assertEqual(model.predict(205., pulse).degrees, 207.)
        for bad in [(0, 20, 350), (1, 0, 100), (1, 50, 0), (1, 50, True)]:
            with self.assertRaises(ValueError):
                Pulse(*bad)
        for rows in [[], [(pulse, 200., 200.1)], [(pulse, 200., np.nan)],
                     [(pulse, 200., 201.), (Pulse(-1, 50, 650), 210., 208.)]]:
            with self.assertRaises(ValueError):
                fit_pulses(rows)

    def test_planned_stop_does_not_depend_on_sample_grid(self):
        scene = ShoulderContext(True, .4, .7)
        model = self.model()
        result = plan_hold(model, 200., scene, 3., [0., 1., 5.])
        self.assertEqual(result.context_used, (True, True, True))
        self.assertFalse(result.outside)
        self.assertEqual(result.trajectory[0], 200.)
        self.assertAlmostEqual(result.stop_deg, result.trajectory[-1])
        self.assertAlmostEqual(result.stop_deg, plan_hold(model, 200., scene, 3., []).stop_deg)
        self.assertGreater(plan_hold(model, 200., ShoulderContext(False), 3., []).stop_deg,
                           result.stop_deg)

    def test_unobserved_angles_and_reverse_motion(self):
        for sign in (-1, 1):
            model = self.model(sign, (.5, .4, .3) if sign > 0 else (.3, .4, .5))
            start = 200. + sign * 5
            t = np.linspace(0., 15., 301)
            p = plan_hold(model, start, ShoulderContext(), 12., t)
            ref = model.base.predict(start, 12., t)[0]
            self.assertTrue(p.outside)
            self.assertTrue((sign * np.diff(p.trajectory) >= -1e-10).all())
            inside = (ref >= 190.) & (ref <= 210.)
            np.testing.assert_allclose(p.trajectory[inside], ref[inside])
            self.assertGreater(sign * (p.stop_deg - ref[-1]), 0.)
            self.assertEqual(p.stop_deg, p.trajectory[-1])

    def test_bad_plan_and_constant_speed(self):
        model = self.model(density=(.5,) * 3)
        q = plan_hold(model, 205., ShoulderContext(), 12., [0., 1., 13.])
        self.assertAlmostEqual(q.stop_deg, 228.6)
        for start, duration in [(np.nan, 2.), (200., 0.), (200., np.inf)]:
            with self.assertRaises(ValueError):
                plan_hold(model, start, ShoulderContext(), duration, [])

    def test_boundary_continuity_on_both_sides(self):
        for sign in (-1, 1):
            model = self.model(sign, (.5, .4, .3) if sign > 0 else (.3, .4, .5))
            for edge in (190., 210.):
                estimates = [plan_hold(model, edge + offset, ShoulderContext(), 9., [1., 10.])
                             for offset in (-.01, 0., .01)]
                self.assertTrue(estimates[0 if edge == 190. else 2].outside)
                diff = np.diff([e.stop_deg for e in estimates])
                self.assertTrue(np.all((diff > 0) & (diff < .05)))
                for e in estimates:
                    self.assertAlmostEqual(e.stop_deg, e.trajectory[-1])

    def test_sweep_trend_only_after_crossing(self):
        scene = ShoulderContext()
        for sign in (1, -1):
            model = self.model(sign, (.5,) * 3)
            edge = 200. + sign * 10.
            # 구간별 속도 1, 2, 4, 8, 16. 중점 간 기울기는 2/3이다.
            angles = edge + sign * (2. ** np.arange(6))
            trend = EdgeTrend.from_sweep(model.base, range(6), angles)
            self.assertAlmostEqual(trend.slope, 2. / 3.)
            start = edge - sign * 4.
            t = np.linspace(0, 14, 141)
            ref = plan_hold(model, start, scene, 12., t)
            new = plan_hold(model, start, scene, 12., t, trend=trend)
            inside = sign * (ref.trajectory - edge) <= 0
            np.testing.assert_array_equal(new.trajectory[inside], ref.trajectory[inside])
            self.assertTrue(new.outside)
            self.assertGreater(sign * (new.stop_deg - ref.stop_deg), 0.)
            self.assertEqual(new.stop_deg, new.trajectory[-1])
            self.assertAlmostEqual(sign * (new.trajectory[90] - new.trajectory[80]), 4.)
            # 이미 제한 속도에 도달한 각도에서 시작해도 가속을 반복하지 않는다.
            far = plan_hold(model, edge + sign * 5., scene, 3., [], trend=trend)
            self.assertAlmostEqual(sign * (far.stop_deg - edge), 5. + 4. * 2.8)

    def test_edge_deceleration_and_constant_speed(self):
        model = self.model(1, (.5,) * 3)
        for k, speed in [(-1., 1.), (0., 2.), (1e-19, 2.)]:
            result = plan_hold(model, 210., ShoulderContext(), 8., [4., 5.],
                               trend=EdgeTrend(1, 210., k))
            self.assertAlmostEqual(np.diff(result.trajectory)[0], speed)
            self.assertTrue(result.outside)

    def test_invalid_sweep_and_mismatched_trend(self):
        model = self.model()
        t, a = list(range(6)), list(range(211, 217))
        for times, angles in [(t[:5], a[:5]), (t, a[:-1]), (t, a[::-1]), (t, [210.] + a[1:]),
                              (t, a[:-1] + [215.1]), (t, a[:-1] + [np.nan]),
                              (t[:-1] + [4], a), (t[:-1] + [np.inf], a)]:
            with self.assertRaises(ValueError):
                EdgeTrend.from_sweep(model.base, times, angles)
        for trend in (EdgeTrend(-1, 210., 1.), EdgeTrend(1, 211., 1.)):
            with self.assertRaises(ValueError):
                plan_hold(model, 200., ShoulderContext(), 4., [], trend=trend)

    def test_hold_band_matches_crossing_and_exit_in_both_directions(self):
        scene = ShoulderContext(True, .25, .75)
        t = np.array([0., 1., 2., 4., 5., 6., 7., 8., 9., 10., 11., 12.])
        delta = np.array([-2., 0., 2., 5., 7., 9., 11., 14., 17., 20., 23., 26.])
        for sign in (1, -1):
            model = self.model(sign)
            # 시작·종료 경계는 각각 센서 시각 1초와 6.5초에 통과한다.
            fitted, trend = fit_hold_band(model, scene, 200., t, 200. + sign * delta)
            self.assertIsNot(fitted, model)
            self.assertEqual(model.base.degrees, (190., 200., 210.))
            self.assertEqual(fitted.base.duration_range, model.base.duration_range)
            self.assertEqual(trend.slope, 0.)
            result = plan_hold(fitted, 200., scene, 8., [6., 7.], trend=trend)
            np.testing.assert_allclose(result.trajectory, 200. + sign * np.array([10., 13.]))
            self.assertTrue(result.outside)
            start = 200. - sign * 5.
            grid = np.arange(0., 4., .01)
            ref = plan_hold(model, start, scene, 5., grid)
            adjusted = plan_hold(fitted, start, scene, 5., grid, trend=trend)
            before = sign * (ref.trajectory - 200.) <= 0
            np.testing.assert_allclose(adjusted.trajectory[before], ref.trajectory[before])

    def test_hold_band_interpolates_entry_between_knots(self):
        model = self.model()
        a = np.arange(193., 225., 2.)
        t = (a - a[0]) / 2
        fitted, trend = fit_hold_band(model, ShoulderContext(), 196., t, a)
        self.assertAlmostEqual(fitted.base.seconds_per_degree[1], .44)
        result = plan_hold(fitted, 196., ShoulderContext(), 8., [7.5], trend=trend)
        self.assertAlmostEqual(result.trajectory[0], 210.)

    def test_hold_band_rejects_incomplete_or_inconsistent_recordings(self):
        model = self.model()
        a = np.arange(198., 224., 2.)
        t = np.arange(len(a), dtype=float)
        for entry, times, angles in [
                (190., t, a), (210., t, a), (200., [], []), (200., t, a[1:]),
                (200., t[2:], a[2:]), (200., t[:-1], a[:-1]),
                (200., t, a[::-1]), (200., t, np.r_[np.nan, a[1:]]),
                (200., np.r_[0., 0., t[2:]], a), (208., t, a),
                (200., t * .001, a)]:
            with self.assertRaises(ValueError):
                fit_hold_band(model, ShoulderContext(), entry, times, angles)

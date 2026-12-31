import unittest

try:
    import numpy as np
    from learning.shoulder_context import ContextModel, ShoulderContext
    from learning.shoulder_plan import Pulse, fit_pulses, plan_hold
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

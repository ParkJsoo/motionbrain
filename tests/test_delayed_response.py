import unittest

try:
    from learning.delayed_response import Motion, Trace, fit_response
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    Motion = None


@unittest.skipIf(Motion is None, "numpy required")
class DelayTests(unittest.TestCase):
    def trace(self, final, moment=0, reverse=None):
        motion = Motion(1., moment, reverse)
        return Trace(motion, (.1, .25, .5, .75, 1., 1.25, 1.5),
                     tuple(final * v for v in (0., 0., .25, .5, .75, 1., 1.)), final)

    def test_start_and_release_delay(self):
        sample = self.trace(-3)
        model = fit_response([sample, self.trace(-1)])
        self.assertAlmostEqual(model.delay, .25)
        self.assertAlmostEqual(model.tail, .25)
        self.assertEqual(model.endpoint(sample.motion), -2.)
        self.assertEqual(model.curve(sample.motion, [0., .75, 1.5]).tolist(), [0., -1., -2.])

    def test_unknown_direction_and_one_sided_support(self):
        known = self.trace(3, reverse=True)
        unknown = self.trace(1)
        model = fit_response([known, unknown])
        self.assertEqual(model.lost_degrees, 0.)
        self.assertEqual(model.endpoint(known.motion), model.endpoint(unknown.motion))

    def test_reversal_is_a_loss_for_either_sign(self):
        for sign in (-1, 1):
            a, b = self.trace(3 * sign, reverse=False), self.trace(sign, reverse=True)
            model = fit_response([a, b])
            self.assertAlmostEqual(model.lost_degrees, 1)
            self.assertAlmostEqual(model.endpoint(b.motion), 1.5 * sign)
            self.assertAlmostEqual(model.endpoint(self.trace(1).motion), 2 * sign)
            self.assertEqual(fit_response([a, b], reversal=False).lost_degrees, 0.)
        model = fit_response([self.trace(1, reverse=False), self.trace(3, reverse=True)])
        self.assertEqual(model.lost_degrees, 0.)

    def test_load_ablation(self):
        a, b = self.trace(1, -.5), self.trace(3, .5)
        model = fit_response([a, b])
        self.assertAlmostEqual(model.endpoint(b.motion), 2.5)
        self.assertEqual(fit_response([a, b], load=False).load_slope, 0.)

    def test_only_final_plateau_has_no_delay_information(self):
        trace = Trace(Motion(1., 0., None), (2., 3.), (1., 1.), 1.)
        with self.assertRaisesRegex(ValueError, "timing"):
            fit_response([trace, trace])

    def test_invalid_samples(self):
        for args in [(0., 0., True), (1., float("nan"), None), (1., 1., 1)]:
            with self.assertRaises(ValueError):
                Motion(*args)
        with self.assertRaises(ValueError):
            Trace(Motion(1., 0., None), (.2, .2), (1., 2.), 2.)
        with self.assertRaises(ValueError):
            fit_response([self.trace(-1), self.trace(1)])
        with self.assertRaises(ValueError):
            self.trace(0.)

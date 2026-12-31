import unittest

try:
    import numpy as np
    from learning.arm_response import calibrate, profiles, simulate, simulate_paths, trajectories
except ModuleNotFoundError as exc:
    if exc.name != "numpy":
        raise
    np = None

try:
    import mujoco
except ModuleNotFoundError:
    mujoco = None


@unittest.skipIf(np is None, "numpy required")
class ResponseTests(unittest.TestCase):
    def test_fit_excludes_evaluation(self):
        rows = [dict(motor=3, profile="short", fit=True, start=1, seconds=0.5, change=y)
                for y in [1, 2]]
        result = profiles(rows + [dict(fit=False)])
        self.assertEqual(result[(3, "short")].change(1, 0.5), 1.5)
        self.assertEqual(len(result), 1)

    def test_rate_with_duration_and_angle(self):
        model = calibrate([1, 2, 3], [1, 2, 1], [-1, -4, -3], prior=0)
        self.assertAlmostEqual(model.change(2.5, 4), -10)
        with self.assertRaises(ValueError):
            calibrate([1, 2], [0, 1], [0, 1])

    def test_integrated_motion(self):
        start, speed, n = trajectories([[0]*4]*2, [1, 2], [.35, .414], [-1, 3], .01)
        delta = np.degrees(speed * n[:, None] * .01)
        np.testing.assert_allclose(delta, [[0, -1, 0, 0], [0, 0, 3, 0]])
        for axis in ([0, 1], [2], [1.1, 2.0]):
            with self.assertRaises(ValueError):
                trajectories(start, axis, [.1, .2], [1, 2], .01)

    @unittest.skipIf(mujoco is None, "mujoco required")
    def test_parallel_readback(self):
        bodies = "".join(
            f'<body><joint name="j{i}"/><inertial pos="0 0 0" mass="1" '
            'diaginertia="0.001 0.001 0.001"/></body>' for i in range(4)
        )
        actuators = "".join(f'<velocity joint="j{i}" kv="2"/>' for i in range(4))
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><option gravity="0 0 0" integrator="implicitfast" timestep="0.01"/>'
            f'<worldbody>{bodies}</worldbody><actuator>{actuators}</actuator></mujoco>'
        )
        initial = [[0, -20, 30, 0]]*100
        result = simulate(model, initial, [1, 2]*50, [.1, .2]*50, [-3, 2]*50)
        np.testing.assert_allclose(result, [[0, -3, 0, 0], [0, 0, 2, 0]]*50, atol=1e-5)
        paths = np.array([[0.] * 5 + [1., 2.] + [2.] * 10,
                          [0.] * 8 + [-1.] + [-1.] * 8])
        traces = simulate_paths(model, initial[:2], [2, 1], paths)
        np.testing.assert_allclose(traces[:, :5], 0., atol=1e-9)
        np.testing.assert_allclose(traces[:, -1], [[0, 0, 2, 0], [0, -1, 0, 0]], atol=1e-5)
        with self.assertRaises(ValueError):
            simulate_paths(model, initial, [1] * 100, paths)
        model.actuator_gainprm[:, 0] = .01
        model.actuator_biasprm[:, 2] = -.01
        short = simulate(model, initial[:2], [1, 2], [.1, .1], [-3, 2])
        mixed = simulate(model, initial[:2], [1, 2], [.1, 1.], [-3, 2])
        np.testing.assert_allclose(short[0], mixed[0])
        model.opt.gravity[2] = -9.81
        with self.assertRaises(ValueError):
            simulate(model, initial, [1, 2]*50, [.1, .2]*50, [-3, 2]*50)

"""Run the real solver without a display or any policy artifact."""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import mujoco as mj
import numpy as np

from tools.arm_cell.evaluate_sorting import Capture, attempt, cases, compare
from tools.arm_cell.sorting import Trial, pose, trajectory, vote
from tools.arm_cell.sorting_world import ARMS, OPEN, PICK, model_xml


def images():
    side, near = np.zeros((1080, 1920, 3), np.uint8), np.zeros((240, 320, 3), np.uint8)
    side[570:700, 935:985] = near[88:152, 128:192] = [240, 12, 98]
    return side, near


class Sorting(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mj.MjModel.from_xml_string(model_xml())

    def trial(self, i=0):
        return Trial(self.model, list(cases())[i])

    def test_seeds_and_no_blind_close(self):
        self.assertEqual(len({case["seed"] for case in cases()}), 10)
        self.assertEqual(vote(*images(), None)["action"], "gripper/close")
        for index in range(2):
            def camera(trial, stage):
                pair = images()
                if stage == "observe_1":
                    pair[index][:] = 0
                return pair
            result = self.trial().run(camera, None)
            self.assertEqual((result["outcome"], result["executed"]), ("held", False))

    def test_policy_has_only_rgb_and_one_eligible_action(self):
        class Hold:
            @staticmethod
            def predict(side, near, *, eligible):
                assert side.size == (1920, 1080) and near.size == (320, 240)
                assert eligible == {"gripper/close"}
                return dict(action="hold", reason="unsupported")
        result = self.trial().run(lambda *_: images(), Hold())
        self.assertFalse(result["executed"])
        self.assertEqual(len(result["decisions"]), 2)
        self.assertFalse(compare({"a": result, "b": dict(decisions=[dict(images=[])]*2)}))

    def test_two_arms_and_bins(self):
        for i in (0, 3):
            trial = self.trial(i)
            result = trial.run(lambda *_: images(), None)
            self.assertEqual(result["outcome"], "sorted")
            self.assertEqual(result["landed"], trial.case["destination"])
            self.assertGreater(result["metrics"]["longestObservedHoldSeconds"], 3.)
            self.assertTrue(result["released"] and result["lifted"])

    def test_no_withdrawal_or_short_stability_never_pass(self):
        trial = self.trial()
        for stage, target, ramp, dwell in trajectory(trial.arm, "west"):
            if stage == "withdraw":
                target = pose(trial.arm, -.12, PICK)
            trial.run_stage(stage, target, ramp, dwell)
        self.assertEqual(trial.score.result(True)["outcome"], "withdrawal_failed")
        trial.score.stable_since = trial.score.ticks-499
        self.assertIsNone(trial.score.result(True)["landed"])

    def test_collision_and_zone_fault_are_both_preserved(self):
        trial = self.trial()
        for j, value in enumerate(pose(ARMS[1], 0, PICK)):
            trial.data.qpos[6+j] = value
        self.assertFalse(trial.run_stage("observe", pose(ARMS[0], 0, PICK), 1, 0))
        self.assertTrue(trial.score.collisions)

    def test_empty_drop_wrong_bin(self):
        for fault, expected in (("empty", "empty_grip"), ("drop", "dropped"), ("bin", "wrong_bin")):
            trial = self.trial()
            for stage, end, ramp, dwell in trajectory(trial.arm, "east"):
                if fault == "empty" or (fault == "drop" and stage == "retain"):
                    end[-1] = OPEN
                trial.run_stage(stage, end, ramp, dwell)
                if fault == "drop" and stage == "retain":
                    break
            self.assertEqual(trial.score.result(True)["outcome"], expected)

    def test_render_failure_preserves_observed_collision(self):
        def fail(trial, *_):
            trial.score.collisions.add(("arm_a", "arm_b"))
            trial.score.first_fault = "arm_collision"
            raise RuntimeError("camera")
        with TemporaryDirectory() as folder, patch.object(Trial, "run", fail):
            row = attempt(Path(folder)/"test", self.model, next(cases()), {}, None, {})
        self.assertEqual(row["outcome"], "unknown")
        self.assertEqual(row["collisions"], [("arm_a", "arm_b")])
        self.assertEqual(row["firstFault"], "arm_collision")

    def test_peer_intrusion_and_missing_samples_stop(self):
        trial = self.trial()
        trial.data.joint(ARMS[1]+"/base_yaw_joint").qpos[0] = 0
        self.assertFalse(trial.run_stage("observe", pose(ARMS[0], 0, PICK), 1, 0))
        self.assertEqual(trial.score.first_fault, "peer_in_zone")
        trial = self.trial()
        mj.mj_step(self.model, trial.data, nstep=2)
        with self.assertRaisesRegex(ValueError, "invalid_physics"):
            trial.score.sample(self.model, trial.data, "lift")

    def test_different_initial_state_rejects_cached_pair(self):
        capture = Capture(None, {"side": None}, {("observe_0", "side"): ((), None)})
        with self.assertRaisesRegex(ValueError, "initial_state"):
            capture(self.trial(), "observe_0")

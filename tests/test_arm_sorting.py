"""Run the real solver without a display or any policy artifact."""
from importlib.util import find_spec
import unittest
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

# The general ROS and firmware suites do not install the optional physics runtime.
if find_spec("mujoco") is None:
    raise unittest.SkipTest("MuJoCo is required for the sorting simulation")

import mujoco as mj
import numpy as np

from tools.arm_cell.evaluate_sorting import Capture, attempt, cases, compare
from tools.arm_cell.gazebo_result import FINGERS, PART, SUPPLY, WEST, assess, check
from tools.arm_cell.gazebo_sorting import build
from tools.arm_cell.sorting import Trial, pose, trajectory, vote
from tools.arm_cell.sorting_world import ARMS, OPEN, PICK, model_xml


def images():
    side, near = np.zeros((1080, 1920, 3), np.uint8), np.zeros((240, 320, 3), np.uint8)
    side[570:700, 935:985] = near[88:152, 128:192] = [240, 12, 98]
    return side, near


class GazeboCheck(unittest.TestCase):
    def test_generated_world(self):
        import xml.etree.ElementTree as ET
        with TemporaryDirectory() as temp:
            build(Path(temp))
            world = ET.parse(Path(temp)/"world.sdf").find("world")
        self.assertEqual(world.findtext("gravity"), "0 0 -9.81")
        for arm in ARMS:
            robot = world.find(f"model[@name='{arm}']")
            self.assertEqual(len(robot.findall("link/collision")), 17)
            self.assertEqual(robot.findtext("plugin/module_name"), "tools.arm_cell.sorting_initial")
        self.assertIsNotNone(world.find("model[@name='west']/link/collision"))

    def test_missing_release_sample_cannot_erase_verified_prefix_or_pass_full_run(self):
        frames, poses, contacts = [], [], []
        jaws = [next(iter(s)) for s in FINGERS]
        peer = pose(ARMS[1], 0, .123)
        peer[0] = 1.45
        t = 0
        q = pose(ARMS[0], 0, PICK)
        for stage, target, ramp, dwell in trajectory(ARMS[0], "west"):
            for dt in range(0, 2*(ramp+dwell), 2):
                if t % 20 == 0:
                    a = q+(target-q)*min(1., dt/(2*ramp))
                    frames.append(dict(at=t, stage=stage, joints={
                        name: dict(at=t, opposing=-v[-1], q=v.tolist()) for name, v in zip(ARMS, (a, peer))}))
                t += 2
            q = target
        for t in range(0, frames[-1]["at"]+1, 2):
            ns = t*1000000
            if t % 10 == 0:
                z = .107 if 3750 <= t < 12600 else .057
                poses.append(dict(ns=ns, position=[-.12 if t >= 10700 else 0, 0, z], rotation=[0, 0, 0, 1]))
            names = [SUPPLY] if t < 3750 else ([WEST] if t >= 12600 else [])
            if 1000 <= t < 13200:
                names.extend(jaws)
            contacts.append(dict(ns=ns, pairs=[[PART, n] for n in names]))
        self.assertEqual(assess(frames, poses, contacts)["outcome"], "placed_west")
        with TemporaryDirectory() as root:
            folder = Path(root)
            for name, data in (("frames", frames), ("poses", poses), ("contacts", contacts[1:-1])):
                (folder/(name+".json")).write_text(json.dumps(data))
            self.assertEqual(len(check(folder)["contactGapsNs"]), 2)
            shifted = [dict(row, ns=row["ns"]+2000000) for row in poses]
            (folder/"poses.json").write_text(json.dumps(shifted))
            self.assertEqual(check(folder)["poseGapsNs"], [])
        peer = frames[5]["joints"].pop("arm_b")
        with self.assertRaisesRegex(ValueError, "missing_arm"):
            assess(frames, poses, contacts)
        frames[5]["joints"]["arm_b"] = peer
        stale = frames[100]["joints"]["arm_a"]
        actual = stale["q"][-1]
        stale["q"][-1] = OPEN
        with self.assertRaisesRegex(ValueError, "arm_mismatch"):
            assess(frames, poses, contacts)
        stale["q"][-1] = actual
        self.assertTrue(assess(frames[:500], poses, contacts, hold_only=True)["sampledHoldSatisfied"])
        contacts.pop(6750)
        with self.assertRaisesRegex(ValueError, "stream_gap"):
            assess(frames, poses, contacts)
        self.assertTrue(assess(frames, poses, contacts, hold_only=True)["sampledHoldSatisfied"])
        contacts.pop(1400)
        with self.assertRaisesRegex(ValueError, "stream_gap"):
            assess(frames, poses, contacts, hold_only=True)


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

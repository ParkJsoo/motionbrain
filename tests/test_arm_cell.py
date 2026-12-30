"""Exercise the same state transitions as the isolated ROS supervisor."""
import unittest

from tools.arm_cell.cycle import ARMS, REST, Cycle, check_outcome


def pair(at, a=0., b=0.):
    return {arm: dict(stamp=at, q=[q, *REST]) for arm, q in zip(ARMS, (a, b))}


class ArmCell(unittest.TestCase):
    def setUp(self):
        self.c = Cycle()
        self.at = 0

    def step(self, *yaw):
        self.at += 20
        return self.c.step(self.at, pair(self.at, *yaw))

    def dwell(self, *yaw):
        for _ in range(7):
            self.assertEqual(self.step(*yaw), {})
        return self.step(*yaw)

    def prepare(self):
        self.assertEqual(self.dwell(), dict(arm_a=.28, arm_b=-.28))
        self.assertIsNone(self.c.owner)

    def inspect(self):
        self.prepare()
        self.step(.1, -.1)
        self.assertEqual(self.dwell(.28, -.28), dict(arm_a=.68))
        self.assertEqual(self.c.owner, "arm_a")

    def test_excursion_before_grant_interrupts_even_if_peer_returns(self):
        self.c = Cycle("arm_a")
        self.dwell()
        self.dwell(.28)
        self.assertEqual(self.c.phase, "inspect")
        with self.assertRaisesRegex(ValueError, "pose_changed_arm_b"):
            for dt, yaw in ((20, .04), (60, 0.)):
                self.c.check_wait_sample("prepare", "arm_b", pair(self.at + dt, .28, yaw)["arm_b"])

    def test_delayed_grant_requires_fresh_settled_pair(self):
        self.c = Cycle("arm_a")
        self.assertEqual(self.dwell(), {"arm_a": .28})
        now = self.at + 20
        self.assertTrue(self.c.can_publish("ready", now, pair(now)))
        self.assertFalse(self.c.can_publish("ready", now, pair(now, 0., .005)))
        self.assertFalse(self.c.can_publish("ready", now, pair(now, float("nan"))))
        self.assertFalse(self.c.can_publish("ready", now + 110, pair(now)))
        self.c.previous["arm_b"]["stamp"] -= 110
        self.assertFalse(self.c.can_publish("ready", now, self.c.previous))

    def test_exclusive_inspection_and_observed_returns(self):
        self.inspect()
        self.assertEqual(self.dwell(.68, -.28), dict(arm_a=0))
        self.assertEqual(self.c.owner, "arm_a")
        self.assertEqual(self.dwell(0., -.28), dict(arm_b=-.68))
        self.assertEqual(self.c.owner, "arm_b")
        self.assertEqual(self.dwell(0., -.68), dict(arm_b=0))
        self.assertEqual(self.c.owner, "arm_b")
        self.assertEqual(self.dwell(), {})
        self.assertEqual((self.c.phase, self.c.owner), ("complete", None))

    def test_serial_preparation_is_not_parallel(self):
        self.prepare()
        self.step(.28, 0)
        self.assertEqual(self.dwell(.28, -.28), {})
        self.assertEqual(self.c.reason, "no_overlap")

    def test_one_stale_sensor_blocks_release_and_recovery(self):
        self.inspect()
        a = pair(self.at, .28)["arm_a"]
        for i in range(1, 8):
            now = self.at + 20 * i
            self.assertEqual(self.c.step(now, {**pair(now, 0, -.28), "arm_a": a}), {})
        self.assertEqual((self.c.reason, self.c.owner), ("stale_arm_a", "arm_a"))
        with self.assertRaisesRegex(ValueError, "terminal"):
            self.step()

    def loss(self, mid, end, reverse=False):
        self.inspect()
        first = dict(at=self.at, phase="inspect_a", samples=pair(self.at, .28, -.28))
        for offset, stamp in [(100, mid), (140, end)]:
            samples = pair(self.at, .28, -.28)
            samples["arm_b"]["stamp"] += stamp
            if reverse:
                samples = dict(reversed(samples.items()))
            self.assertFalse(self.c.step(self.at + offset, samples))
        return [first, dict(at=self.at + 140, phase=self.c.phase, samples=samples)]

    def test_drop_requires_actual_loss_and_fresh_other_arm(self):
        frames = self.loss(100, 140)
        with self.assertRaises(ValueError):
            check_outcome("drop-a", self.c, frames, 0)
        check_outcome("drop-a", self.c, frames, 10)

    def test_both_stale_or_peer_gap_is_not_an_isolated_drop(self):
        for end, expected in [(0, "stale_both"), (140, "sequence_arm_b")]:
            for reverse in (False, True):
                self.setUp()
                frames = self.loss(0, end, reverse)
                self.assertEqual(self.c.reason, expected)
                with self.assertRaises(ValueError):
                    check_outcome("drop-a", self.c, frames, 10)

    def test_idle_arm_motion(self):
        self.inspect()
        self.step(.4, -.4)
        self.assertEqual((self.c.reason, self.c.owner), ("idle_motion_arm_b", "arm_a"))

    def test_goals_alone_cannot_advance(self):
        self.prepare()
        for _ in range(250):
            self.assertFalse(self.step())
        self.assertEqual(self.c.reason, "stage_timeout")

    def test_repeated_owner_cannot_hide_idle_motion(self):
        self.inspect()
        samples = pair(self.at + 20, .28, -.35)
        samples["arm_a"]["stamp"] = self.at
        self.assertFalse(self.c.step(self.at + 20, samples))
        self.assertEqual(self.c.reason, "idle_motion_arm_b")

    def test_position_excursion_resets_dwell_with_repeated_peer(self):
        self.inspect()
        self.dwell(.68, -.28)
        for _ in range(6):
            self.step(0., -.28)
        samples = pair(self.at + 20, .1, -.28)
        samples["arm_b"]["stamp"] = self.at
        self.at += 20
        self.assertFalse(self.c.step(self.at, samples))
        for _ in range(6):
            self.assertFalse(self.step(0., -.28))
        self.assertEqual(self.c.owner, "arm_a")

    def test_overlapping_sample_windows_required(self):
        self.prepare()
        for i in range(1, 6):
            readings = pair(self.at + i * 20)
            readings["arm_a"]["stamp"] = self.at
            self.c.step(self.at + i * 20, readings)
        readings = pair(self.at + 120, .01, -.01)
        readings["arm_a"]["stamp"] = self.at + 20
        self.c.step(self.at + 120, readings)
        self.assertEqual(self.c.phase, "prepare")
        self.assertFalse(self.c.overlap)

    def test_assignment_moves_only_the_selected_base(self):
        with self.assertRaises(ValueError):
            Cycle("unknown")
        for arm, sign in [("arm_a", 1), ("arm_b", -1)]:
            cycle = Cycle(arm)
            commands = []
            at = 0
            for angle in (0., .28, .68, 0.):
                for _ in range(8):
                    at += 20
                    values = (angle, 0.) if arm == "arm_a" else (0., -angle)
                    sent = cycle.step(at, pair(at, *values))
                    if sent:
                        commands.append(sent)
                        self.assertEqual(cycle.owner, arm)
            self.assertEqual(cycle.phase, "complete")
            self.assertEqual(commands, [{arm: sign*x} for x in (.28, .68, 0.)])

    def test_stream_errors(self):
        for issue in ("clock_gap", "invalid_arm_b", "sequence_arm_a"):
            c = Cycle()
            c.step(20, pair(20))
            samples = pair(40)
            if issue == "invalid_arm_b":
                samples["arm_b"]["q"][1] = float("nan")
            if issue == "sequence_arm_a":
                samples["arm_a"]["stamp"] = 19
            self.assertFalse(c.step(20 if issue == "clock_gap" else 40, samples))
            self.assertEqual(c.reason, issue)

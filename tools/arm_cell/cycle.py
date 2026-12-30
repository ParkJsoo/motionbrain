"""Deterministic two-fixture inspection cycle. No device or ROS dependencies."""
import math

ARMS = ("arm_a", "arm_b")
JOINTS = ("base_yaw_joint", "shoulder_pitch_joint", "elbow_pitch_joint",
          "wrist_pitch_joint", "gripper_joint")
REST = (.55, -.85, .30, .15)
TARGETS = {
    "ready": (0., 0.),
    "prepare": (.28, -.28),
    "inspect_a": (.68, -.28),
    "return_a": (0., -.28),
    "inspect_b": (0., -.68),
    "return_b": (0., 0.),
}
# Only the changed axes receive a command. Release and transfer require observed return.
NEXT = {
    "ready": ("prepare", None, ARMS),
    "prepare": ("inspect_a", "arm_a", ("arm_a",)),
    "inspect_a": ("return_a", "arm_a", ("arm_a",)),
    "return_a": ("inspect_b", "arm_b", ("arm_b",)),
    "inspect_b": ("return_b", "arm_b", ("arm_b",)),
    "return_b": ("complete", None, ()),
}


class Cycle:
    def __init__(self, selected=None):
        self.targets, self.transitions = TARGETS, NEXT
        self.selected = selected
        if selected is not None:
            if selected not in ARMS:
                raise ValueError("unknown_arm")
            def pose(yaw):
                return (yaw, 0.) if selected == "arm_a" else (0., -yaw)

            self.targets = {"ready": pose(0.), "prepare": pose(.28),
                            "inspect": pose(.68), "return": pose(0.)}
            self.transitions = {
                "ready": ("prepare", selected, (selected,)),
                "prepare": ("inspect", selected, (selected,)),
                "inspect": ("return", selected, (selected,)),
                "return": ("complete", None, ()),
            }
        self.phase = "ready"
        self.owner = self.reason = self.since = self.stable = None
        self.last = self.previous = None
        self.overlap = False

    def hold(self, reason):
        self.phase, self.reason = "held", reason
        return {}

    def check_wait_sample(self, before, arm, sample):
        # Check every callback. A later return must not mask an excursion during a grant.
        prev = self.previous[arm]
        target = self.targets[before][ARMS.index(arm)]
        stamp, q = sample["stamp"], sample["q"]
        if (not 0 <= stamp - prev["stamp"] <= 120
                or (stamp == prev["stamp"] and q != prev["q"]) or len(q) != 5
                or not all(abs(v - u) < .002 and abs(v - goal) <= .012
                           for v, u, goal in zip(q, prev["q"], (target, *REST)))):
            raise ValueError("pose_changed_" + arm)

    def can_publish(self, before, at, samples):
        """Recheck the original settled pose after the external grant delay."""
        if not 0 <= at - self.last <= 120:
            return False
        for arm in ARMS:
            if not -20 <= at - samples[arm]["stamp"] <= 120:
                return False
            try:
                self.check_wait_sample(before, arm, samples[arm])
            except ValueError:
                return False
        return True

    def step(self, at, samples):
        """Consume one sampled ROS clock and two independent stamped JointState readings (ms)."""
        if self.phase in ("complete", "held"):
            raise ValueError("terminal")
        if type(at) is not int or at < 0 or set(samples) != set(ARMS):
            return self.hold("invalid_frame")
        if self.last is not None and not 0 < at - self.last <= 120:
            return self.hold("clock_gap")
        if self.since is None:
            self.since = at
        if at - self.since >= 5000:
            return self.hold("stage_timeout")
        for arm in ARMS:
            sample = samples[arm]
            stamp, q = sample["stamp"], sample["q"]
            if (type(stamp) is not int or stamp < 0 or stamp > at + 20 or len(q) != 5
                    or not all(type(v) in (float, int) and math.isfinite(v) for v in q)):
                return self.hold("invalid_" + arm)
            if self.previous:
                prev = self.previous[arm]
                if not 0 <= stamp - prev["stamp"] <= 120 or (stamp == prev["stamp"] and q != prev["q"]):
                    return self.hold("sequence_" + arm)
        stale = [arm for arm in ARMS if at - samples[arm]["stamp"] > 120]
        if stale:
            return self.hold("stale_" + (stale[0] if len(stale) == 1 else "both"))
        self.last = at
        previous, self.previous = self.previous, samples
        targets = self.targets[self.phase]
        settled = True
        parallel = (self.phase == "prepare" and previous is not None
                    and min(s["stamp"] for s in previous.values()) >= self.since
                    and max(s["stamp"] for s in previous.values()) < min(s["stamp"] for s in samples.values()))
        for arm, target in zip(ARMS, targets):
            q = samples[arm]["q"]
            if previous:
                settled &= samples[arm]["stamp"] > previous[arm]["stamp"]
                delta = q[0] - previous[arm]["q"][0]
                parallel &= delta * target > 0 and abs(delta) >= .001
                settled &= all(abs(v - u) < .002 for v, u in zip(q, previous[arm]["q"]))
            else:
                parallel = settled = False
            settled &= all(abs(pos - goal) <= .012 for pos, goal in zip(q, (target, *REST)))
            if (self.owner and arm != self.owner
                    and any(abs(x - y) > .025 for x, y in zip(q, (target, *REST)))):
                return self.hold("idle_motion_" + arm)
        self.overlap |= parallel
        # Dwell on the slower sensor clock, never just the time since publication.
        now = min(s["stamp"] for s in samples.values())
        if not settled or now <= self.since:
            self.stable = None
            return {}
        if self.stable is None:
            self.stable = max(s["stamp"] for s in samples.values())
        if now - self.stable < 120:
            return {}
        if self.selected is None and self.phase == "prepare" and not self.overlap:
            return self.hold("no_overlap")
        self.stable, self.since = None, at
        self.phase, self.owner, changed = self.transitions[self.phase]
        return {arm: self.targets[self.phase][ARMS.index(arm)] for arm in changed}


def check_outcome(mode, cycle, frames, dropped):
    if mode == "normal" and cycle.phase == "complete" and dropped == 0:
        return
    if (mode == "drop-a" and cycle.phase == "held" and cycle.reason == "stale_arm_a"
            and cycle.owner == "arm_a" and dropped > 0):
        first = next(row for row in frames if row["phase"] == "inspect_a")
        last = frames[-1]
        peer = last["samples"]["arm_b"]
        if (last["samples"]["arm_a"] == first["samples"]["arm_a"]
                and peer["stamp"] > first["at"] and 0 <= last["at"] - peer["stamp"] <= 40
                and all(abs(x - y) <= .025 for x, y in zip(peer["q"], (-.28, *REST)))):
            return
    raise ValueError(cycle.reason or "unexpected_completion")

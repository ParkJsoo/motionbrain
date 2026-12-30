"""Assess the Gazebo cross-check from native contact/pose clocks and ROS joint feedback."""
import json
import math

import numpy as np

from learning.gazebo_contact import ContactMetrics, JAW_LINKS, OBJECT, object_bottom
from .sorting import trajectory
from .sorting_world import ARMS, BIN, HALF, HIGH, PICK, SIZE, TOP, pose

PART = OBJECT+"::object::object_contact"
SUPPLY = "supply::supply::supply"
WEST = "west::west::west"
FINGERS = [{f"arm_a::{link}::contact_visual_{i}" for i in (0, 2)} for link in JAW_LINKS.values()]
STAGES = ["close", "lift", "retain", "transfer", "lower", "release", "withdraw"]


def contacts_at(row):
    others = set()
    for pair in row["pairs"]:
        if len(pair) != 2 or pair.count(PART) != 1:
            raise ValueError("unexpected_pair")
        others.update(set(pair)-{PART})
    if others - {SUPPLY, WEST} - FINGERS[0] - FINGERS[1]:
        raise ValueError("unexpected_contact")
    return others


def window(rows, start, end, step):
    selected = [r for r in rows if start <= r["ns"] <= end]
    ticks = [r["ns"] for r in selected]
    if (not ticks or ticks[0]-start >= step or end-ticks[-1] >= step
            or any(b-a != step for a, b in zip(ticks, ticks[1:]))):
        raise ValueError("stream_gap")
    return {r["ns"]: r for r in selected}


def feedback(frames, hold_only):
    if not frames:
        raise ValueError("missing_feedback")
    transitions, previous = {}, {}
    peer = pose("arm_b", 0, HIGH)
    peer[0] = 1.45
    stages = list(trajectory("arm_a", "west"))
    deadline = sum(2*(r+d) for _, _, r, d in stages)
    last = None
    for frame in frames:
        t = frame["at"]
        if last is not None and not 0 < t-last <= 120:
            raise ValueError("invalid_feedback_gap")
        last = t
        elapsed = t-frames[0]["at"]
        start = pose("arm_a", 0, PICK)
        for stage, end, ramp, dwell in stages:
            if elapsed < 2*(ramp+dwell):
                expected = start+(end-start)*min(1., elapsed/(2*ramp))
                break
            elapsed -= 2*(ramp+dwell)
            start = end
        else:
            raise ValueError("unexpected_duration")
        if frame["stage"] != stage:
            raise ValueError("phase_mismatch")
        transitions.setdefault(stage, t*1000000)
        for arm, target in zip(ARMS, (expected, peer)):
            sample = frame["joints"].get(arm)
            if not sample or not -20 <= t-sample["at"] <= 120:
                raise ValueError("missing_arm")
            if arm in previous and not 0 < sample["at"]-previous[arm] <= 120:
                raise ValueError("stale_arm")
            previous[arm] = sample["at"]
            if (not all(abs(x-y) <= .012 for x, y in zip(sample["q"], target, strict=True))
                    or not abs(sample["opposing"]+sample["q"][-1]) <= .012):
                raise ValueError("arm_mismatch")
        if hold_only and stage == "transfer":
            break
    if (list(transitions) != (STAGES[:4] if hold_only else STAGES)
            or not hold_only and last-frames[0]["at"] < deadline-120):
        raise ValueError("incomplete_motion")
    return transitions


def assess(frames, poses, contacts, *, hold_only=False):
    transitions = feedback(frames, hold_only)
    start = transitions["close"]
    end = transitions["transfer"] if hold_only else frames[-1]["at"]*1000000
    if hold_only:
        transitions.update(lower=end+1, release=end+1, withdraw=end+1)
    points = window(poses, start, end, 10000000)
    touch = window(contacts, start, end, 2000000)
    metric = ContactMetrics(baseline_bottom=TOP, max_sample_gap=.011)
    placed = released = False
    stable = None
    for ns, row in touch.items():
        others = contacts_at(row)
        left, right = (bool(others & finger) for finger in FINGERS)
        if transitions["lift"] <= ns < transitions["release"]:
            if not (left and right):
                raise ValueError("lost_grip")
            if ns >= transitions["retain"] and SUPPLY in others:
                raise ValueError("premature_support")
            if transitions["lower"] <= ns:
                placed = WEST in others
            elif WEST in others:
                raise ValueError("premature_support")
        if transitions["release"] <= ns and (WEST not in others or SUPPLY in others):
            raise ValueError("landing_lost")
        if transitions["release"] <= ns < transitions["withdraw"] and others == {WEST}:
            released = True
        if ns >= transitions["withdraw"] and others != {WEST}:
            raise ValueError("withdraw_contact")
    stable_start = max(points)-1000000000
    for ns, sample in points.items():
        if ns not in touch:
            raise ValueError("unmatched_pose")
        others = contacts_at(touch[ns])
        left, right = (bool(others & finger) for finger in FINGERS)
        p, q = sample["position"], sample["rotation"]
        bottom = object_bottom(p, q, SIZE)
        if transitions["lift"] <= ns <= transitions["transfer"]:
            metric.add(at=ns/1e9, bottom=bottom, left_object=left, right_object=right,
                       table_object=bool(others.intersection((SUPPLY, WEST))))
        if not hold_only and ns >= stable_start:
            # Require an upright, stationary prism and full footprint inside the west bin.
            if (ns < transitions["withdraw"] or abs(bottom-TOP) > .002 or math.hypot(*q[:2]) > .01
                    or max(abs(p[0]+BIN), abs(p[1])) + math.dist((0, 0), SIZE[:2])/2 + .001 > HALF):
                raise ValueError("outside_or_tilted")
            if stable is None:
                stable = (p, q)
            if math.dist(stable[0], p) > .001 or abs(np.dot(stable[1], q)) < .9999:
                raise ValueError("unstable")
    if not metric.result()["sampledHoldSatisfied"]:
        raise ValueError("hold_not_verified")
    if hold_only:
        return metric.result()
    if not (placed and released):
        raise ValueError("incomplete_evidence")
    return dict(outcome="placed_west", poseSamples=len(points), contactSamples=len(touch),
                rosFrames=len(frames), metrics=metric.result())


def check(folder, *, clean=True):
    frames, poses, contacts = (json.loads((folder/(name+".json")).read_bytes())
                               for name in ("frames", "poses", "contacts"))
    try:
        if not clean:
            raise ValueError("unclean_exit")
        return assess(frames, poses, contacts)
    except ValueError as exc:
        # Preserve the first incomplete interval. A verified prefix never promotes the full run.
        result = dict(outcome="not_verified", reason=str(exc))
        try:
            result["throughRetention"] = assess(frames, poses, contacts, hold_only=True)
        except ValueError:
            pass
        for name, stream, step in (("pose", poses, 10000000), ("contact", contacts, 2000000)):
            times = [r["ns"] for r in stream if frames and frames[0]["at"]*1000000 <= r["ns"] <= frames[-1]["at"]*1000000]
            if frames:
                start, end = frames[0]["at"]*1000000, frames[-1]["at"]*1000000
                if not times or times[0]-start >= step:
                    times.insert(0, start-step)
                if end-times[-1] >= step:
                    times.append(end+step)
            result[name+"GapsNs"] = [(a, b) for a, b in zip(times, times[1:]) if b-a != step]
        return result

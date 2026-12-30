"""Offline workcell. Only paired RGB reaches a decision, never the pose or contact stream."""
from hashlib import sha256

import cv2
import mujoco as mj
import numpy as np
from PIL import Image

from learning.gazebo_contact import ContactMetrics, object_bottom
from learning.pink_prism_height import _pink_mask
from .sorting_world import (ARMS, BIN, CLOSE, DT, HALF, HIGH, JAW_LINKS, JOINTS,
                            OPEN, PICK, SIDES, SIZE, TOP, pose, reset)


def vote(side, near, policy):
    if policy is not None:
        result = policy.predict(Image.fromarray(side), Image.fromarray(near), eligible={"gripper/close"})
        return {k: result[k] for k in ("action", "reason", "detail") if k in result}
    # The fixed side camera sees two patches when a finger crosses the prism.
    masks = [_pink_mask(view) for view in (side, near)]
    (x, y, w, h), (u, v, a, b) = boxes = [cv2.boundingRect(mask) for mask in masks]
    if not (35 <= w <= 61 and 110 <= h <= 160 and abs(x+w/2-960) <= 14
            and abs(y+h/2-636) <= 16 and cv2.countNonZero(masks[0]) >= .55*w*h):
        reason = "side_uncertain"
    elif not (52 <= a <= 80 and 52 <= b <= 80 and cv2.countNonZero(masks[1]) >= .8*a*b
              and abs(u+a/2-160) <= 14 and abs(v+b/2-120) <= 14):
        reason = "near_uncertain"
    else:
        return dict(action="gripper/close", reason="aligned", boxes=boxes)
    return dict(action="hold", reason=reason, boxes=boxes)


def trajectory(arm, destination):
    x = BIN * SIDES[destination]
    # Interpolate commanded positions, then let the position servos settle.
    for stage, end, ramp, dwell in (
            ("close", pose(arm, 0, PICK, CLOSE), 500, 1250),
            ("lift", pose(arm, 0, HIGH, CLOSE), 650, 250),
            ("retain", pose(arm, 0, HIGH, CLOSE), 1, 1600),
            ("transfer", pose(arm, x, HIGH, CLOSE), 850, 250),
            ("lower", pose(arm, x, PICK, CLOSE), 800, 250),
            ("release", pose(arm, x, PICK, OPEN), 500, 1100),
            ("withdraw", pose(arm, x, HIGH, OPEN), 800, 500)):
        yield stage, end, ramp, dwell


class Evidence:
    """Accumulate every solver step. A missing sample invalidates the attempt."""
    def __init__(self, model, arm, destination):
        self.arm, self.destination = arm, destination
        self.names = [model.geom(i).name for i in range(model.ngeom)]
        self.jaws = tuple(arm+"/"+link+"_" for link in JAW_LINKS.values())
        # Conservative world AABB of every collision primitive on the unassigned arm.
        peer = next(a for a in ARMS if a != arm)
        self.peer = [i for i, name in enumerate(self.names) if name.startswith(peer+"/") and model.geom_contype[i]]
        self.bounds = model.geom_aabb[self.peer, 3:]
        self.metric = ContactMetrics(baseline_bottom=TOP, hold_seconds=3., max_sample_gap=DT*1.1)
        self.ticks = 0
        self.stable_since = None
        self.withdrawn = False
        self.collisions = set()
        self.targets = {name: pose(arm, BIN*sign, HIGH) for name, sign in SIDES.items()}
        self.placed = False
        self.first_fault = self.landed = None
        self.lifted = self.dropped = self.released = self.pinched = False
        self.contact = set()
        self.bottom = 0.

    def sample(self, model, data, stage):
        self.ticks += 1
        if (abs(data.time - self.ticks*DT) > 1e-7 or not np.isfinite(data.qpos).all()
                or not np.isfinite(data.qvel).all() or data.warning.number.any()):
            raise ValueError("invalid_physics_sample")
        q = data.qpos[:12]
        limits = model.jnt_range[:12]
        if (np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])
                or max(abs(q[4]+q[5]), abs(q[10]+q[11])) > .012):
            self.first_fault = "joint_limit_or_coupling"
        extent = (np.abs(data.geom_xmat[self.peer].reshape(-1, 3, 3)) @ self.bounds[..., None])[:, :, 0]
        if np.any(np.all(np.abs(data.geom_xpos[self.peer, :2]) - extent[:, :2] <= (.18, .075), axis=1)):
            self.first_fault = self.first_fault or "peer_in_zone"
        self.contact = set()
        force = np.zeros(6)
        for i, contact in enumerate(data.contact):
            a, b = (self.names[j] for j in contact.geom)
            if "part" not in (a, b):
                self.collisions.add((a, b))
                self.first_fault = self.first_fault or "arm_collision"
                continue
            other = b if a == "part" else a
            if "/" in other and (not other.startswith(self.jaws) or stage == "observe"):
                self.collisions.add((a, b))
                self.first_fault = self.first_fault or "unexpected_contact"
            mj.mj_contactForce(model, data, i, force)
            if force[0] > 0:
                self.contact.add(other)
        left, right = (any(name.startswith(jaw) for name in self.contact) for jaw in self.jaws)
        supports = {name for name in self.contact if "/" not in name}
        pos = data.body("part").xpos
        quat = data.body("part").xquat
        self.bottom = object_bottom(pos.tolist(), [*quat[1:].tolist(), float(quat[0])], SIZE)
        self.metric.add(at=data.time, bottom=self.bottom, left_object=left, right_object=right,
                        table_object=bool(supports))
        if self.bottom < TOP-.005 or abs(pos[0]) > .18 or abs(pos[1]) > .075:
            self.first_fault = self.first_fault or "escaped"
        if stage == "close" and left and right:
            self.pinched = True
        if stage == "lift" and self.pinched and left and right and not supports and self.bottom >= TOP+.01:
            self.lifted = True
        if self.lifted and stage in ("lift", "retain", "transfer", "lower"):
            if not (left and right) or (stage != "lower" and supports):
                self.dropped = True
        if stage == "lower":
            self.placed = bool(supports.intersection(SIDES)) and left and right
        if stage == "release" and not (left or right):
            self.released = True
        # Success requires full footprint containment and sustained floor support after withdrawal.
        if stage == "withdraw":
            radius = np.abs(data.body("part").xmat.reshape(3, 3)) @ (np.array(SIZE)/2)
            landed = next((name for name, sign in SIDES.items() if supports == {name}
                           and abs(pos[0]-BIN*sign)+radius[0] <= HALF and abs(pos[1])+radius[1] <= HALF
                           and not (left or right) and abs(self.bottom-TOP) <= .002
                           and np.linalg.norm(data.joint("free").qvel) < .01), None)
            if not landed or landed != self.landed:
                self.stable_since = self.ticks if landed else None
            self.landed = landed
            start = 6*ARMS.index(self.arm)
            self.withdrawn = bool(landed and np.all(np.abs(q[start:start+5]-self.targets[landed])
                                                    <= (.012, .012, .012, .012, .025))
                                  and abs(q[start+5]+OPEN) <= .025
                                  and np.max(np.abs(data.qvel[start:start+6])) < .04)

    def result(self, executed):
        metric = self.metric.result()
        landed = self.landed if self.stable_since is not None and (self.ticks-self.stable_since)*DT >= 1 else None
        if self.first_fault:
            outcome = self.first_fault
        elif not executed:
            outcome = "held"
        elif not self.lifted:
            outcome = "empty_grip"
        elif self.dropped:
            outcome = "dropped"
        elif not self.placed:
            outcome = "unsupported_release"
        elif not metric["sampledHoldSatisfied"]:
            outcome = "short_hold"
        elif not self.released:
            outcome = "release_failed"
        elif not landed:
            outcome = "unstable"
        elif not self.withdrawn:
            outcome = "withdrawal_failed"
        else:
            outcome = "sorted" if landed == self.destination else "wrong_bin"
        return dict(outcome=outcome, executed=executed, lifted=self.lifted, released=self.released,
                    dropped=self.dropped, landed=landed, withdrawn=self.withdrawn,
                    collisions=sorted(self.collisions), metrics=metric)


class Trial:
    def __init__(self, model, case, record=None):
        self.model, self.case, self.record = model, case, record
        self.executed = False
        self.arm = case["arm"]
        self.data = reset(model, self.arm, case["offset"])
        self.controls = [model.actuator(self.arm+"/"+j).id for j in JOINTS]
        self.score = Evidence(model, self.arm, case["destination"])

    def run_stage(self, name, target, ramp, dwell):
        data = self.data
        indexes = self.controls
        start = data.ctrl[indexes].copy()
        for i in range(ramp + dwell):
            data.ctrl[indexes] = start + (target-start)*min(1., (i+1)/ramp)
            mj.mj_step(self.model, data)
            # mj_step integrates qpos last. Recompute transforms and forces at that same instant.
            mj.mj_forward(self.model, data)
            self.score.sample(self.model, data, name)
            if self.record:
                self.record(name, data, self.score)
            if self.score.first_fault:
                return False
        return True

    def run(self, camera, policy):
        decisions = []
        for n in range(2):
            if not self.run_stage("observe", pose(self.arm, 0, PICK), 1, 199 if n == 0 else 19):
                return dict(decisions=decisions, **self.score.result(False))
            pair = camera(self, "observe_"+str(n))
            decision = vote(*pair, policy)
            decisions.append(dict(at=self.data.time, images=[sha256(v.tobytes()).hexdigest() for v in pair],
                                  **decision))
        if any(d["action"] != "gripper/close" for d in decisions):
            return dict(decisions=decisions, **self.score.result(False))
        self.executed = True
        for args in trajectory(self.arm, self.case["destination"]):
            ok = self.run_stage(*args)
            camera(self, args[0])
            if not ok:
                break
        return dict(decisions=decisions, **self.score.result(True))

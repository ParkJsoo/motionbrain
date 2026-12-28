"""Causal, offline association for one upright pink pillar in a robot workspace."""
from dataclasses import replace
import math

import cv2
import numpy as np

from learning.pink_prism_height import _pink_mask
from learning.robot_yolo import CLASSES, SIZE
from learning.yolo_tracking import Box, iou, propagate

NS = 1_000_000_000
YOLO_PRIORITY = .90
CUTOFF = .65
RECOVERY_CUTOFF = .55
GRIPPER_CONFIRM_NS = 500_000_000


def supported(bgr, box):
    """Check color inside a confident box without merging nearby fingers into it."""
    # The decoder returns float32 scores as Python floats.
    if (box.score < float(np.float32(YOLO_PRIORITY)) or not .18 <= box.w / box.h <= .50
            or min(box.x, box.y) <= 0 or max(box.x + box.w, box.y + box.h) >= SIZE):
        return False
    left, right = int(box.x), math.ceil(box.x + box.w)
    top, bottom = int(box.y), math.ceil(box.y + box.h)
    mask = _pink_mask(cv2.cvtColor(bgr[top:bottom, left:right], cv2.COLOR_BGR2RGB))
    return cv2.countNonZero(mask) >= .45 * mask.size


def localize(bgr, proposal):
    """Measure the current pink silhouette near a YOLO or flow proposal.

    A jaw can divide one pillar into two vertically aligned patches. Reject
    edge truncation, ambiguous shapes and small highlights on the arm.
    """
    x, y, w, h = proposal.x, proposal.y, proposal.w, proposal.h
    left, top = max(0, int(x - .8*w)), max(0, int(y - .5*h))
    right, bottom = min(SIZE, math.ceil(x + 1.8*w)), min(SIZE, math.ceil(y + 1.5*h))
    mask = _pink_mask(cv2.cvtColor(bgr[top:bottom, left:right], cv2.COLOR_BGR2RGB))
    stats = cv2.connectedComponentsWithStats(mask)[2][1:]
    parts = [(int(a), int(b), int(a+c), int(b+d), int(area)) for a, b, c, d, area in stats
             if area >= .025*w*h and c >= .20*w and d >= .10*h]
    if not 1 <= len(parts) <= 2:
        return None
    if len(parts) == 2:
        a, b = sorted(parts, key=lambda p: p[1])
        overlap = min(a[2], b[2]) - max(a[0], b[0])
        if overlap < .40 * min(a[2]-a[0], b[2]-b[0]) or not -.1*h <= b[1]-a[3] <= .3*h:
            return None
    x0, y0 = min(p[0] for p in parts), min(p[1] for p in parts)
    x1, y1 = max(p[2] for p in parts), max(p[3] for p in parts)
    if not (0 < x0 < x1 < mask.shape[1] and 0 < y0 < y1 < mask.shape[0]):
        return None
    box = Box(CLASSES[0], left+x0, top+y0, x1-x0, y1-y0, proposal.score)
    if (not .18 <= box.w / box.h <= .50 or not .7*h <= box.h <= 1.45*h
            or sum(p[4] for p in parts) < .45*box.w*box.h or iou(box, proposal) < .25):
        return None
    return box


def select_pillar(bgr, detections, prefer_yolo):
    """Do not choose between distinct, plausible pink objects by score alone."""
    candidates = []
    for d in detections:
        if prefer_yolo and supported(bgr, d):
            candidates.append((d, 'yolo'))
        elif (box := localize(bgr, d)) is not None:
            candidates.append((box, 'yolo_color'))
    if candidates:
        best, source = max(candidates, key=lambda pair: (pair[1] == 'yolo', pair[0].score))
        if all(iou(best, box) >= .7 for box, _ in candidates):
            return best, source
    return None, 'ambiguous_or_rejected' if detections else 'missing'


class PillarTracker:
    """One instance per stream. The gripper always comes directly from YOLO."""

    def __init__(self, max_gap_seconds=.5, *, use_flow=True, prefer_yolo=True, recover=False):
        if not math.isfinite(max_gap_seconds) or max_gap_seconds < 0:
            raise ValueError('invalid gap limit')
        self.max_gap_seconds = max_gap_seconds
        self.use_flow = use_flow
        self.prefer_yolo = prefer_yolo
        self.recover = recover
        self.gripper_anchor = self.gripper_ns = self.last_gripper = None
        self.gripper_since = None
        self.last_index = self.last_ns = self.last_detection_ns = None
        self.previous = self.active = None

    def step(self, index, seconds, bgr, detections):
        if (type(index) is not int or index < 0 or type(seconds) not in (float, int)
                or not math.isfinite(seconds) or seconds < 0):
            raise ValueError('invalid frame index or timestamp')
        # Subtract rounded timestamps so inclusive limits survive decimal input.
        now_ns = round(seconds * NS)
        if self.last_index is not None and (index <= self.last_index or now_ns <= self.last_ns):
            raise ValueError('expected increasing frame index and timestamp')
        if bgr.shape != (SIZE, SIZE, 3) or bgr.dtype != np.uint8:
            raise ValueError('expected 640x640 uint8 BGR')
        pillars, others = [], []
        for d in detections:
            if (d.label not in CLASSES or d.score is None or min(d.x, d.y) < 0
                    or max(d.x + d.w, d.y + d.h) > SIZE):
                raise ValueError('invalid YOLO detection')
            (pillars if d.label == CLASSES[0] else others).append(d)

        adjacent = (self.last_index is not None and index == self.last_index + 1
                    and now_ns - self.last_ns <= 350_000_000)
        if self.recover:
            # Only inspect the lower score band for a class missing at the normal cutoff.
            pillars = ([b for b in pillars if b.score >= CUTOFF] or
                       [b for b in pillars if b.score >= RECOVERY_CUTOFF])
            strong = [b for b in others if b.score >= CUTOFF]
            if strong:
                # A single false detection (e.g. a wristwatch) must not seed recovery.
                if not (adjacent and len(strong) == 1 and self.gripper_anchor is not None
                        and self.gripper_ns == self.last_ns
                        and iou(strong[0], self.gripper_anchor) >= .5):
                    self.gripper_since = now_ns
                self.gripper_anchor = strong[0] if len(strong) == 1 else None
                self.gripper_ns = now_ns
                others = strong
            else:
                # No color test for the jaw. Do not chain weak detections as new anchors.
                matches = []
                if (adjacent and self.gripper_anchor is not None
                        and self.gripper_ns - self.gripper_since >= GRIPPER_CONFIRM_NS
                        and now_ns - self.gripper_ns <= round(self.max_gap_seconds * NS)):
                    matches = [b for b in others if b.score >= RECOVERY_CUTOFF
                               and iou(b, self.gripper_anchor) >= .5
                               and iou(b, self.last_gripper) >= .5]
                others = matches if len(matches) == 1 else []
                if not others:
                    self.gripper_anchor = None
            self.last_gripper = others[0] if len(others) == 1 else None

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if self.use_flow else None
        box, source = select_pillar(bgr, pillars, self.prefer_yolo)
        if self.recover and box is not None and box.score < CUTOFF:
            # A new color measurement can bridge a run of weak detections,
            # but cannot start a track or renew the optical-flow timeout.
            if adjacent and self.active is not None and iou(box, self.active) >= .5:
                source = 'weak_color'
            else:
                box, source = None, 'ambiguous_or_rejected'
        elif box is not None:
            self.last_detection_ns = now_ns
        else:
            if (not pillars and self.active is not None and adjacent
                    and now_ns - self.last_detection_ns <= round(self.max_gap_seconds * NS)):
                moved = propagate(self.previous, gray, self.active) if self.use_flow else self.active
                if moved is not None:
                    box = localize(bgr, moved)
                    if box is not None and iou(box, moved) >= .5:
                        box = replace(box, score=None)
                        source = 'flow_color' if self.use_flow else 'local_color'
                    else:
                        box = None
        self.last_index, self.last_ns = index, now_ns
        self.previous, self.active = gray, box
        return ([box] if box is not None else []) + others, source

"""Frame-ordered observations only. No camera, actuator or command interface."""
from dataclasses import dataclass, replace
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class Box:
    label: str
    x: float
    y: float
    w: float
    h: float
    score: float | None = None

    def __post_init__(self):
        if not all(map(math.isfinite, (self.x, self.y, self.w, self.h))) or min(self.w, self.h) <= 0:
            raise ValueError('invalid box')
        if self.score is not None and not 0 <= self.score <= 1:
            raise ValueError('invalid confidence')


def iou(a, b):
    w = min(a.x + a.w, b.x + b.w) - max(a.x, b.x)
    h = min(a.y + a.h, b.y + b.h) - max(a.y, b.y)
    overlap = max(0., w) * max(0., h)
    return overlap / (a.w * a.h + b.w * b.h - overlap)


def match(left, right, threshold):
    """Greedy one-to-one assignment, descending IoU then stable indices."""
    candidates = [(-iou(a, b), i, j) for i, a in left.items()
                  for j, b in right.items() if a.label == b.label]
    pairs, used = {}, set()
    for negative, i, j in sorted(candidates):
        if -negative < threshold:
            break
        if i not in pairs and j not in used:
            pairs[i] = j
            used.add(j)
    return pairs


def propagate(previous, current, box):
    """Translate one box only when sufficient image features agree in both directions."""
    height, width = current.shape
    x, y = int(box.x + .15 * box.w), int(box.y + .10 * box.h)
    roi = previous[y:int(box.y + .90 * box.h), x:int(box.x + .85 * box.w)]
    if min(roi.shape) < 8:
        return None
    points = cv2.goodFeaturesToTrack(roi, maxCorners=32, qualityLevel=.01, minDistance=4)
    if points is None or len(points) < 4:
        return None
    points += (x, y)
    # A 21-pixel window at level 2 covers 84 original pixels. Keep the
    # coarsest search near the target on small boxes close to frame edges.
    options = dict(winSize=(21, 21), maxLevel=1 if min(box.w, box.h) < 84 else 2)
    moved, ok, _ = cv2.calcOpticalFlowPyrLK(previous, current, points, None, **options)
    returned, back, _ = cv2.calcOpticalFlowPyrLK(current, previous, moved, None, **options)
    valid = (ok & back).ravel().astype(bool)
    valid &= np.linalg.norm((returned - points).reshape(-1, 2), axis=1) <= 1.5
    offsets = (moved - points).reshape(-1, 2)[valid]
    if len(offsets) < 4:
        return None
    residual = np.linalg.norm(offsets - np.median(offsets, axis=0), axis=1)
    inliers = offsets[residual <= 3.]
    if len(inliers) < max(4, len(points) / 4, len(offsets) / 2):
        return None
    dx, dy = map(float, np.median(inliers, axis=0))
    if abs(dx) > box.w / 2 or abs(dy) > box.h / 2:
        return None
    x, y = box.x + dx, box.y + dy
    x0, y0 = max(x, 0.), max(y, 0.)
    w, h = min(width, x + box.w) - x0, min(height, y + box.h) - y0
    if w < 8 or h < 8:
        return None
    return replace(box, x=x0, y=y0, w=w, h=h, score=None)


class Tracker:
    """One instance per sequence. A detector miss ends the ID immediately."""

    def __init__(self):
        self.last_index = None
        self.last_detection = None
        self.previous = None
        self.active = {}
        self.next_id = 1

    def step(self, index, gray, detections):
        # None means skipped inference. An empty list means a real detector miss.
        if self.last_index is not None and index <= self.last_index:
            raise ValueError('frames must be strictly increasing')
        if gray.ndim != 2 or gray.dtype != np.uint8:
            raise ValueError('expected grayscale frame')
        continuous = (self.last_index is not None and index == self.last_index + 1
                      and self.previous.shape == gray.shape)
        previous = self.active if continuous else {}
        if detections is None:
            if self.last_detection is None or index - self.last_detection >= 8 or not continuous:
                raise ValueError('new detection required')
            active = {i: moved for i, box in previous.items()
                      if (moved := propagate(self.previous, gray, box)) is not None}
        else:
            current = dict(enumerate(detections))
            ids = match(current, previous, .30)
            active = {}
            for j, box in current.items():
                if j not in ids:
                    ids[j] = self.next_id
                    self.next_id += 1
                active[ids[j]] = box
            self.last_detection = index
        self.last_index, self.previous, self.active = index, gray.copy(), active
        return dict(active)

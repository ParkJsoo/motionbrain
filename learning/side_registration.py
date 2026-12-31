"""외부 카메라의 고정 베이스와 전완을 각각 맞추는 측면 관측 전용 도구."""

import math

import cv2
import numpy as np


def _fit(matches, source, target, mask):
    selected = [(m.queryIdx, m.trainIdx) for m in matches if mask[m.queryIdx]]
    if len(selected) < 10:
        return None
    a, b = np.array(selected).T
    matrix, good = cv2.estimateAffinePartial2D(
        source[a], target[b], method=cv2.RANSAC, ransacReprojThreshold=4
    )
    if matrix is None or not np.isfinite(matrix).all():
        return None
    valid = good.ravel().astype(bool)
    spread = source[a[valid]]
    if (len(np.unique(b[valid])) < 10 or valid.mean() < 0.25
            or np.linalg.norm(np.ptp(spread, axis=0)) < 150
            or not 0.80 <= np.linalg.norm(matrix[:, 0]) <= 1.20):
        return None
    return matrix


def _features(rgb):
    detector = cv2.SIFT_create(contrastThreshold=0.022)
    points, descriptors = detector.detectAndCompute(
        cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), None
    )
    return np.array([p.pt for p in points], dtype=np.float32), descriptors


class SideRegistration:
    """1080p RGB 기준 사진 한 장, 어깨·팔꿈치·손목 좌표와 고정 영역을 사용한다.

    반환값은 영상 투영치다. 시점 변화가 작은 측면 영상 전용이며 깊이와
    축 회전은 구하지 않는다. CRAVES의 팔 위치가 크게 다르면 보류한다.
    """

    def __init__(self, rgb, joints, base_box, radius=86):
        self.shape = rgb.shape
        self.joints = np.asarray(joints, dtype=float)
        if self.shape != (1080, 1920, 3) or self.joints.shape != (3, 2):
            raise ValueError("1080p RGB and three joint centers required")
        self.source, self.descriptors = _features(rgb)
        if self.descriptors is None or not np.isfinite(self.joints).all():
            raise ValueError("invalid reference")
        x, y = self.source.T
        left, top, right, bottom = base_box
        self.base = (left <= x) & (x <= right) & (top <= y) & (y <= bottom)
        _, elbow, wrist = self.joints
        axis = wrist - elbow
        if np.min(np.linalg.norm(np.diff(self.joints, axis=0), axis=1)) < 1:
            raise ValueError("degenerate arm")
        u = (self.source - elbow) @ axis / (axis @ axis)
        distance = np.linalg.norm(self.source - elbow - u[:, None] * axis, axis=1)
        self.arm = (u > 0.04) & (u < 1.03) & (distance < radius) & ~self.base

    def observe(self, rgb, predicted):
        if rgb.shape != self.shape:
            raise ValueError("camera resolution changed")
        predicted = np.asarray(predicted, dtype=float)
        if predicted.shape != (2, 2) or not np.isfinite(predicted).all():
            return None
        target, descriptors = _features(rgb)
        if len(target) < 2:
            return None
        matcher = cv2.BFMatcher()
        pairs = matcher.knnMatch(self.descriptors, descriptors, k=2)
        reverse = matcher.match(descriptors, self.descriptors)
        matches = [
            m for m, n in pairs
            if m.distance < 0.82 * n.distance and reverse[m.trainIdx].trainIdx == m.queryIdx
        ]
        base = _fit(matches, self.source, target, self.base)
        arm = _fit(matches, self.source, target, self.arm)
        if base is None or arm is None:
            return None
        shoulder = base @ np.r_[self.joints[0], 1]
        ends = self.joints[1:] @ arm[:, :2].T + arm[:, 2]
        centers = np.vstack([shoulder, ends])
        if (np.linalg.norm(ends - predicted, axis=1).max() > 95
                or (centers < 0).any() or (centers >= [1920, 1080]).any()):
            return None
        normalized = (centers - base[:, 2]) @ np.linalg.inv(base[:, :2]).T
        upper, lower = np.diff(normalized, axis=0)
        ratio = np.linalg.norm([upper, lower], axis=1) / np.linalg.norm(
            np.diff(self.joints, axis=0), axis=1
        )
        if (abs(ratio - 1) > 0.18).any():
            return None
        pitch = math.degrees(math.atan2(upper[0], -upper[1]))
        down = math.degrees(math.atan2(lower[1], -lower[0]))
        return dict(centers=centers.tolist(), pitch=pitch, down=down,
                    roll=math.degrees(math.atan2(base[1, 0], base[0, 0])))

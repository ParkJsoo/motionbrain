"""정지한 열린 턱의 투영 겹침을 검증한다. 닫는 도중의 턱 모양으로 전용하지 않는다."""
from dataclasses import dataclass
from hashlib import sha256

import cv2
import numpy as np

from learning.m3_settled import settled_neighbors
from learning.occluded_jaw import _frame, _require
from learning.sequence_approach import JITTER, _jaw, alignment_stable
from learning.table_grip import centered, close_geometry_blockers, overlap, stable


@dataclass(frozen=True)
class RearContour:
    tip: np.ndarray
    mark: np.ndarray
    # 세 밝기에서 턱끝 기준 가로 위치별로 연속 두 열을 점유하는 가장 낮은 행.
    bottom: np.ndarray

    @classmethod
    def visible(cls, rgb):
        ref = _frame(rgb)
        _require(not ref.covered, 'visible_rear_required')
        x, y = np.rint(ref.direct).astype(int)
        patch = rgb[y-40:y+45, x-25:x+85]
        _require(patch.shape == (85, 110, 3), 'rear_crop_clipped')
        bottoms = []
        for level in (65, 80, 95):
            _, labels, stats, _ = cv2.connectedComponentsWithStats(
                np.uint8(patch.max(axis=2) < level))
            ids = np.flatnonzero(stats[1:, 4] >= 200)+1
            _require(len(ids) == 1, 'rear_component_ambiguous')
            jaw = labels == ids[0]
            _require(jaw[32:49, 25:30].any() and not jaw[-1].any(), 'rear_edge_unverified')
            adjacent = jaw[:, :-1] & jaw[:, 1:]
            bottoms.append(np.where(adjacent, np.arange(85)[:, None]-40, -np.inf).max(axis=0))
        return cls(ref.direct, ref.mark, np.array(bottoms))

    def depths(self, tip, box):
        """원본의 물체 경계 안에서 보일 두 열의 깊이. 바닥을 벗어나면 잘라내지 않는다."""
        x, y, w, _ = box
        u, v = np.rint(tip).astype(int)
        left, right = max(0, x-u+25), min(109, x+w-u+24)
        if right <= left:
            return [0]*3
        return np.maximum(0, self.bottom[:, left:right].max(axis=1)+v-y+1).astype(int).tolist()


class RearOverlap:
    """현재 시점의 두 위치 추정과 일곱 직접 기준을 모두 사용한다."""

    def __init__(self, references):
        _require(len(references) == 7, 'seven_rear_contours_required')
        _require(len({sha256(rgb.tobytes()).digest() for rgb in references}) == 7,
                 'duplicate_rear_reference')
        self.refs = [RearContour.visible(rgb) for rgb in references]
        for points in ([r.tip for r in self.refs], [r.mark for r in self.refs]):
            _require(np.ptp(points, axis=0).max() <= JITTER, 'unstable_rear_reference')

    def envelope(self, points, box):
        # ±2px은 감도 시험 범위다. 두 방법의 일치가 절대오차 상한을 보증하지 않는다.
        _require(np.shape(points) == (2, 2) and np.isfinite(points).all()
                 and np.ptp(points, axis=0).max() <= JITTER, 'rear_estimates_disagree')
        x, _, w, h = box
        distances = [min(u-x, x+w-u) for u, v in points]
        nominal, stressed = [], []
        for point in points:
            # 먼저 픽셀에 맞춘다. 반 픽셀 좌표를 매번 짝수로 반올림하면 홀수 열을 건너뛴다.
            pixel = np.rint(point)
            for ref in self.refs:
                nominal.append(ref.depths(pixel, box))
                # y 이동에 대해 깊이는 단조다. 겹침 하한이 양수면 세 밝기 간 차도 일정하다.
                for dx in range(-int(JITTER), int(JITTER)+1):
                    for dy in (-JITTER, JITTER):
                        stressed.append(ref.depths(pixel+(dx, dy), box))
        all_depths = nominal+stressed
        return dict(nominalPx=[int(np.min(nominal)), int(np.max(nominal))],
                    stressedPx=[int(np.min(all_depths)), int(np.max(all_depths))],
                    byLevelPx=np.stack([np.min(all_depths, 0), np.max(all_depths, 0)], axis=1).tolist(),
                    sideRoomPx=float(min(distances)),
                    depthRobust=all(overlap(d, h) for d in all_depths),
                    edgeRobust=bool(min(distances)-JITTER > JITTER))

    def check(self, comparison, measured):
        """사후 검사만 수행한다. 직접 관측과 예측의 실패를 분리해 보존한다."""
        blockers = close_geometry_blockers(measured)
        if 'near_clearance' not in blockers and not centered(measured):
            blockers.append('off_center')
        result = dict(blockers=blockers, controlEligible=False, trainingEligible=False)
        if not comparison['agreed']:
            blockers.append(comparison['reason'])
            return result
        _require(all(measured[k] == v for k, v in comparison['original'].items()),
                 'different_table_observation')
        points = [_jaw(comparison[key]) for key in ('flow', 'body')]
        projection = self.envelope(points, measured['sideBox'])
        if not projection['depthRobust']:
            blockers.append('projection_depth')
        if 'direct_edge_overlap' not in blockers and not all(
                lo <= d <= hi for d, (lo, hi) in zip(measured['edgeOverlapDepth'],
                                                    projection['byLevelPx'], strict=True)):
            blockers.append('projection_direct_disagreement')
        if not projection['edgeRobust']:
            blockers.append('projection_edge')
        if comparison['outsideMotionWindow']:
            blockers.append('outside_motion_window')
        return dict(result, projection=projection)

    def pair(self, previous, current):
        """각 입력은 원래 판정, 정지 비교 결과, 같은 양안 원본의 탁상 관측 순서다."""
        a, first, left = previous
        b, second, right = current
        checks = [self.check(first, left), self.check(second, right)]
        reasons = set(checks[0]['blockers'] + checks[1]['blockers'])
        if not settled_neighbors(a, b, first, second):
            reasons.add('settled_pair_unverified')
        elif not all(alignment_stable(first[k], second[k]) for k in ('flow', 'body')):
            reasons.add('projected_pose_unstable')
        if not reasons and not stable(left, right):
            reasons.add('table_pair_unstable')
        return dict(geometryConsistent=not reasons, blockers=sorted(reasons),
                    controlEligible=False, trainingEligible=False)

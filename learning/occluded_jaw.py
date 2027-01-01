"""열린 집게의 앞 턱 표식과 왕복 광류로 뒤 턱 좌표를 대조한다. 오프라인 진단 전용."""
from dataclasses import dataclass

import cv2
import numpy as np

from learning.open_side_approach import LEGACY_SIDE_VIEW, _distal_mark_pixels, observe_side_tip
from learning.pink_prism_height import _pink_mask, open_scene_prism_candidate
from learning.relative_response_policy import distal_depth
from learning.sequence_approach import JITTER


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


@dataclass(frozen=True)
class _Frame:
    gray: np.ndarray
    direct: np.ndarray
    mark: np.ndarray
    bottoms: np.ndarray
    covered: bool


def _frame(rgb):
    tip, mode = observe_side_tip(rgb, view_id=LEGACY_SIDE_VIEW)
    _require(mode == 'paired_markers', 'paired_markers_required')
    x, y = map(round, tip)
    _require(25 <= x <= 1840 and 55 <= y <= 1025, 'jaw_crop_clipped')
    patch = rgb[y-55:y+55, x-25:x+80]
    hsv = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    dark = gray[y-55:y+55, x-25:x+80] < 90
    marks, bottoms = [], []
    for level in (65, 80, 95):
        _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch.max(2) < level))
        ids = np.flatnonzero(stats[1:, 4] >= 200)+1
        _require(len(ids) == 1, 'ambiguous_jaw')
        body = labels == ids[0]
        pixels = _distal_mark_pixels(hsv, body, 0, 61, width=105, dark_fringe=dark)
        _require(pixels is not None, 'front_mark_missing')
        my, mx = map(np.mean, pixels)
        bottom = np.where(body)[0].max()
        _require(14 <= bottom-my <= 27 and bottom < 109 and 45 <= mx <= 76, 'front_geometry')
        marks.append([x-25+mx, y-55+my])
        bottoms.append(y-55+bottom)
    _require(np.ptp(bottoms) <= JITTER, 'inconsistent_jaw_bottom')
    # 기둥 테두리의 비분홍 띠와 흔들림을 포함해 첫 5열의 좌측 여유도 확인한다.
    covered = bool(_pink_mask(patch[46:65, 15:35]).any())
    return _Frame(gray, np.asarray(tip, float), np.mean(marks, axis=0), np.array(bottoms), covered)


def _flow(start, end, points, *, with_transform=False):
    opts = dict(maxLevel=1, flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
    guess = points+np.float32(end.mark-start.mark)
    q, forward, _ = cv2.calcOpticalFlowPyrLK(start.gray, end.gray, points, guess, **opts)
    p, reverse, _ = cv2.calcOpticalFlowPyrLK(end.gray, start.gray, q, points.copy(), **opts)
    ok = ((forward.ravel() == 1) & (reverse.ravel() == 1)
          & (np.linalg.norm(points-p, axis=2).ravel() < .7))
    _require(ok.sum() >= 20, 'insufficient_return_flow')
    matrix, good = cv2.estimateAffinePartial2D(points[ok], q[ok], ransacReprojThreshold=1.3)
    _require(matrix is not None and np.isfinite(matrix).all(), 'flow_fit_failed')
    support = points[ok][good.ravel() == 1, 0]
    _require(len(support) >= 20 and np.linalg.norm(np.ptp(support, axis=0)) >= 80
             and np.min(np.linalg.norm(support-start.mark, axis=1)) <= 24, 'sparse_jaw_flow')
    _require(.98 <= np.linalg.norm(matrix[:, 0]) <= 1.02 and matrix[0, 0] > .97,
             'flow_out_of_range')
    predicted = matrix @ np.r_[start.mark, 1.]
    _require(np.linalg.norm(predicted-end.mark) <= JITTER, 'flow_mark_disagreement')
    if with_transform:
        return predicted, len(support), matrix
    return predicted, len(support)


class JawCorrespondence:
    """고정 측면 구도와 같은 벌림에서 직접 보인 두 자세를 사용한다.

    앞 턱 표식의 높이에 따른 표식과 뒤 턱 사이의 투영 차이를 국소 선형 근사한다.
    가려진 위치는 추정이며 직접 관측 또는 제어용 특징으로 반환하지 않는다.
    """

    def __init__(self, upper_rgb, lower_rgb):
        a, b = _frame(upper_rgb), _frame(lower_rgb)
        _require(not a.covered and not b.covered, 'occluded_reference')
        span = b.mark[1]-a.mark[1]
        _require(20 <= span <= 45 and 0 < b.direct[0]-a.direct[0] < span, 'invalid_pose_span')
        self.slope = ((b.mark-b.direct)-(a.mark-a.direct))/span
        _require(np.max(np.abs(self.slope)) < .25, 'incompatible_references')
        self.start = b
        self.limit = min(32., span*1.2)
        mask = np.zeros_like(b.gray)
        polygon = b.mark + [[-20, -13], [128, -168], [165, -115], [17, 14]]
        _require(np.all((polygon >= 0) & (polygon < [1920, 1080])), 'flow_crop_clipped')
        cv2.fillPoly(mask, [np.int32(polygon)], 255)
        self.points = cv2.goodFeaturesToTrack(b.gray, 300, .01, 4, mask=mask)
        _require(self.points is not None and len(self.points) >= 20, 'missing_flow_features')

    def observe(self, rgb):
        now = _frame(rgb)
        delta = now.mark-self.start.mark
        _require(abs(delta[1]) <= self.limit and abs(delta[0]) <= 30, 'outside_local_range')
        flow, count = _flow(self.start, now, self.points)
        offset = self.start.mark-self.start.direct+self.slope*delta[1]
        rear = (flow+now.mark)/2-offset
        error = float(np.max(np.abs(rear-now.direct)))
        depth = None
        if now.covered:
            box = open_scene_prism_candidate(rgb)
            _require(box is not None, 'unverified_prism')
            x, y, w, h = box
            u, v = map(round, rear)
            _require(x+3 <= u < x+w-3 and y+3 <= v < y+h-3
                     and _pink_mask(rgb[v-2:v+3, u-2:u+3]).all(), 'unconfirmed_occlusion')
            depth = distal_depth(rgb, box)
            _require(depth is not None and np.max(np.abs(now.bottoms-y-depth)) <= JITTER
                     and min(depth)+y-rear[1] >= 8+JITTER
                     and max(depth)+y-rear[1] <= 35-JITTER, 'unverified_occluded_depth')
        else:
            _require(error <= JITTER, 'visible_tip_disagreement')
        return dict(controlEligible=False, covered=now.covered, estimatedRear=rear.tolist(),
                    directContour=now.direct.tolist(), frontMark=now.mark.tolist(), inliers=count,
                    flowError=float(np.linalg.norm(flow-now.mark)), depth=depth,
                    visibleError=None if now.covered else error)

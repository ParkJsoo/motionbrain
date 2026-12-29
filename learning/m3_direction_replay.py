"""저장된 측면 영상의 손목·턱 방향과 고정점을 비교한다. 실행 경로와 분리한다."""
from dataclasses import dataclass

import cv2
import numpy as np

from learning.m3_marker_replay import TipReference, _LIMIT, compare
from learning.m3_sample_vision import _OFFSET
from learning.m3_visual_measurement import _MIN_YELLOW_AREA, _anchor_core_x, _require, _yellow
from learning.open_side_approach import LEGACY_SIDE_VIEW, _compact_patches


def _hsv(rgb, view_id):
    _require(view_id == LEGACY_SIDE_VIEW and isinstance(rgb, np.ndarray)
             and rgb.dtype == np.uint8 and rgb.shape == (1080, 1920, 3), 'm3_sample_view_changed')
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)


def anchor_evidence(rgb, view_id):
    """M3 시작 검사와 같은 창·지정 픽셀을 독립 검사한다. 대체점을 찾지 않는다."""
    hsv = _hsv(rgb, view_id)
    x, y = 1635+_OFFSET[0], 690+_OFFSET[1]
    patch = hsv[y:y+75, x:x+55]
    px, py = 1590-x, 739-y
    yellow = cv2.inRange(patch, (15, 55, 60), (40, 255, 255))
    _, _, stats, _ = cv2.connectedComponentsWithStats(yellow)
    out = dict(pixelHSV=patch[py, px].tolist(), pixelYellow=bool(yellow[py, px]),
               components=stats[1:][stats[1:, 4] >= _MIN_YELLOW_AREA].tolist(),
               controlEligible=False, trainingEligible=False)
    try:
        center, mask = _yellow(patch, required_pixel=(px, py), component=True)
        out.update(center=(center+[x, y]).tolist(), coreX=_anchor_core_x(mask)+x,
                   reason='anchor_color_only')
    except ValueError as exc:
        out['reason'] = str(exc)
    return out


def _angle(vector):
    return float(np.degrees(np.arctan2(vector[1], vector[0])))


def _wrist(hsv):
    pink = _compact_patches(hsv, (135, 25, 45), (179, 230, 235), (14, 43, 10, 34, 105))
    green = list(_compact_patches(hsv, (45, 24, 50), (90, 180, 230), (10, 40, 8, 42, 80)))
    pairs = [(p, g) for p, _, _ in pink for g, _, _ in green
             if 18 <= np.linalg.norm(g-p) <= 45 and g[0]-p[0] > 12 and g[1] < p[1]]
    _require(len(pairs) == 1, 'wrist_pair_missing_or_ambiguous')
    return pairs[0]


def _dark(hsv):
    yellow = cv2.inRange(hsv, (15, 55, 60), (40, 255, 255))
    return (hsv[:, :, 2] < 90) & (yellow == 0)


def _direction(hsv, yellow, out):
    # 손목으로만 아랫변 20열의 창을 정한다. 실제 끝점은 입력받지 않는다.
    pink, green = _wrist(hsv)
    wrist = _angle(green-pink)
    out.update(wrist=[pink.tolist(), green.tolist()], wristDeg=wrist)
    wx, wy = np.rint(pink).astype(int)
    left, right = wx-120, wx-100
    top, bottom = wy-8, wy+140
    _require(0 < left and right < hsv.shape[1] and 0 < top and bottom < hsv.shape[0],
             'jaw_strip_clipped')
    dark = _dark(hsv[top:bottom, left:right])
    low = np.where(dark, np.arange(bottom-top)[:, None], -1).max(axis=0)
    _require(low.min() > 0 and low.max() < bottom-top-1, 'jaw_strip_missing')
    x = np.arange(20)
    slope, intercept = np.polyfit(x, low, 1)
    tangent = np.array([1., slope])/np.hypot(1., slope)
    normal = np.array([-tangent[1], tangent[0]])
    points = np.column_stack((x+left, low+top))
    angle = _angle(tangent)
    out.update(jawDeg=angle, lowerEdge=points[[0, -1]].tolist())
    _require(np.max(abs(low-slope*x-intercept))*normal[1] <= 1
             and -60 <= angle <= -30 and abs(wrist-angle) <= 8, 'jaw_direction_inconsistent')
    _require(yellow is not None, 'yellow_missing')

    # 윗변은 표식 위의 별도 19열에서 읽는다. 아랫변과 같은 검은 성분만 사용한다.
    mx, my = np.rint(yellow).astype(int)
    start = mx-12
    _require(0 < start and mx+7 <= left and top < my < bottom, 'marker_wrist_geometry')
    patch = hsv[top:bottom, start:right]
    mask = _dark(patch)
    _, labels = cv2.connectedComponents(mask.astype(np.uint8))
    ids = labels[low, x+left-start]
    _require(ids[0] and np.all(ids == ids[0]), 'jaw_strip_disconnected')
    upper = np.where(labels[:, :19] == ids[0], np.arange(bottom-top)[:, None], bottom-top).min(axis=0)
    _require(upper.min() > 0 and upper.max() < my-top, 'jaw_side_edge_missing')
    edge = np.column_stack((np.arange(19)+start, upper+top))
    distances = (edge-yellow) @ normal
    height = float(np.median(distances))
    _require(np.mean(abs(distances-height) <= 1) >= .9 and height < 0, 'jaw_side_edge_inconsistent')
    out.update(upperEdge=edge[[0, -1]].tolist(), upperFromMarkerPx=height)
    return np.column_stack((tangent, normal)), height


def _check_sample(sample, hsv, edges):
    _require('offsetSpans' in sample, sample.get('contourError', 'unverified_marker'))
    # 평가에 사용하는 왼쪽 다섯 열과 윗변 추정에 쓴 열이 겹치면 비교하지 않는다.
    x, y = sample['contour']
    u, v = edges['upperEdge'][0]
    _require(x+5 <= u, 'jaw_windows_overlap')
    # 방향을 구한 뒤에만 원본 끝과의 연결을 확인한다. 분리된 평행선은 거부한다.
    top = min(round(y)-35, v)
    patch = hsv[top:round(y)+36, x:x+64]
    _require(0 <= v-top < len(patch) and u-x < patch.shape[1], 'jaw_edge_outside_tip_patch')
    _, labels = cv2.connectedComponents(_dark(patch).astype(np.uint8))
    label = labels[v-top, u-x]
    _require(label and np.any(labels[:, 0] == label), 'jaw_edge_detached')


@dataclass(frozen=True)
class DirectionReference:
    baseline: TipReference
    local: tuple[float, float]
    inset: float

    def __post_init__(self):
        _require(isinstance(self.baseline, TipReference) and isinstance(self.local, tuple)
                 and len(self.local) == 2 and all(type(v) in (int, float) and np.isfinite(v)
                                                 for v in (*self.local, self.inset)),
                 'invalid_direction_reference')

    @classmethod
    def fit(cls, frames, view_id):
        baseline = TipReference.fit(frames, view_id)
        offsets, heights = [], []
        for rgb in frames:
            sample = compare(rgb, view_id, baseline)
            hsv, edges = _hsv(rgb, view_id), {}
            basis, height = _direction(hsv, sample.get('yellow'), edges)
            _check_sample(sample, hsv, edges)
            offsets.append(np.subtract(sample['contour'], sample['yellow']) @ basis)
            heights.append(height)
        offsets = np.asarray(offsets)
        center = np.median(offsets, axis=0)
        insets = offsets[:, 1]-heights
        inset = float(np.median(insets))
        corrected = np.hypot(offsets[:, 0]-center[0], insets-inset)
        _require(np.max(np.linalg.norm(offsets-center, axis=1)) < _LIMIT
                 and corrected.max() < _LIMIT, 'unstable_direction_reference')
        return cls(baseline, tuple(center.tolist()), inset)


def compare_direction(rgb, view_id, reference):
    """전완축, 턱 방향, 턱 방향과 윗변을 같은 원본에서 비교한다."""
    valid = isinstance(reference, DirectionReference)
    sample = compare(rgb, view_id, reference.baseline if valid else None)
    out = dict(baseline=sample, agrees=False, controlEligible=False, trainingEligible=False)
    try:
        hsv = _hsv(rgb, view_id)
        basis, height = _direction(hsv, sample.get('yellow'), out)
        _require(valid, 'invalid_direction_reference')
        _check_sample(sample, hsv, out)
        _require(sample['rgbSha256'] not in reference.baseline.sources, 'reference_frame')
        marker, tip = sample['yellow'], sample['contour']
        rotated = marker + basis @ reference.local
        predicted = marker + basis @ [reference.local[0], height+reference.inset]
        error = float(np.linalg.norm(predicted-tip))
        _require(np.isfinite(rotated).all() and np.isfinite(error), 'invalid_direction_reference')
        out.update(rotated=rotated.tolist(), rotatedErrorPx=float(np.linalg.norm(rotated-tip)),
                   predicted=predicted.tolist(), errorPx=error, agrees=error < _LIMIT,
                   reason='geometric_agreement_only' if error < _LIMIT else 'tip_disagreement')
    except ValueError as exc:
        out['reason'] = str(exc)
    return out

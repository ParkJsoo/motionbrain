"""저장된 측면 RGB에서만 M3 턱 윤곽과 노란 표식의 끝점 추정을 비교한다.

두 추정은 녹색 표식과 카메라를 공유한다. 일치는 물리적 위치 정확도도,
하트 모양이나 복귀 허용의 증명도 아니다. 기존 M3 판정은 별도로 유지한다.
"""
from dataclasses import dataclass
from hashlib import sha256

import cv2
import numpy as np

from learning.m3_sample_marker import _reject_duplicates
from learning.m3_visual_measurement import _require, _yellow
from learning.open_side_approach import (_forearm_pairs, _forearm_window, _paired_marker_tip,
                                         LEGACY_SIDE_VIEW)


# 기존 M3의 첫 변화 크기에서 이미 불일치로 센다. 제어 허용 오차가 아니다.
_LIMIT = 2.


def _marker(hsv, cx, cy, span):
    # 측면 구도에서 전완 기준으로만 탐색한다. 윤곽 끝으로 재탐색하지 않는다.
    x0, x1 = round(cx-4.45*span), round(cx-span)
    y0, y1 = round(cy+.9*span), round(cy+2.9*span)
    _require(0 <= x0 < x1 <= hsv.shape[1] and 0 <= y0 < y1 <= hsv.shape[0],
             'marker_search_clipped')
    patch = hsv[y0:y1, x0:x1]
    center, mask = _yellow(patch, component=True)
    yellow = cv2.inRange(patch, (15, 55, 60), (40, 255, 255))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(yellow)
    for i, (_, _, w, h, area) in enumerate(stats[1:], 1):
        if 8 <= w <= 30 and 8 <= h <= 29 and area >= .45*w*h:
            _require(np.all(mask[labels == i]), 'marker_ambiguous')
    return center + [x0, y0]


def _same_jaw(hsv, tip, marker):
    # 탐색이 끝난 뒤 기존 근접 창에서도 동일 성분이며 검은 턱 내부인지 확인한다.
    x, y = tip
    left, top = x-4, round(y)-35
    _require(0 <= left <= hsv.shape[1]-68 and 0 <= top <= hsv.shape[0]-71, 'm3_jaw_clipped')
    patch = hsv[top:top+71, left:left+68]
    center, mask = _yellow(patch, component=True)
    _reject_duplicates(cv2.inRange(patch, (15, 55, 60), (40, 255, 255)), mask)
    _require(np.linalg.norm(center+[left, top]-marker) < 1e-6, 'marker_mismatch')
    # 어두운 노란 픽셀이 검은 턱을 대신해 자기 경계를 닫지 않도록 제외한다.
    dark = (patch[:, :, 2] < 90) & ~mask
    _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(dark))
    jaws = [i for i, (bx, _, w, _, area) in enumerate(stats[1:], 1)
            if bx == 4 and w >= 45 and area >= 500]
    _require(len(jaws) == 1, 'm3_distal_contour_missing')
    jaw = np.uint8(labels == jaws[0])
    # 같은 x에서 시작하는 분리된 검은 조각을 실제 끝으로 오인하지 않는다.
    front = np.nonzero(jaw[:, 4:9])[0]
    _require(len(front) >= 4 and top + np.median(front) == y
             and not np.any(dark[:, 4] & (jaw[:, 4] == 0)), 'marker_jaw_tip_mismatch')
    outlines, _ = cv2.findContours(jaw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = cv2.drawContours(np.zeros_like(jaw), outlines, -1, 1, cv2.FILLED)
    _require(filled[mask].all(), 'marker_outside_jaw')


def _measure(rgb, view_id):
    _require(view_id == LEGACY_SIDE_VIEW and isinstance(rgb, np.ndarray)
             and rgb.dtype == np.uint8 and rgb.shape == (1080, 1920, 3), 'm3_sample_view_changed')
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    pairs = _forearm_pairs(hsv)
    _require(len(pairs) == 1, 'side_forearm_pair_missing_or_ambiguous')
    left, right, span = pairs[0]
    dx, dy = right-left
    basis = np.array([[dx, -dy], [dy, dx]])
    window = _forearm_window(left, right, span)
    result = dict(green=[left.tolist(), right.tolist()], span=span,
                  rgbSha256=sha256(rgb.tobytes()).hexdigest())
    try:
        marker = _marker(hsv, *window)
        delta = marker-(left+right)/2
        result.update(yellow=marker.tolist(), fromMidPx=delta.tolist(),
                      fromMidSpans=np.linalg.solve(basis, delta).tolist())
    except ValueError as exc:
        result['markerError'] = str(exc)
    try:
        tip = _paired_marker_tip(rgb, *window)
        result['contour'] = list(tip)
        if 'yellow' in result:
            _same_jaw(hsv, tip, marker)
            result['offsetSpans'] = np.linalg.solve(basis, tip-marker).tolist()
    except ValueError as exc:
        result['contourError'] = str(exc)
    return result, basis


@dataclass(frozen=True)
class TipReference:
    """설치별 첫 정지 4장으로 고정한 표식→턱끝 벡터. 시각·세션 검증은 호출부 몫이다."""

    offset: tuple[float, float]
    sources: frozenset[str]

    def __post_init__(self):
        _require(len(self.offset) == 2 and all(np.isfinite(v) for v in self.offset)
                 and len(self.sources) == 4, 'invalid_marker_reference')

    @classmethod
    def fit(cls, frames, view_id):
        _require(len(frames) == 4, 'four_idle_frames_required')
        samples = [_measure(frame, view_id)[0] for frame in frames]
        sources = frozenset(s['rgbSha256'] for s in samples)
        _require(len(sources) == 4 and all('offsetSpans' in s for s in samples),
                 'invalid_marker_reference')
        offsets = np.array([s['offsetSpans'] for s in samples])
        center = np.median(offsets, axis=0)
        _require(all(np.linalg.norm(v-center)*s['span'] < _LIMIT for v, s in zip(offsets, samples))
                 and all(np.linalg.norm(np.ptp([s[k] for s in samples], axis=0)) < _LIMIT
                         for k in ('contour', 'yellow')), 'unstable_marker_reference')
        return cls(tuple(center.tolist()), sources)


def compare(rgb, view_id, reference):
    """원본 픽셀 오차와 보류 사유를 보존한다. 기준 프레임은 평가 분모에서 분리한다."""
    out = dict(controlEligible=False, trainingEligible=False, agrees=False)
    try:
        sample, basis = _measure(rgb, view_id)
        out.update(sample)
        _require(isinstance(reference, TipReference), 'invalid_marker_reference')
        if 'yellow' in sample:
            predicted = sample['yellow'] + basis @ reference.offset
            out['predicted'] = predicted.tolist()
            if 'contour' in sample:
                out['errorPx'] = float(np.linalg.norm(predicted-sample['contour']))
        if sample['rgbSha256'] in reference.sources:
            out['reason'] = 'reference_frame'
        elif 'offsetSpans' not in sample:
            out['reason'] = sample.get('markerError') or sample['contourError']
        elif not out['errorPx'] < _LIMIT:
            out['reason'] = 'tip_disagreement'
        else:
            out.update(agrees=True, reason='geometric_agreement_only')
    except ValueError as exc:
        out['reason'] = str(exc)
    return out

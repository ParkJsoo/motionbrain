"""빈 집게의 감독 M3 하강 계측. 각 카메라 원본 픽셀 단위이며 아래가 +Y다.

12/20 정지 영상 231쌍에서 측면 끝은 x 828~829, y 553.5~554,
전완 표식 간격 67.5~69, 근접 열린 끝 간격 132.3~133.2였다.
이 범위는 같은 구도에서의 반복성만 나타낸다. 아래의 이동 중 보류 기준은
추적을 잃을 때의 보수적 판단이며 각도·제동거리·깊이·경로 여유를 보증하지 않는다.
호출부가 원시각, 프레임 중복, 명령 귀속과 취소를 관리한다.
"""
from math import hypot
from statistics import median

import cv2
import numpy as np
from PIL import Image

from learning.near_gripper_tip_observer import _tip, observer_policy
from learning.open_side_approach import (LEGACY_SIDE_VIEW, _forearm_region, _has_distal_mark,
                                         _paired_marker_tip)


_MODE = 'paired_markers_with_distal_yellow'
_FIELDS = ('sideX', 'sideY', 'span', 'markX', 'markY', 'anchorX', 'anchorY',
           'leftX', 'leftY', 'rightX', 'rightY', 'gap')


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


_MIN_YELLOW_AREA = 120


def _yellow(patch, *, required_pixel=None, component=False):
    mask = cv2.inRange(patch, (15, 55, 60), (40, 255, 255))
    _, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    points = []
    for label, ((x, y, w, h, area), center) in enumerate(zip(stats[1:], centers[1:]), 1):
        if area < _MIN_YELLOW_AREA:
            continue
        _require(12 <= w <= 32 and 12 <= h <= 30 and 160 <= area <= 430 and
                 0 < x and x+w < mask.shape[1] and 0 < y and y+h < mask.shape[0],
                 'm3_yellow_patch_clipped_or_changed')
        if required_pixel is not None:
            px, py = required_pixel
            _require(0 <= px < mask.shape[1] and 0 <= py < mask.shape[0] and labels[py, px] == label,
                     'm3_anchor_identity_changed')
        points.append((center, labels == label) if component else center)
    _require(len(points) == 1, 'm3_yellow_patch_missing_or_ambiguous')
    return points[0]


def _distal(hsv, x, y):
    # 측면 턱과 연결된 검은 윤곽 안에 자체 노란 표식도 남아 있어야 한다.
    top, left = round(y)-35, x-4
    _require(0 <= left <= 1920-56 and 0 <= top <= 1080-71, 'm3_jaw_clipped')
    patch = hsv[top:top+71, left:left+56]
    _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch[:, :, 2] < 90))
    jaws = [i for i, (bx, _, w, _, area) in enumerate(stats[1:], 1)
            if bx == 4 and w >= 45 and area >= 500]
    _require(len(jaws) == 1, 'm3_distal_contour_missing')
    jaw = labels == jaws[0]
    _require(np.count_nonzero(jaw[:, 4:9]) >= 20 and
             _has_distal_mark(patch, jaw, 4, 35, width=48), 'm3_distal_mark_hidden')
    mx, my = _yellow(patch)
    return dict(markX=float(mx+left), markY=float(my+top))


def _anchor_core_x(mask):
    # 선택된 동일 성분에서만 얇은 돌출부를 분리한다. 다른 성분과 합치지 않는다.
    kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    core = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, kernel)
    _, _, stats, centers = cv2.connectedComponentsWithStats(core)
    # 원래의 후보 면적 기준을 적용한다. 열린 뒤 떨어진 작은 잡음은 중심에 합산하지 않는다.
    candidates = np.flatnonzero(stats[1:, 4] >= _MIN_YELLOW_AREA) + 1
    _require(len(candidates) == 1, 'm3_anchor_core_changed')
    i = candidates[0]
    _require(160 <= stats[i, 4] <= 430 and 12 <= stats[i, 2] <= 32 and 12 <= stats[i, 3] <= 30
             and 2*stats[i, 4] > np.count_nonzero(mask), 'm3_anchor_core_changed')
    return float(centers[i, 0])


def _side(rgb, *, anchor_offset=(0, 0), anchor_pixel=None, jaw_detector=None, anchor_core=False):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    region = _forearm_region(hsv)
    _require(region is not None, 'm3_forearm_pair_missing')
    x, y = _paired_marker_tip(rgb, *region)
    mark = (jaw_detector or _distal)(hsv, x, y)
    # 화면 우측에 고정된 별도 노란 성분. 가림이나 이동 시 보정으로 계속하지 않는다.
    ax0, ay0 = 1635+anchor_offset[0], 690+anchor_offset[1]
    pixel = None if anchor_pixel is None else (anchor_pixel[0]-ax0, anchor_pixel[1]-ay0)
    anchor = _yellow(hsv[ay0:ay0+75, ax0:ax0+55], required_pixel=pixel, component=anchor_core)
    if anchor_core:
        anchor, mask = anchor
        mark['anchorCoreX'] = _anchor_core_x(mask) + ax0
    ax, ay = anchor
    return dict(sideX=float(x), sideY=float(y), span=float(region[2]),
                anchorX=float(ax+ax0), anchorY=float(ay+ay0), **mark)


def _near(rgb):
    policy = observer_policy()
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    points = []
    for key in ('leftRoi', 'rightRoi'):
        finger = _tip(hsv, policy[key], policy)
        _require(1450 <= finger['area'] <= 2300 and 32 <= finger['bbox'][2] <= 50
                 and 65 <= finger['bottomPixels'] <= 145, 'm3_finger_profile_changed')
        points.append(finger['point'])
    (lx, ly), (rx, ry) = points
    return dict(leftX=lx, leftY=ly, rightX=rx, rightY=ry, gap=rx-lx)


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') == _MODE and all(
        type(sample.get(k)) in (float, int) and 0 < sample[k] < 1920 for k in _FIELDS),
        'm3_measurement_missing')
    _require(125 <= sample['gap'] <= 141 and
             abs(sample['rightX']-sample['leftX']-sample['gap']) < .001 and
             abs(sample['leftY']-sample['rightY']) <= 6 and
             all(abs(sample[k]-center) <= 6 for k, center in
                 (('leftX', 90), ('leftY', 111), ('rightX', 222), ('rightY', 109))),
             'm3_open_fingers_changed')
    _require(sample['sideY'] < 1080 and abs(sample['anchorX']-1660) <= 6
             and abs(sample['anchorY']-729) <= 4
             and 55 <= sample['span'] <= 85 and sample['markX'] > sample['sideX']
             and abs(sample['markY']-sample['sideY']) <= 22
             and 25 <= hypot(sample['markX']-sample['sideX'],
                             sample['markY']-sample['sideY']) <= 36, 'm3_marker_changed')
    if 'anchorFrameId' in sample or 'colorAnchorX' in sample:
        raw = sample.get('colorAnchorX')
        _require(isinstance(sample.get('anchorFrameId'), str) and sample['anchorFrameId']
                 and type(raw) in (float, int) and (abs(raw-1660) <= 6 or abs(raw-sample['anchorX']) < .5)
                 and type(sample.get('anchorScore')) in (int, float) and .99 <= sample['anchorScore'] <= 1
                 and type(sample.get('anchorMargin')) in (int, float) and .01 <= sample['anchorMargin'] <= 2,
                 'm3_anchor_registration')


def _anchor_region(side, *, anchor_offset=(0, 0)):
    x, y = 1607+anchor_offset[0], 675+anchor_offset[1]
    return cv2.cvtColor(np.asarray(side)[y:y+108, x:x+106], cv2.COLOR_RGB2GRAY)


class FixedAnchor:
    """제출 직전 승인된 한 장에 고정한다. 추적 중 기준 갱신이나 이동 보정은 없다."""
    _offset = (0, 0)

    def __init__(self, side, frame_id, sample):
        _start(sample)
        self.frame_id = frame_id
        self.x = sample['anchorX']
        zone = _anchor_region(side)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)  # 시작 전에 저대비나 반복 무늬로 추적할 수 없는 기준은 거부한다.

    def _match(self, zone):
        # 88×90 영역을 원위치와 주변 ±9px에서 비교한다. 저대비·동률도 거부한다.
        _require(self.template.std() >= 5 and zone[9:-9, 9:-9].std() >= 5, 'm3_anchor_contrast')
        scores = cv2.matchTemplate(zone, self.template, cv2.TM_CCOEFF_NORMED)
        center = float(scores[9, 9])
        scores[9, 9] = -1
        margin = center - float(scores.max())
        _require(center >= .99 and margin >= .01, 'm3_anchor_registration')
        return center, margin

    def register(self, side, sample):
        center, margin = self._match(_anchor_region(side, anchor_offset=self._offset))
        # 색상 중심은 그대로 기록한다. 절대 경계를 넘으면 제출 직전 중심과도
        # 반 픽셀 미만으로 일치해야 한다. 수직 좌표와 기존 상대 변위 검사는 유지한다.
        raw = sample['anchorX']
        sample.update(anchorX=self.x, colorAnchorX=raw, anchorFrameId=self.frame_id,
                      anchorScore=center, anchorMargin=margin)


def measure(side, near, view_id, *, anchor=None):
    """동일 쌍의 측면 가시 끝과 근접 개구를 읽는다. 물체 검출·모델 판단은 없다."""
    _require(view_id == LEGACY_SIDE_VIEW and all(
        isinstance(image, Image.Image) and image.mode == 'RGB' and image.size == size
        for image, size in ((side, (1920, 1080)), (near, (320, 240)))), 'm3_view_changed')
    sample = dict(sideMode=_MODE, **_side(np.asarray(side)), **_near(np.asarray(near)))
    if anchor is not None:
        anchor.register(side, sample)
    _validate(sample)
    return sample


def _start(sample):
    _validate(sample)
    _require('colorAnchorX' not in sample, 'm3_original_start_required')
    _require(abs(sample['sideX']-829) <= 4 and abs(sample['sideY']-554) <= 4
             and abs(sample['span']-68) <= 4, 'm3_start_pose_changed')


def _stable(samples):
    _require(isinstance(samples, (list, tuple)) and len(samples) >= 3, 'm3_three_pairs_required')
    for sample in samples:
        _validate(sample)
    if any('anchorFrameId' in s for s in samples):
        _require(len({s.get('anchorFrameId') for s in samples}) == 1
                 and len({s['anchorX'] for s in samples}) == 1, 'm3_anchor_reference_changed')
        centers = [s['colorAnchorX'] for s in samples]
        _require(max(centers)-min(centers) <= 4, 'm3_scene_unstable')
    middle = dict(sideMode=_MODE, pairCount=len(samples))
    for key in _FIELDS:
        values = [s[key] for s in samples]
        spread = max(values)-min(values)
        _require(spread <= (4 if key == 'anchorX' else 2), 'm3_scene_unstable')
        middle[key] = float(median(values))
        if key in ('sideX', 'sideY', 'gap'):
            middle[key+'Spread'] = spread
    middle['gap'] = middle['rightX'] - middle['leftX']
    _validate(middle)
    return middle


def baseline(samples):
    """출력 OFF 이후 수집한 현재 화면의 시작 기준. 투영점이 이동했으면 보류한다."""
    reference = _stable(samples)
    for sample in samples:
        _start(sample)
    return reference


def _displacement(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 3,
             'm3_baseline_required')
    _validate(sample)
    dx, dy, gap, ax, ay, marker = (sample[k]-reference[k] for k in
                                 ('sideX', 'sideY', 'gap', 'anchorX', 'anchorY', 'markY'))
    raw = sample.get('colorAnchorX', sample['anchorX'])
    _require(type(raw) in (int, float) and abs(raw-reference['anchorX']) <= 4
             and abs(ax) <= 4 and abs(ay) <= 2, 'm3_anchor_drift')
    _require(abs(gap) <= 4 and all(abs(sample[k]-reference[k]) <= 4
             for k in ('leftX', 'leftY', 'rightX', 'rightY')), 'm3_fingers_shifted')
    _require(abs(sample['span']-reference['span']) <= 8, 'm3_forearm_scale_changed')
    _require(dy > -4 and marker > -4, 'm3_reverse_motion')
    span = reference['span']
    _require(abs(dx) < span and dy < 2*span, 'm3_tracking_range_exceeded')
    return dict(sample, deltaX=dx, deltaY=dy, gapDelta=gap, anchorDeltaX=ax, anchorDeltaY=ay,
                relativeDeltaY=dy-ay, markDeltaY=marker)


def check_motion(reference, sample, previous=None):
    """진행 중 매 쌍 검사. 직전 반환값을 previous로 유지하면 누적 역전도 감시한다."""
    result = _displacement(reference, sample)
    last = reference if previous is None else previous
    _validate(last)
    peak = last.get('peakY', last['sideY'])
    _require(type(peak) in (float, int) and last['sideY'] <= peak < 1080,
             'm3_previous_peak_invalid')
    _require(sample['sideY'] > peak-4, 'm3_reverse_motion')
    # 두 쌍 사이의 이동은 전완 표식 한 간격 미만, 누적 하강은 두 간격 미만만 추적.
    _require(hypot(sample['sideX']-last['sideX'], sample['sideY']-last['sideY']) < reference['span'],
             'm3_tracking_jump')
    return dict(result, peakY=max(peak, sample['sideY']))


def summarize(reference, samples):
    """새 OFF 이후의 안정된 관측. 이동 중 연속성·정지 시각 자체를 증명하지 않는다."""
    end = _stable(samples)
    # 시작에서 종료까지는 여러 쌍이 지난다. 매 쌍 점프 검사는 진행 중에 별도로 한다.
    for sample in samples:
        _displacement(reference, sample)
    report = _displacement(reference, end)
    moved = min(report['deltaY'], report['relativeDeltaY'],
                report['markDeltaY']-report['anchorDeltaY']) >= 4
    return dict(report, motion='down' if moved else 'unresolved')

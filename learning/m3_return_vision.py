"""빈 집게 M3 감독 복귀 전용. 화면 아래가 +Y이며 출력 허용은 결정하지 않는다.

정지 상태의 두 묶음(8쌍·6쌍)에서 턱은 (861, 620~621), 고정점 중심은
x 1665.75~1666.56, y 730.00~730.27, 개구는 132.88~133.04px였다.
이전 높이 554px는 비교용이다. 이동 중에는 첫 분명한 변화에 취소를 요청하며
관측 지연과 정지 후 이동 때문에 도착 위치·각도·주변 여유를 보증할 수 없다.
시각·명령 귀속과 첫 중단 사유 유지는 호출부에서 처리한다.
"""
from math import hypot
from statistics import median

import numpy as np
from PIL import Image

from learning.m3_visual_measurement import (
    FixedAnchor as _Patch, _FIELDS, _anchor_region, _near, _require, _side,
)
from learning.open_side_approach import LEGACY_SIDE_VIEW


START = 'm3_return_start'
REGISTERED = 'm3_return_registered'
TARGET_Y = 554.
_REGISTRATION = ('anchorFrameId', 'colorAnchorX', 'anchorScore', 'anchorMargin')


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') in (START, REGISTERED)
             and all(type(sample.get(k)) in (int, float) and 0 < sample[k] < 1920 for k in _FIELDS),
             'm3_return_measurement_missing')
    _require(abs(sample['anchorX']-1666.5) <= 1 and abs(sample['anchorY']-730) <= 1,
             'm3_return_anchor_changed')
    if sample['sideMode'] == START:
        _require(not any(k in sample for k in _REGISTRATION), 'm3_return_unregistered_required')
    else:
        raw = sample.get('colorAnchorX')
        _require(isinstance(sample.get('anchorFrameId'), str) and sample['anchorFrameId']
                 and type(raw) in (int, float) and abs(raw-1666.5) <= 1
                 and abs(raw-sample['anchorX']) < .5
                 and type(sample.get('anchorScore')) in (int, float) and .99 <= sample['anchorScore'] <= 1
                 and type(sample.get('anchorMargin')) in (int, float) and .01 <= sample['anchorMargin'] <= 2,
                 'm3_return_anchor_registration')
    _require(abs(sample['gap']-133) <= 2 and abs(sample['rightX']-sample['leftX']-sample['gap']) < .001
             and all(abs(sample[k]-center) <= 2 for k, center in
                     (('leftX', 90), ('leftY', 111), ('rightX', 223), ('rightY', 109))),
             'm3_return_fingers_changed')
    x = sample['markX']-sample['sideX']
    y = sample['markY']-sample['sideY']
    _require(max(sample['sideY'], sample['markY']) < 1080 and 55 <= sample['span'] <= 85
             and x > 0 and abs(y) <= 22 and 25 <= hypot(x, y) <= 36, 'm3_return_marker_changed')


def _start(sample):
    _validate(sample)
    _require(sample['sideMode'] == START and all(abs(sample[k]-center) <= 2 for k, center in
             (('sideX', 861), ('sideY', 621), ('markX', 896.5), ('markY', 626), ('span', 69.5))),
             'm3_return_start_pose_changed')


class FixedAnchor(_Patch):
    """마지막 제출 전 고정 구역에만 정합한다. 기존 하강 시작 자세는 허용하지 않는다."""
    def __init__(self, side, frame_id, sample):
        _start(sample)
        _require(isinstance(frame_id, str) and frame_id and isinstance(side, Image.Image)
                 and side.mode == 'RGB' and side.size == (1920, 1080), 'm3_return_anchor_source')
        self.frame_id = frame_id
        self.x = sample['anchorX']
        zone = _anchor_region(side)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)

    def register(self, side, sample):
        _require(sample.get('sideMode') == REGISTERED, 'm3_return_anchor_required')
        super().register(side, sample)


def measure(side, near, view_id, *, anchor=None):
    """시작 전에는 원래 위치를 확인한다. 이후에는 제출 전 패치를 재사용한다."""
    _require(view_id == LEGACY_SIDE_VIEW and all(
        isinstance(image, Image.Image) and image.mode == 'RGB' and image.size == size
        for image, size in ((side, (1920, 1080)), (near, (320, 240)))), 'm3_return_view_changed')
    sample = dict(sideMode=START, **_side(np.asarray(side)), **_near(np.asarray(near)))
    if anchor is None:
        _start(sample)
    else:
        _require(type(anchor) is FixedAnchor, 'm3_return_anchor_required')
        sample['sideMode'] = REGISTERED
        anchor.register(side, sample)
        _validate(sample)
    return sample


def _stable(samples, mode):
    _require(isinstance(samples, (list, tuple)) and len(samples) >= 3, 'm3_return_three_pairs_required')
    for sample in samples:
        if mode == START:
            _start(sample)
        else:
            _validate(sample)
            _require(sample['sideMode'] == REGISTERED, 'm3_return_anchor_required')
    middle = dict(sideMode=mode, pairCount=len(samples))
    if mode == REGISTERED:
        _require(len({(s['anchorFrameId'], s['anchorX']) for s in samples}) == 1,
                 'm3_return_anchor_replaced')
        middle.update(anchorFrameId=samples[0]['anchorFrameId'],
                      colorAnchorX=float(median(s['colorAnchorX'] for s in samples)),
                      anchorScore=min(s['anchorScore'] for s in samples),
                      anchorMargin=min(s['anchorMargin'] for s in samples))
    for key in _FIELDS:
        values = [s[key] for s in samples]
        spread = max(values)-min(values)
        _require(spread < 2, 'm3_return_scene_unstable')
        middle[key] = float(median(values))
        if key in ('sideX', 'sideY', 'gap'):
            middle[key+'Spread'] = spread
    middle['gap'] = middle['rightX']-middle['leftX']
    _validate(middle)
    return middle


def baseline(samples):
    """사용자가 확인한 열린 빈 집게의 현재 위치에서 새 기준을 만든다."""
    return _stable(samples, START)


def _delta(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 3,
             'm3_return_baseline_required')
    _validate(sample)
    dx, dy, mark, gap, ay = (sample[k]-reference[k] for k in
                            ('sideX', 'sideY', 'markY', 'gap', 'anchorY'))
    ax = sample.get('colorAnchorX', sample['anchorX'])-reference['anchorX']
    _require(abs(ax) <= 1 and abs(ay) <= 1, 'm3_return_anchor_drift')
    _require(abs(gap) < 2 and all(abs(sample[k]-reference[k]) < 2 for k in
             ('leftX', 'leftY', 'rightX', 'rightY')), 'm3_return_fingers_shifted')
    _require(abs(sample['span']-reference['span']) <= 8, 'm3_return_forearm_changed')
    return dict(sample, deltaX=dx, deltaY=dy, gapDelta=gap, anchorDeltaX=ax, anchorDeltaY=ay,
                relativeDeltaY=dy-ay, markDeltaY=mark)


def _vertical(origin, sample):
    dy = sample['sideY']-origin['sideY']
    mark = sample['markY']-origin['markY']
    anchor = sample['anchorY']-origin['anchorY']
    return dy, dy-anchor, mark, mark-anchor


def _check_shift(origin, sample):
    dy = _vertical(origin, sample)
    _require(max(dy) > -2, 'm3_return_rise_observed')
    _require(min(dy) < 2, 'm3_return_reverse_motion')
    _require(max(map(abs, dy)) < 2 and abs(sample['sideX']-origin['sideX']) < 2
             and abs(sample['markX']-origin['markX']) < 2, 'm3_return_motion_uncertain')


def check_motion(reference, sample, previous=None):
    """최초 상승·반대 이동·상충 관측 모두 중단한다. 반환은 정지 분포 안에서만 가능하다."""
    observation = _delta(reference, sample)
    if previous is not None:
        _validate(previous)
        if previous['sideMode'] == REGISTERED:
            _require(sample.get('anchorFrameId') == previous['anchorFrameId']
                     and sample['anchorX'] == previous['anchorX'], 'm3_return_anchor_replaced')
        elif sample['sideMode'] == REGISTERED:
            _require(sample['anchorX'] == previous['anchorX'], 'm3_return_anchor_replaced')
        else:
            _start(previous)
        _require(hypot(sample['sideX']-previous['sideX'], sample['sideY']-previous['sideY'])
                 < reference['span'], 'm3_return_tracking_jump')
    if sample['sideMode'] == START:
        _start(sample)
    _require(sample['sideY'] > TARGET_Y, 'm3_return_height_reached_or_passed')
    _check_shift(reference, sample)
    if previous is not None:
        _check_shift(previous, sample)
        # 시작 중앙값 양쪽의 작은 변화도 제출 시점부터 누적해서 검사한다.
        dispatch = previous if previous['sideMode'] == START else previous.get('dispatchPose')
        if sample['sideMode'] == REGISTERED and dispatch is not None:
            _start(dispatch)
            _require(dispatch['anchorX'] == sample['anchorX'], 'm3_return_anchor_replaced')
            _check_shift(dispatch, sample)
            observation['dispatchPose'] = dict(sideMode=START, **{k: dispatch[k] for k in _FIELDS})
    return observation


def summarize(reference, samples):
    """별도 출력 OFF 확인 후의 화면 비교. 취소나 미결을 실행 성공으로 바꾸지 않는다."""
    end = _stable(samples, REGISTERED)
    for sample in samples:
        _delta(reference, sample)
    report = _delta(reference, end)
    dy = _vertical(reference, end)
    motion = 'up' if max(dy) <= -2 else 'down' if min(dy) >= 2 else 'unresolved'
    return dict(report, motion=motion, targetSideY=TARGET_Y, targetPassed=end['sideY'] < TARGET_Y,
                heightErrorPx=end['sideY']-TARGET_Y, physicalArrivalVerified=False)

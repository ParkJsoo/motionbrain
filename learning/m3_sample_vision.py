"""열린 빈 집게의 독립 M3 하강 관측. 출력 허용과 명령 귀속은 호출부에서 검사한다.

설치 후 정지 확인 뒤 원본 6쌍에서 측면 턱 (776, 604~605), 노란 표식
(807.40~807.83, 606.80~607.72), 전완 표식 간격 68.57~69.23,
고정점 (1588.39~1588.92, 739.22~739.38), 개구 132.55~132.97px였다.
아래가 +Y다. 이 화면의 변화로 관절각·깊이·접촉·제동거리를 판정하지 않는다.
"""
from math import hypot
from statistics import median

import numpy as np
from PIL import Image

from learning.m3_visual_measurement import (
    FixedAnchor as _Patch, _FIELDS, _anchor_region, _near, _require, _side,
)
from learning.open_side_approach import LEGACY_SIDE_VIEW


START = 'm3_sample_start'
REGISTERED = 'm3_sample_registered'
_REGISTRATION = ('anchorFrameId', 'colorAnchorX', 'anchorScore', 'anchorMargin')
_FINGERS = dict(leftX=90, leftY=111, rightX=223, rightY=109, gap=133)
_POSE = dict(sideX=776, sideY=605, span=68.75, markX=807.6, markY=607.4)
# 고정점 탐색 창만 이동한다. 좌표를 보정하거나 실행 도중 기준을 다시 잡지 않는다.
_OFFSET = (-78, 9)
_AX, _AY = 1588.7, 739.25


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') in (START, REGISTERED)
             and all(type(sample.get(k)) in (int, float) and 0 < sample[k] < 1920 for k in _FIELDS),
             'm3_sample_measurement_missing')
    _require(abs(sample['anchorX']-_AX) <= .5 and abs(sample['anchorY']-_AY) <= .5,
             'm3_sample_anchor_changed')
    if sample['sideMode'] == START:
        _require(not any(k in sample for k in _REGISTRATION), 'm3_sample_unregistered_required')
        _require(all(abs(sample[k]-center) <= 1 for k, center in _POSE.items()),
                 'm3_sample_start_pose_changed')
    else:
        raw = sample.get('colorAnchorX')
        _require(isinstance(sample.get('anchorFrameId'), str) and sample['anchorFrameId']
                 and type(raw) in (int, float) and abs(raw-_AX) <= .5
                 and abs(raw-sample['anchorX']) < .5
                 and type(sample.get('anchorScore')) in (int, float) and .99 <= sample['anchorScore'] <= 1
                 and type(sample.get('anchorMargin')) in (int, float) and .01 <= sample['anchorMargin'] <= 2,
                 'm3_sample_anchor_registration')
    _require(abs(sample['rightX']-sample['leftX']-sample['gap']) < .001
             and all(abs(sample[k]-center) <= 1 for k, center in _FINGERS.items()),
             'm3_sample_fingers_changed')
    x = sample['markX']-sample['sideX']
    y = sample['markY']-sample['sideY']
    _require(max(sample['sideY'], sample['markY']) < 1080 and 55 <= sample['span'] <= 85
             and x > 0 and abs(y) <= 22 and 25 <= hypot(x, y) <= 36, 'm3_sample_marker_changed')


def _start(sample):
    _validate(sample)
    _require(sample['sideMode'] == START, 'm3_sample_original_start_required')


class FixedAnchor(_Patch):
    """제출 직전 한 장의 패치를 고정한다. 다른 계측의 정합 자료는 허용하지 않는다."""
    _offset = _OFFSET

    def __init__(self, side, frame_id, sample):
        _start(sample)
        _require(isinstance(frame_id, str) and frame_id and isinstance(side, Image.Image)
                 and side.mode == 'RGB' and side.size == (1920, 1080), 'm3_sample_anchor_source')
        self.frame_id = frame_id
        self.x = sample['anchorX']
        zone = _anchor_region(side, anchor_offset=self._offset)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)

    def register(self, side, sample):
        _require(sample.get('sideMode') == REGISTERED, 'm3_sample_anchor_required')
        super().register(side, sample)


def measure(side, near, view_id, *, anchor=None):
    _require(view_id == LEGACY_SIDE_VIEW and all(
        isinstance(image, Image.Image) and image.mode == 'RGB' and image.size == size
        for image, size in ((side, (1920, 1080)), (near, (320, 240)))), 'm3_sample_view_changed')
    sample = dict(sideMode=START, **_side(np.asarray(side), anchor_offset=_OFFSET), **_near(np.asarray(near)))
    if anchor is not None:
        _require(type(anchor) is FixedAnchor, 'm3_sample_anchor_required')
        sample['sideMode'] = REGISTERED
        anchor.register(side, sample)
    _validate(sample)
    return sample


def _stable(samples, mode):
    _require(isinstance(samples, (list, tuple)) and len(samples) >= 3, 'm3_sample_three_pairs_required')
    for sample in samples:
        _validate(sample)
        _require(sample['sideMode'] == mode, 'm3_sample_observation_mode_changed')
    middle = dict(sideMode=mode, pairCount=len(samples))
    if mode == REGISTERED:
        _require(len({(s['anchorFrameId'], s['anchorX']) for s in samples}) == 1,
                 'm3_sample_anchor_replaced')
        middle.update(anchorFrameId=samples[0]['anchorFrameId'],
                      colorAnchorX=float(median(s['colorAnchorX'] for s in samples)),
                      anchorScore=min(s['anchorScore'] for s in samples),
                      anchorMargin=min(s['anchorMargin'] for s in samples))
    for key in _FIELDS:
        values = [s[key] for s in samples]
        spread = max(values)-min(values)
        _require(spread < 2, 'm3_sample_scene_unstable')
        middle[key] = float(median(values))
        if key in ('sideX', 'sideY', 'gap'):
            middle[key+'Spread'] = spread
    middle['gap'] = middle['rightX']-middle['leftX']
    _validate(middle)
    return middle


def baseline(samples):
    return _stable(samples, START)


def _delta(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 3,
             'm3_sample_baseline_required')
    _validate(sample)
    dx, dy, mark, gap, ay = (sample[k]-reference[k] for k in
                            ('sideX', 'sideY', 'markY', 'gap', 'anchorY'))
    ax = sample.get('colorAnchorX', sample['anchorX'])-reference['anchorX']
    _require(abs(ax) <= 1 and abs(ay) <= 1, 'm3_sample_anchor_drift')
    _require(all(abs(sample[k]-reference[k]) < 2 for k in _FINGERS), 'm3_sample_fingers_shifted')
    _require(abs(sample['span']-reference['span']) <= 8, 'm3_sample_forearm_changed')
    _require(min(dy, mark, dy-ay, mark-ay) > -4, 'm3_sample_reverse_motion')
    _require(abs(dx) < reference['span'] and dy < 2*reference['span'], 'm3_sample_tracking_range_exceeded')
    return dict(sample, deltaX=dx, deltaY=dy, gapDelta=gap, anchorDeltaX=ax, anchorDeltaY=ay,
                relativeDeltaY=dy-ay, markDeltaY=mark)


def _heights(sample):
    y, mark, anchor = sample['sideY'], sample['markY'], sample['anchorY']
    return dict(peakY=y, peakMarkY=mark, peakRelativeY=y-anchor, peakRelativeMarkY=mark-anchor)


def check_motion(reference, sample, previous=None):
    """턱·표식의 원시 Y와 고정점 기준 Y 각각의 누적 최고점에서 역전을 검사한다."""
    result = _delta(reference, sample)
    last = reference if previous is None else previous
    _validate(last)
    if last['sideMode'] == REGISTERED:
        _require(sample.get('anchorFrameId') == last['anchorFrameId']
                 and sample['anchorX'] == last['anchorX'], 'm3_sample_anchor_replaced')
    elif previous is not None and sample['sideMode'] == REGISTERED:
        _require(sample['anchorX'] == last['anchorX'], 'm3_sample_anchor_replaced')
    _require(hypot(sample['sideX']-last['sideX'], sample['sideY']-last['sideY'])
             < reference['span'], 'm3_sample_tracking_jump')
    prior = _heights(last)
    tracked = 'deltaY' in last or any(key in last for key in prior)
    for key, value in _heights(sample).items():
        peak = last.get(key) if tracked else prior[key]
        _require(type(peak) in (float, int) and prior[key] <= peak < 1080,
                 'm3_sample_previous_peak_invalid')
        _require(value > peak-4, 'm3_sample_reverse_motion')
        result[key] = max(peak, value)
    return result


def summarize(reference, samples):
    """호출부가 새 OFF와 원시각을 확인한 뒤 비교한다. 취소와 미결은 그대로 유지한다."""
    end = _stable(samples, REGISTERED)
    for sample in samples:
        _delta(reference, sample)
    report = _delta(reference, end)
    moved = min(report['deltaY'], report['relativeDeltaY'], report['markDeltaY'],
                report['markDeltaY']-report['anchorDeltaY']) >= 4
    return dict(report, motion='down' if moved else 'unresolved', physicalArrivalVerified=False)

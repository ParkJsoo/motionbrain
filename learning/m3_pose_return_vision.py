"""현재 구도의 열린 빈 집게 M3 감독 상승. 화면 아래가 +Y다.

하강 후 별도 정지 촬영 36쌍의 턱은 (828, 699), 끝 표식은
(868.73~868.78, 710.83~710.91), 개구는 132.70~133.46px였다.
실행할 때는 새 IDLE 네 쌍과 독립 네 쌍으로 확인한다. 이전 높이 602px는
비교용이다. 2px 첫 변화에서 취소해도 실제 정지 위치나 도착은 알 수 없다.
"""
from functools import partial
from math import hypot, isfinite
from statistics import median

import cv2
import numpy as np
from PIL import Image

from learning.action_journal import digest
from learning.m3_return_vision import _check_shift, _vertical
from learning.m3_sample_marker import jaw_marker, verify_jaw_marker
from learning.m3_sample_registration import CurrentBackground, verify_background
from learning.m3_sample_vision import _OFFSET, _ordered_idle, _raw, _start_span
from learning.m3_visual_measurement import FixedAnchor as _Patch, _FIELDS, _anchor_region, _require
from learning.open_side_approach import _forearm_region


START = 'm3_pose_return_start'
REGISTERED = 'm3_pose_return_registered'
TARGET_Y = 602.
_POSE = dict(sideX=828, sideY=699, markX=868.75, markY=710.87)
# _raw는 고정 탐색 창 안에서 지정 픽셀을 포함한 유일한 노란 성분을 찾는다.
# 중심은 현재 네 쌍에서 고정한다. 이전 촬영의 색상 중심을 재사용하지 않는다.
_ANCHOR = ('anchorX', 'anchorY')
_FINGERS = dict(leftX=90, leftY=112, rightX=223, rightY=110, gap=133)
_REGISTRATION = ('anchorFrameId', 'colorAnchorX', 'anchorScore', 'anchorMargin')


def _score(score, margin):
    return (type(score) in (float, int) and .99 <= score <= 1
            and type(margin) in (float, int) and .01 <= margin <= 2)


def _within(sample, centers, tolerance=1):
    return all(type(sample.get(k)) in (int, float) and abs(sample[k]-v) <= tolerance
               for k, v in centers.items())


def _lowered(sample):
    return _within(sample, _POSE) and all(
        abs((sample['mark'+axis]-sample['side'+axis])-(_POSE['mark'+axis]-_POSE['side'+axis])) <= 1
        for axis in 'XY')


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') in (START, REGISTERED)
             and 'sourceSide' not in sample
             and all(type(sample.get(k)) in (int, float) and 0 < sample[k] < 1920 for k in _FIELDS),
             'm3_return_measurement_missing')
    ref = sample.get('idleReference')
    _require(isinstance(ref, dict) and set(ref) == {
        'session', 'boot', 'firstFrameId', 'firstGraySha256', 'pairsSha256', 'span',
        'anchorCoreX', *_ANCHOR, *_POSE}
        and all(isinstance(ref[k], str) and ref[k] for k in ('session', 'boot', 'firstFrameId'))
        and all(isinstance(ref[k], str) and len(ref[k]) == 64
                and all(c in '0123456789abcdef' for c in ref[k]) for k in ('firstGraySha256', 'pairsSha256'))
        and type(ref['span']) is int and ref['span'] in (68, 69, 70)
        and _lowered(ref) and all(type(ref[k]) in (float, int) for k in _ANCHOR)
        and 1552 <= ref['anchorX'] < 1607 and 695 <= ref['anchorY'] < 770
        and type(ref['anchorCoreX']) in (float, int) and abs(ref['anchorCoreX']-ref['anchorX']) < .5,
        'm3_return_idle_reference')
    verify_background(sample.get('background'), ref['firstGraySha256'])
    _require(all(550 <= sample[name+'X'] <= 1665 and 80 <= sample[name+'Y'] <= 879
                 for name in ('side', 'mark', 'anchor')), 'm3_return_outside_measurement_field')
    _require(all(abs(sample[k]-ref[k]) <= .5 for k in _ANCHOR),
             'm3_return_anchor_changed')
    raw = sample['anchorX']
    if sample['sideMode'] == START:
        _require(not any(k in sample for k in _REGISTRATION), 'm3_return_unregistered_required')
        _require(_lowered(sample) and all(abs(sample[k]-ref[k]) <= 1 for k in _POSE)
                 and type(sample.get('startSpan')) in (float, int)
                 and abs(sample['startSpan']-sample['span']) < 2
                 and abs(sample['startSpan']-ref['span']) <= 1, 'm3_return_start_pose_changed')
    else:
        raw = sample.get('colorAnchorX')
        _require('startSpan' not in sample and isinstance(sample.get('anchorFrameId'), str)
                 and sample['anchorFrameId'] and type(raw) in (float, int)
                 and abs(raw-sample['anchorX']) < .5
                 and _score(sample.get('anchorScore'), sample.get('anchorMargin')),
                 'm3_return_anchor_registration')
    core = sample.get('anchorCoreX')
    _require(type(core) in (float, int) and abs(core-ref['anchorCoreX']) <= .5
             and abs(core-raw) < .5, 'm3_anchor_core_changed')
    _require(_within(sample, _FINGERS) and abs(sample['rightX']-sample['leftX']-sample['gap']) < .001,
             'm3_return_fingers_changed')
    dx, dy = sample['markX']-sample['sideX'], sample['markY']-sample['sideY']
    _require(55 <= sample['span'] <= 85 and dx > 0 and abs(dy) <= 22 and hypot(dx, dy) >= 25,
             'm3_return_marker_changed')
    verify_jaw_marker(sample)


def _start(sample):
    _validate(sample)
    _require(sample['sideMode'] == START, 'm3_return_start_pose_changed')


def _observe(side, near, view_id, mode):
    # 낮아진 자세에서도 같은 검은 턱의 윤곽과 하트가 모두 보여야 한다.
    # 하강 시작점의 고정 픽셀은 이 구도에서는 노란 부분의 가장자리에 걸린다.
    # 별도 정지 영상에서 안쪽임을 확인한 한 지점을 계속 요구한다.
    sample = _raw(side, near, view_id, anchor_pixel=(1590, 739),
                  jaw_detector=partial(jaw_marker, check_step=True))
    sample['sideMode'] = mode
    # 전역에서 유일한 전완 표식 두 개가 모두 배경 검사 영역 안에 있는지 다시 확인한다.
    patch = np.asarray(side)[246:455, 1010:1280]
    region = _forearm_region(cv2.cvtColor(patch, cv2.COLOR_RGB2HSV))
    _require(region is not None and abs(sample['span']-region[2]) < 1e-6, 'm3_return_forearm_missing')
    if mode == START:
        _require(_lowered(sample) and _within(sample, _FINGERS),
                 'm3_return_start_pose_changed')
        sample['startSpan'] = _start_span(side)
        _require(abs(sample['startSpan']-sample['span']) < 2, 'm3_return_start_pose_changed')
    return sample


def _fit(pairs, session, boot, boundary):
    _require(len(pairs) == 4, 'm3_return_idle_four_required')
    _ordered_idle(pairs, session, boundary)
    _require(all(p.get('controlEligible') is False and p.get('trainingEligible') is False
                 and _score(p.get('idleScore'), p.get('idleMargin'))
                 and isinstance(p.get('features'), dict) and 'idleReference' not in p['features']
                 for p in pairs), 'm3_return_idle_evidence')
    first = pairs[0]['features'].get('background')
    _require(isinstance(first, dict), 'm3_return_idle_evidence')

    def center(key):
        values = [p['features'].get(key) for p in pairs]
        _require(all(type(v) in (int, float) and isfinite(v) for v in values), 'm3_return_idle_evidence')
        return float(median(values))

    ref = dict(session=session, boot=boot, pairsSha256=digest(pairs), firstFrameId=pairs[0]['frameId'],
               firstGraySha256=first.get('firstGraySha256'), span=round(center('startSpan')))
    ref.update({k: center(k) for k in (*_POSE, *_ANCHOR, 'anchorCoreX')})
    fitted = [dict(p['features'], idleReference=ref) for p in pairs]
    baseline(fitted)
    return ref, fitted


class IdleReference(_Patch):
    """첫 IDLE 원본의 배경과 고정 영역을 유지한다. 이전 촬영으로 대체하지 않는다."""

    def __init__(self, session, boot, boundary, *, current_view=True):
        _require(current_view is True and all(isinstance(s, str) and s for s in (session, boot))
                 and type(boundary) in (float, int) and isfinite(boundary) and boundary > 0,
                 'm3_return_idle_boundary')
        self.session, self.boot, self.boundary = session, boot, boundary
        self.pairs = []
        self._ref = None

    @property
    def ready(self):
        return self._ref is not None

    def add(self, side, near, view_id, pair, *, clock, source=None):
        _require(source is None and not self.ready and len(self.pairs) < 4, 'm3_return_reference_frozen')
        features = _observe(side, near, view_id, START)
        zone = _anchor_region(side, anchor_offset=_OFFSET)
        if not self.pairs:
            self.template = zone[9:-9, 9:-9].copy()
            self._background = CurrentBackground(side)
        features['background'] = self._background.check(side)
        score, margin = self._match(zone)
        self.pairs.append(dict(pair, decidedAt=clock(), features=features, idleScore=score, idleMargin=margin,
                               controlEligible=False, trainingEligible=False))
        _ordered_idle(self.pairs, self.session, self.boundary)
        if len(self.pairs) == 4:
            self._ref, _ = _fit(self.pairs, self.session, self.boot, self.boundary)

    def match(self, side, sample):
        _require(self.ready, 'm3_return_idle_four_required')
        self._match(_anchor_region(side, anchor_offset=_OFFSET))
        sample['background'] = self._background.check(side)
        return self._ref.copy()


def verify_idle_entry(calibration, entry, session, boot, boundary, *, current_view=True):
    """독립된 새 네 쌍과 앞의 준비 네 쌍이 시간·부팅·자세 기준을 모두 만족해야 한다."""
    _require(current_view is True and len(entry) == 4 and type(boundary) in (float, int)
             and isfinite(boundary) and boundary > 0, 'm3_return_idle_evidence')
    ref, fitted = _fit(calibration, session, boot, boundary)
    _ordered_idle([*calibration, *entry], session, boundary)
    baseline(fitted + [p['features'] for p in entry])
    return ref


class FixedAnchor(_Patch):
    """제출 직전의 무늬와 동일 세션의 첫 IDLE 배경을 각각 대조한다."""
    _offset = _OFFSET

    def __init__(self, side, frame_id, sample):
        _start(sample)
        _require(isinstance(frame_id, str) and frame_id and isinstance(side, Image.Image)
                 and side.mode == 'RGB' and side.size == (1920, 1080), 'm3_return_anchor_source')
        self.frame_id, self.x = frame_id, sample['anchorX']
        self.idle = dict(sample['idleReference'])
        zone = _anchor_region(side, anchor_offset=self._offset)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)

    def register(self, side, sample):
        _require(sample.get('sideMode') == REGISTERED and sample.get('idleReference') == self.idle,
                 'm3_return_anchor_replaced')
        super().register(side, sample)


def measure(side, near, view_id, *, anchor=None, idle=None, source=None):
    _require(type(idle) is IdleReference and source is None, 'm3_return_idle_reference')
    _require(anchor is None or type(anchor) is FixedAnchor, 'm3_return_anchor_required')
    sample = _observe(side, near, view_id, START if anchor is None else REGISTERED)
    sample['idleReference'] = idle.match(side, sample)
    if anchor is not None:
        anchor.register(side, sample)
    _validate(sample)
    return sample


def _stable(samples, mode):
    _require(isinstance(samples, (list, tuple)) and len(samples) >= 3, 'm3_return_three_pairs_required')
    for sample in samples:
        _validate(sample)
        _require(sample['sideMode'] == mode and sample['idleReference'] == samples[0]['idleReference'],
                 'm3_return_reference_changed')
    middle = dict(sideMode=mode, pairCount=len(samples), idleReference=dict(samples[0]['idleReference']))
    middle['background'] = max((s['background'] for s in samples),
                               key=lambda b: max(b['measurementDrift'], b['relativeDrift'])).copy()
    middle['jawPose'] = {k: float(median(s['jawPose'][k] for s in samples)) for k in samples[0]['jawPose']}
    keys = (*_FIELDS, 'anchorCoreX')
    if mode == REGISTERED:
        _require(len({(s['anchorFrameId'], s['anchorX']) for s in samples}) == 1, 'm3_return_anchor_replaced')
        middle.update(anchorFrameId=samples[0]['anchorFrameId'], anchorScore=min(s['anchorScore'] for s in samples),
                      anchorMargin=min(s['anchorMargin'] for s in samples))
        keys += ('colorAnchorX',)
    else:
        keys += ('startSpan',)
    for key in keys:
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
    return _stable(samples, START)


def _delta(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 4,
             'm3_return_baseline_required')
    _validate(sample)
    _require(sample['idleReference'] == reference['idleReference'], 'm3_return_reference_changed')
    dx, dy, mark, gap, ay = (sample[k]-reference[k] for k in ('sideX', 'sideY', 'markY', 'gap', 'anchorY'))
    ax = sample.get('colorAnchorX', sample['anchorX'])-reference['anchorX']
    _require(abs(ax) <= 1 and abs(ay) <= 1, 'm3_return_anchor_drift')
    _require(all(abs(sample[k]-reference[k]) < 2 for k in _FINGERS), 'm3_return_fingers_shifted')
    _require(abs(sample['span']-reference['span']) <= 8, 'm3_return_forearm_changed')
    return dict(sample, deltaX=dx, deltaY=dy, gapDelta=gap, anchorDeltaX=ax, anchorDeltaY=ay,
                relativeDeltaY=dy-ay, markDeltaY=mark)


def _motion_bounds(previous, sample):
    # 상승 1px → 원점 → 하강 1px처럼 직전·제출 기준 모두 작은 변화도 놓치지 않는다.
    def positions(s):
        return (s['sideX'], s['markX'], s['sideY'], s['markY'],
                s['sideY']-s['anchorY'], s['markY']-s['anchorY'])

    last = positions(previous)
    bounds = [[v, v] for v in last]
    if 'deltaY' in previous or 'motionBounds' in previous:
        bounds = previous.get('motionBounds')
        _require(isinstance(bounds, list) and len(bounds) == len(last)
                 and all(isinstance(pair, list) and len(pair) == 2
                         and all(type(n) in (float, int) for n in pair)
                         and pair[0] <= v <= pair[1] for pair, v in zip(bounds, last)),
                 'm3_return_tracking_range_missing')
    updated = [[min(lo, v), max(hi, v)] for (lo, hi), v in zip(bounds, positions(sample))]
    _require(all(hi-lo < 2 for lo, hi in updated), 'm3_return_motion_uncertain')
    return updated


def check_motion(reference, sample, previous=None):
    """기준·직전·제출 시점의 턱과 끝 표식 절대/상대 변위 중 하나라도 2px면 중단한다."""
    observation = _delta(reference, sample)
    if previous is not None:
        _validate(previous)
        _require(previous['idleReference'] == reference['idleReference'], 'm3_return_reference_changed')
        if previous['sideMode'] == REGISTERED:
            _require(sample.get('anchorFrameId') == previous['anchorFrameId']
                     and sample['anchorX'] == previous['anchorX'], 'm3_return_anchor_replaced')
        elif sample['sideMode'] == REGISTERED:
            _require(sample['anchorX'] == previous['anchorX'], 'm3_return_anchor_replaced')
        _require(hypot(sample['sideX']-previous['sideX'], sample['sideY']-previous['sideY'])
                 < reference['span'], 'm3_return_tracking_jump')
    _require(sample['sideY'] > TARGET_Y, 'm3_return_height_reached_or_passed')
    _check_shift(reference, sample)
    if previous is not None:
        _check_shift(previous, sample)
        dispatch = previous if previous['sideMode'] == START else previous.get('dispatchPose')
        if sample['sideMode'] == REGISTERED and dispatch is not None:
            _start(dispatch)
            _require(dispatch['anchorX'] == sample['anchorX'] and dispatch['idleReference'] == reference['idleReference'],
                     'm3_return_anchor_replaced')
            _check_shift(dispatch, sample)
            observation['dispatchPose'] = dict(dispatch)
    observation['motionBounds'] = _motion_bounds(previous if previous is not None else reference, sample)
    return observation


def summarize(reference, samples):
    """출력 OFF 확인 뒤 정지 화면의 차이만 보고한다. 취소된 실행의 판정을 바꾸지 않는다."""
    end = _stable(samples, REGISTERED)
    for sample in samples:
        _delta(reference, sample)
    report = _delta(reference, end)
    dy = _vertical(reference, end)
    motion = 'up' if max(dy) <= -2 else 'down' if min(dy) >= 2 else 'unresolved'
    return dict(report, motion=motion, targetSideY=TARGET_Y, targetPassed=end['sideY'] < TARGET_Y,
                heightErrorPx=end['sideY']-TARGET_Y, physicalArrivalVerified=False)

"""열린 빈 집게의 독립 M3 하강 관측. 출력 허용과 명령 귀속은 호출부에서 검사한다.

연속 두 촬영의 정지 영상 15쌍에서 턱은 모두 (771, 601)에 검출됐다.
현재 구도 모드는 첫 IDLE 원본과 첫 네 쌍으로만 배경과 시작 자세를 고정한다.
아래가 +Y다. 이 화면의 변화로 관절각·깊이·접촉·제동거리를 판정하지 않는다.
"""
from math import hypot, isfinite
from statistics import median

import cv2
import numpy as np
from PIL import Image

from learning.m3_sample_marker import jaw_marker, start_marker, verify_jaw_marker
from learning.m3_visual_measurement import (
    FixedAnchor as _Patch, _FIELDS, _anchor_region, _near, _require, _side,
)
from learning.open_side_approach import LEGACY_SIDE_VIEW, _forearm_region


START = 'm3_sample_start'
REGISTERED = 'm3_sample_registered'
_REGISTRATION = ('anchorFrameId', 'colorAnchorX', 'anchorScore', 'anchorMargin')
_FINGERS = dict(leftX=90, leftY=111, rightX=223, rightY=109, gap=133)
_POSE = dict(sideX=771, sideY=601, span=67.2, markX=802.85, markY=603.75)
# 정합 시에도 탐색 창은 기준 좌표계에 고정한다.
_OFFSET = (-83, 5)
_AX, _AY = 1584., 735.75
_SIDE = ('sideX', 'sideY', 'span', 'markX', 'markY', 'anchorX', 'anchorY', 'mappedX', 'mappedY')
_LANDMARKS = ('sideX', 'sideY', 'markX', 'markY')


def _start_span(side):
    """현재 한 장의 녹색 표식만 공간 필터링한다. 원본 턱·표식 검출은 별도로 유지한다."""
    patch = np.asarray(side)[246:455, 1010:1280]
    smooth = cv2.GaussianBlur(patch, (0, 0), 1.)
    region = _forearm_region(cv2.cvtColor(smooth, cv2.COLOR_RGB2HSV))
    _require(region is not None, 'm3_sample_start_forearm_missing')
    return float(region[2])


def _current_centers(ref, sample):
    _require(set(ref) == {'session', 'boot', 'pairsSha256', 'firstFrameId', 'firstGraySha256',
                          'anchorX', 'anchorY', 'anchorCoreX', 'span', *_LANDMARKS}
             and all(isinstance(ref[k], str) and ref[k] for k in ('session', 'boot', 'firstFrameId'))
             and all(isinstance(ref[k], str) and len(ref[k]) == 64 for k in ('pairsSha256', 'firstGraySha256'))
             and all(type(ref[k]) in (int, float) and 0 < ref[k] < 1920
                     for k in (*_LANDMARKS, 'anchorX', 'anchorY', 'anchorCoreX'))
             and type(ref['span']) is int and ref['span'] in (67, 68, 69)
             and 'sourceSide' not in sample, 'm3_sample_current_reference')
    # 같은 프레임의 원본 중심을 보존한다. 제출 후에도 원본끼리의 비교는 제출 직전 기준으로 한다.
    core = sample.get('anchorCoreX')
    raw = sample.get('colorAnchorX') if sample['sideMode'] == REGISTERED else sample['anchorX']
    _require(type(core) in (float, int) and type(raw) in (float, int)
             and abs(ref['anchorCoreX']-ref['anchorX']) < .5
             and abs(core-ref['anchorCoreX']) <= .5 and abs(core-raw) < .5, 'm3_anchor_core_changed')
    # 턱과 끝 표식의 실제 간격을 검사한다. 가동부와 고정점으로 카메라 변환을 추정하지 않는다.
    _require(all(abs((ref['mark'+axis]-ref['side'+axis]) -
                     (_POSE['mark'+axis]-_POSE['side'+axis])) <= 1 for axis in 'XY'),
             'm3_sample_start_pose_changed')
    # 시작 전에 움직인 집게를 카메라 변화로 받아들이지 않도록 기존 자세 창도 독립 유지한다.
    if sample['sideMode'] == START:
        _require(all(abs(sample[k]-_POSE[k]) <= 1 for k in _LANDMARKS)
                 and type(sample.get('startSpan')) in (int, float)
                 and abs(sample['startSpan']-sample['span']) < 2
                 and abs(sample['startSpan']-ref['span']) <= 1,
                 'm3_sample_start_pose_changed')
    bg = sample.get('background')
    _require(isinstance(bg, dict) and bg.get('firstGraySha256') == ref['firstGraySha256']
             and type(bg.get('cornerDrift')) in (float, int) and 0 <= bg['cornerDrift'] < .5
             and type(bg.get('tracked')) is int and type(bg.get('candidates')) is int
             and max(100, .4*bg['candidates']) <= bg['tracked'] <= bg['candidates'] <= 800
             and isinstance(bg.get('quadrants'), list) and len(bg['quadrants']) == 4
             and all(type(n) is int and n >= 10 for n in bg['quadrants'])
             and .9*bg['tracked'] <= sum(bg['quadrants']) <= bg['tracked'], 'm3_sample_background')
    return ref['anchorX'], ref['anchorY'], {key: ref[key] for key in _LANDMARKS}


def _centers(sample):
    ref = sample.get('idleReference')
    if isinstance(ref, dict) and 'firstFrameId' in ref:
        return _current_centers(ref, sample)
    _require('background' not in sample and 'anchorCoreX' not in sample, 'm3_sample_current_reference')
    if 'idleReference' not in sample:
        return _AX, _AY, _POSE
    _require(isinstance(ref, dict) and set(ref) == {'session', 'boot', 'pairsSha256', 'x', 'y', 'span'}
             and all(isinstance(ref[k], str) and ref[k] for k in ('session', 'boot', 'pairsSha256'))
             and len(ref['pairsSha256']) == 64
             and type(ref['x']) in (int, float) and 1583.5 <= ref['x'] <= 1585
             and type(ref['y']) in (int, float) and 735.25 <= ref['y'] <= 736.25
             and type(ref['span']) is int and ref['span'] in (67, 68), 'm3_sample_idle_reference')
    return ref['x'], ref['y'], dict(_POSE, span=ref['span'])


def _same_reference(first, other):
    _require(first.get('idleReference') == other.get('idleReference')
             and first.get('sourceSide', {}).get('registrationSha256')
             == other.get('sourceSide', {}).get('registrationSha256'), 'm3_sample_reference_changed')


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') in (START, REGISTERED)
             and all(type(sample.get(k)) in (int, float) and 0 < sample[k] < 1920 for k in _FIELDS),
             'm3_sample_measurement_missing')
    ax, ay, pose = _centers(sample)
    if 'sourceSide' in sample:
        raw = sample['sourceSide']
        _require('idleReference' in sample and isinstance(raw, dict)
                 and set(raw) == set(_SIDE) | {'registrationSha256'}
                 and isinstance(raw.get('registrationSha256'), str) and len(raw['registrationSha256']) == 64
                 and all(type(raw.get(k)) in (int, float) and 0 < raw[k] < 1920 for k in _SIDE)
                 and 55 <= raw['span'] <= 85 and max(raw['sideY'], raw['markY']) < 1080
                 and raw['markX'] > raw['sideX'] and abs(raw['markY']-raw['sideY']) <= 22
                 and 25 <= hypot(raw['markX']-raw['sideX'], raw['markY']-raw['sideY']) <= 36
                 and raw['mappedX'] == sample.get('colorAnchorX', sample['anchorX'])
                 and raw['mappedY'] == sample['anchorY'], 'm3_sample_source_invalid')
    _require(abs(sample['anchorX']-ax) <= .5 and abs(sample['anchorY']-ay) <= .5,
             'm3_sample_anchor_changed')
    if sample['sideMode'] == START:
        _require(not any(k in sample for k in _REGISTRATION), 'm3_sample_unregistered_required')
        _require(all(abs(sample[k]-center) <= 1 for k, center in pose.items()),
                 'm3_sample_start_pose_changed')
    else:
        raw = sample.get('colorAnchorX')
        _require(isinstance(sample.get('anchorFrameId'), str) and sample['anchorFrameId']
                 and type(raw) in (int, float) and ('anchorCoreX' in sample or abs(raw-ax) <= .5)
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
             and x > 0 and abs(y) <= 22 and hypot(x, y) >= 25, 'm3_sample_marker_changed')
    if sample['sideMode'] == REGISTERED and 'background' in sample:
        verify_jaw_marker(sample)
    else:
        _require('jawPose' not in sample and hypot(x, y) <= 36, 'm3_sample_marker_changed')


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
        self.idle = dict(sample['idleReference']) if 'idleReference' in sample else None
        self.x = sample['anchorX']
        zone = _anchor_region(side, anchor_offset=self._offset)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)

    def register(self, side, sample):
        _require(sample.get('sideMode') == REGISTERED, 'm3_sample_anchor_required')
        _require(sample.get('idleReference') == self.idle, 'm3_sample_reference_changed')
        super().register(side, sample)


def _raw(side, near, view_id, *, identify_anchor=False, jaw_detector=None):
    _require(view_id == LEGACY_SIDE_VIEW and all(
        isinstance(image, Image.Image) and image.mode == 'RGB' and image.size == size
        for image, size in ((side, (1920, 1080)), (near, (320, 240)))), 'm3_sample_view_changed')
    # 첫 네 장에서 고정 표식의 지정 픽셀이 검출한 노란 성분 안에 있어야 한다.
    pixel = (round(_AX), round(_AY)) if identify_anchor else None
    return dict(sideMode=START, **_side(np.asarray(side), anchor_offset=_OFFSET, anchor_pixel=pixel,
                                        jaw_detector=jaw_detector, anchor_core=jaw_detector is not None),
                **_near(np.asarray(near)))


def _observation(side, near, view_id, source, *, identify_anchor=False, jaw_detector=None):
    sample = _raw(side, near, view_id, identify_anchor=identify_anchor, jaw_detector=jaw_detector)
    if source is not None:
        _require(abs(sample['anchorX']-source['mappedX']) <= .5
                 and abs(sample['anchorY']-source['mappedY']) <= .5, 'm3_sample_anchor_projection')
        sample.update(sourceSide=source, anchorX=source['mappedX'], anchorY=source['mappedY'])
    return sample


def measure(side, near, view_id, *, anchor=None, idle=None, source=None):
    _require(idle is None or type(idle) is IdleReference, 'm3_sample_idle_reference')
    detector = None
    if idle is not None and idle.current_view:
        detector = start_marker if anchor is None else jaw_marker
    sample = _observation(side, near, view_id, source, jaw_detector=detector)
    if idle is not None:
        sample['idleReference'] = idle.match(side, sample)
        if idle.current_view and anchor is None:
            sample['startSpan'] = _start_span(side)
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
        _same_reference(samples[0], sample)
        _require(sample['sideMode'] == mode, 'm3_sample_observation_mode_changed')
    middle = dict(sideMode=mode, pairCount=len(samples))
    if 'idleReference' in samples[0]:
        middle['idleReference'] = dict(samples[0]['idleReference'])
    if 'background' in samples[0]:
        middle['anchorCoreX'] = float(median(s['anchorCoreX'] for s in samples))
        middle['background'] = max((s['background'] for s in samples), key=lambda b: b['cornerDrift']).copy()
        if mode == START:
            spans = [s['startSpan'] for s in samples]
            _require(max(spans)-min(spans) < 2, 'm3_sample_scene_unstable')
            middle['startSpan'] = float(median(spans))
        else:
            middle['jawPose'] = {k: float(median(s['jawPose'][k] for s in samples))
                                 for k in samples[0]['jawPose']}
    if 'sourceSide' in samples[0]:
        middle['sourceSide'] = dict(registrationSha256=samples[0]['sourceSide']['registrationSha256'])
        for key in _SIDE:
            values = [s['sourceSide'][key] for s in samples]
            _require(max(values)-min(values) < 2, 'm3_sample_source_unstable')
            middle['sourceSide'][key] = float(median(values))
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


def _ordered_idle(pairs, session, boundary):
    from learning.m3_feedback import validate_pair
    previous = None
    seen = {'frameId': set(), 'nearFrameId': set()}
    for pair in pairs:
        validate_pair(pair, boundary, pair['decidedAt'], session, previous)
        for key in seen:
            _require(pair[key] not in seen[key], 'm3_sample_reused_idle_image')
            seen[key].add(pair[key])
        previous = pair


def _fit(pairs, session, boot, boundary, *, current_view=False):
    from learning.action_journal import digest
    _require(len(pairs) == 4, 'm3_sample_idle_four_required')
    _ordered_idle(pairs, session, boundary)
    def center(key):
        return float(median(p['features'][key] for p in pairs))
    # 간격의 시작 허용 창만 픽셀 격자에 맞춘다. 원본 간격과 변위 계산은 반올림하지 않는다.
    ref = dict(session=session, boot=boot, pairsSha256=digest(pairs))
    if current_view:
        first = pairs[0]['features'].get('background')
        _require(isinstance(first, dict) and 'firstGraySha256' in first, 'm3_sample_background')
        _require(all(type(p['features'].get('anchorCoreX')) in (int, float) for p in pairs),
                 'm3_anchor_core_changed')
        ref.update(firstFrameId=pairs[0]['frameId'], firstGraySha256=first['firstGraySha256'],
                   span=round(center('startSpan')))
        ref.update({k: center(k) for k in (*_LANDMARKS, 'anchorX', 'anchorY', 'anchorCoreX')})
    else:
        ref.update(x=center('anchorX'), y=center('anchorY'), span=round(center('span')))
    samples = [dict(p['features'], idleReference=ref) for p in pairs]
    baseline(samples)
    return ref, samples


class IdleReference(_Patch):
    """전원 연결 뒤 IDLE 네 쌍만 사용한다. 첫 장의 무늬와 완성된 기준은 바꾸지 않는다."""

    def __init__(self, session, boot, boundary, *, current_view=False):
        _require(all(isinstance(s, str) and s for s in (session, boot))
                 and type(boundary) in (float, int) and isfinite(boundary) and boundary > 0,
                 'm3_sample_idle_boundary')
        self.session, self.boot, self.boundary = session, boot, boundary
        self.pairs = []
        self._ref = None
        self.current_view = current_view
        self._background = None

    @property
    def ready(self):
        return self._ref is not None

    def add(self, side, near, view_id, pair, *, clock, source=None):
        _require(not self.ready and len(self.pairs) < 4, 'm3_sample_reference_frozen')
        features = _observation(side, near, view_id, source, identify_anchor=self.current_view,
                                jaw_detector=start_marker if self.current_view else None)
        zone = _anchor_region(side, anchor_offset=_OFFSET)
        if not self.pairs:
            self.template = zone[9:-9, 9:-9].copy()
            if self.current_view:
                from learning.m3_sample_registration import CurrentBackground
                self._background = CurrentBackground(side)
        if self.current_view:
            features['background'] = self._background.check(side)
            features['startSpan'] = _start_span(side)
        score, margin = self._match(zone)
        self.pairs.append(dict(pair, decidedAt=clock(), features=features, idleScore=score, idleMargin=margin,
                               controlEligible=False, trainingEligible=False))
        _ordered_idle(self.pairs, self.session, self.boundary)
        if len(self.pairs) == 4:
            self._ref, _ = _fit(self.pairs, self.session, self.boot, self.boundary, current_view=self.current_view)

    def match(self, side, sample):
        _require(self.ready, 'm3_sample_idle_four_required')
        self._match(_anchor_region(side, anchor_offset=_OFFSET))
        if self.current_view:
            sample['background'] = self._background.check(side)
        return self._ref.copy()


def verify_idle_entry(calibration, entry, session, boot, boundary, *, current_view=False):
    """ARM 전에 별도 네 쌍과 첫 네 쌍의 신선도·독립성·정지 자세를 함께 대조한다."""
    _require(len(entry) == 4 and all(p.get('controlEligible') is False
             and p.get('trainingEligible') is False and .99 <= p['idleScore'] <= 1
             and .01 <= p['idleMargin'] <= 2 for p in calibration), 'm3_sample_idle_evidence')
    ref, fitted = _fit(calibration, session, boot, boundary, current_view=current_view)
    _ordered_idle(calibration + entry, session, boundary)
    baseline(fitted + [p['features'] for p in entry])
    return ref


def _delta(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 3,
             'm3_sample_baseline_required')
    _validate(sample)
    _same_reference(reference, sample)
    _require(all(abs(sample[k]-reference[k]) < 2 for k in _FINGERS), 'm3_sample_fingers_shifted')
    result = dict(sample, gapDelta=sample['gap']-reference['gap'], **_side_delta(reference, sample))
    if 'sourceSide' in sample:
        result['sourceDelta'] = _side_delta(reference['sourceSide'], sample['sourceSide'])
    return result


def _side_delta(reference, sample):
    dx, dy, mark, ay = (sample[k]-reference[k] for k in ('sideX', 'sideY', 'markY', 'anchorY'))
    ax = sample.get('colorAnchorX', sample['anchorX'])-reference['anchorX']
    _require(abs(ax) <= 1 and abs(ay) <= 1, 'm3_sample_anchor_drift')
    _require(abs(sample['span']-reference['span']) <= 8, 'm3_sample_forearm_changed')
    _require(min(dy, mark, dy-ay, mark-ay) > -4, 'm3_sample_reverse_motion')
    _require(abs(dx) < reference['span'] and dy < 2*reference['span'], 'm3_sample_tracking_range_exceeded')
    return dict(deltaX=dx, deltaY=dy, anchorDeltaX=ax, anchorDeltaY=ay,
                relativeDeltaY=dy-ay, markDeltaY=mark)


def _heights(sample):
    y, mark, anchor = sample['sideY'], sample['markY'], sample['anchorY']
    peaks = dict(peakY=y, peakMarkY=mark, peakRelativeY=y-anchor, peakRelativeMarkY=mark-anchor)
    if 'sourceSide' in sample:
        peaks.update({'source_'+k: v for k, v in _heights(sample['sourceSide']).items()})
    return peaks


def check_motion(reference, sample, previous=None):
    """턱·표식의 원시 Y와 고정점 기준 Y 각각의 누적 최고점에서 역전을 검사한다."""
    result = _delta(reference, sample)
    last = reference if previous is None else previous
    _validate(last)
    _same_reference(reference, last)
    if last['sideMode'] == REGISTERED:
        _require(sample.get('anchorFrameId') == last['anchorFrameId']
                 and sample['anchorX'] == last['anchorX'], 'm3_sample_anchor_replaced')
    elif previous is not None and sample['sideMode'] == REGISTERED:
        _require(sample['anchorX'] == last['anchorX'], 'm3_sample_anchor_replaced')
    _require(hypot(sample['sideX']-last['sideX'], sample['sideY']-last['sideY'])
             < reference['span'], 'm3_sample_tracking_jump')
    if 'sourceSide' in sample:
        raw, before = sample['sourceSide'], last['sourceSide']
        _require(hypot(raw['sideX']-before['sideX'], raw['sideY']-before['sideY'])
                 < reference['sourceSide']['span'], 'm3_sample_tracking_jump')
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
    def moved_down(delta):
        return min(delta['deltaY'], delta['relativeDeltaY'], delta['markDeltaY'],
                   delta['markDeltaY']-delta['anchorDeltaY']) >= 4
    moved = moved_down(report) and ('sourceDelta' not in report or moved_down(report['sourceDelta']))
    return dict(report, motion='down' if moved else 'unresolved', physicalArrivalVerified=False)

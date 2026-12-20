"""열린 빈 집게의 독립 M3 하강 관측. 출력 허용과 명령 귀속은 호출부에서 검사한다.

연속 두 촬영의 정지 영상 15쌍에서 턱은 모두 (771, 601)에 검출됐다.
두 촬영은 각각 저장하고 제출 전의 정합 기준은 같은 촬영에서만 선택한다.
아래가 +Y다. 이 화면의 변화로 관절각·깊이·접촉·제동거리를 판정하지 않는다.
"""
from math import hypot, isfinite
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
_POSE = dict(sideX=771, sideY=601, span=67.2, markX=802.85, markY=603.75)
# 고정점 탐색 창만 이동한다. 좌표를 보정하거나 실행 도중 기준을 다시 잡지 않는다.
_OFFSET = (-83, 5)
_AX, _AY = 1584., 735.75


def _centers(sample):
    if 'idleReference' not in sample:
        return _AX, _AY, _POSE
    ref = sample['idleReference']
    _require(isinstance(ref, dict) and set(ref) == {'session', 'boot', 'pairsSha256', 'x', 'y', 'span'}
             and all(isinstance(ref[k], str) and ref[k] for k in ('session', 'boot', 'pairsSha256'))
             and len(ref['pairsSha256']) == 64
             and type(ref['x']) in (int, float) and 1583.5 <= ref['x'] <= 1585
             and type(ref['y']) in (int, float) and 735.25 <= ref['y'] <= 736.25
             and type(ref['span']) is int and ref['span'] in (67, 68), 'm3_sample_idle_reference')
    return ref['x'], ref['y'], dict(_POSE, span=ref['span'])


def _same_reference(first, other):
    _require(first.get('idleReference') == other.get('idleReference'), 'm3_sample_reference_changed')


def _validate(sample):
    _require(isinstance(sample, dict) and sample.get('sideMode') in (START, REGISTERED)
             and all(type(sample.get(k)) in (int, float) and 0 < sample[k] < 1920 for k in _FIELDS),
             'm3_sample_measurement_missing')
    ax, ay, pose = _centers(sample)
    _require(abs(sample['anchorX']-ax) <= .5 and abs(sample['anchorY']-ay) <= .5,
             'm3_sample_anchor_changed')
    if sample['sideMode'] == START:
        _require(not any(k in sample for k in _REGISTRATION), 'm3_sample_unregistered_required')
        _require(all(abs(sample[k]-center) <= 1 for k, center in pose.items()),
                 'm3_sample_start_pose_changed')
    else:
        raw = sample.get('colorAnchorX')
        _require(isinstance(sample.get('anchorFrameId'), str) and sample['anchorFrameId']
                 and type(raw) in (int, float) and abs(raw-ax) <= .5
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
        self.idle = dict(sample['idleReference']) if 'idleReference' in sample else None
        self.x = sample['anchorX']
        zone = _anchor_region(side, anchor_offset=self._offset)
        self.template = zone[9:-9, 9:-9].copy()
        self._match(zone)

    def register(self, side, sample):
        _require(sample.get('sideMode') == REGISTERED, 'm3_sample_anchor_required')
        _require(sample.get('idleReference') == self.idle, 'm3_sample_reference_changed')
        super().register(side, sample)


def _raw(side, near, view_id):
    _require(view_id == LEGACY_SIDE_VIEW and all(
        isinstance(image, Image.Image) and image.mode == 'RGB' and image.size == size
        for image, size in ((side, (1920, 1080)), (near, (320, 240)))), 'm3_sample_view_changed')
    return dict(sideMode=START, **_side(np.asarray(side), anchor_offset=_OFFSET), **_near(np.asarray(near)))


def measure(side, near, view_id, *, anchor=None, idle=None):
    sample = _raw(side, near, view_id)
    if idle is not None:
        _require(type(idle) is IdleReference, 'm3_sample_idle_reference')
        sample['idleReference'] = idle.match(side)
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


def _fit(pairs, session, boot, boundary):
    from learning.action_journal import digest
    _require(len(pairs) == 4, 'm3_sample_idle_four_required')
    _ordered_idle(pairs, session, boundary)
    def center(key):
        return float(median(p['features'][key] for p in pairs))
    # 간격의 시작 허용 창만 픽셀 격자에 맞춘다. 원본 간격과 변위 계산은 반올림하지 않는다.
    ref = dict(session=session, boot=boot, pairsSha256=digest(pairs),
               x=center('anchorX'), y=center('anchorY'), span=round(center('span')))
    samples = [dict(p['features'], idleReference=ref) for p in pairs]
    baseline(samples)
    return ref, samples


class IdleReference(_Patch):
    """전원 연결 뒤 IDLE 네 쌍만 사용한다. 첫 장의 무늬와 완성된 기준은 바꾸지 않는다."""

    def __init__(self, session, boot, boundary):
        _require(all(isinstance(s, str) and s for s in (session, boot))
                 and type(boundary) in (float, int) and isfinite(boundary) and boundary > 0,
                 'm3_sample_idle_boundary')
        self.session, self.boot, self.boundary = session, boot, boundary
        self.pairs = []
        self._ref = None

    @property
    def ready(self):
        return self._ref is not None

    def add(self, side, near, view_id, pair, *, clock):
        _require(not self.ready and len(self.pairs) < 4, 'm3_sample_reference_frozen')
        features = _raw(side, near, view_id)
        zone = _anchor_region(side, anchor_offset=_OFFSET)
        if not self.pairs:
            self.template = zone[9:-9, 9:-9].copy()
        score, margin = self._match(zone)
        self.pairs.append(dict(pair, decidedAt=clock(), features=features, idleScore=score, idleMargin=margin,
                               controlEligible=False, trainingEligible=False))
        _ordered_idle(self.pairs, self.session, self.boundary)
        if len(self.pairs) == 4:
            self._ref, _ = _fit(self.pairs, self.session, self.boot, self.boundary)

    def match(self, side):
        _require(self.ready, 'm3_sample_idle_four_required')
        self._match(_anchor_region(side, anchor_offset=_OFFSET))
        return self._ref.copy()


def verify_idle_entry(calibration, entry, session, boot, boundary):
    """ARM 전에 별도 네 쌍과 첫 네 쌍의 신선도·독립성·정지 자세를 함께 대조한다."""
    _require(len(entry) == 4 and all(p.get('controlEligible') is False
             and p.get('trainingEligible') is False and .99 <= p['idleScore'] <= 1
             and .01 <= p['idleMargin'] <= 2 for p in calibration), 'm3_sample_idle_evidence')
    ref, fitted = _fit(calibration, session, boot, boundary)
    _ordered_idle(calibration + entry, session, boundary)
    baseline(fitted + [p['features'] for p in entry])
    return ref


def _delta(reference, sample):
    _start(reference)
    _require(type(reference.get('pairCount')) is int and reference['pairCount'] >= 3,
             'm3_sample_baseline_required')
    _validate(sample)
    _same_reference(reference, sample)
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
    _same_reference(reference, last)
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

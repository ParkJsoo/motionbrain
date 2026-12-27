"""재연결 후 정지한 열린 턱 두 쪽에서 독립적으로 구한 고정 배율과 새 외부 기준."""
import hashlib
import re

import cv2
import numpy as np

from learning.action_execution import finite
from learning.regrip_path import route_scene
from learning.sequence_approach import JITTER
from learning.table_grip import centered, stable
from learning.visual_servo import _near


def _peak_offset(line, i):
    """정수 최대점 양옆 세 점에서 구한 포물선의 꼭짓점. 이동은 반 픽셀 이내다."""
    if i == 0 or i == len(line)-1:
        return 0.
    a, b, c = map(float, line[i-1:i+2])
    return (a-c)/(2*(a-2*b+c)) if b > max(a, c) else 0.


def _registered_score(area, patch, scale, u, v):
    # 배율과 비교 영역은 정수 탐색에서 확정한다. 원본 측정 영상은 보간하지 않는다.
    template = cv2.resize(patch, None, fx=scale, fy=scale)
    h, w = template.shape
    scores = cv2.matchTemplate(area, template, cv2.TM_CCOEFF_NORMED)
    dx = _peak_offset(scores[v], u)
    dy = _peak_offset(scores[:, u], v)
    if abs(u+dx-20) > 10 or v+dy > 5:
        raise ValueError('finger_match_unverified')
    # resize와 같은 픽셀 중심을 사용해 기준 패치를 한 번만 변환한다.
    shift = (scale-1)/2
    matrix = np.array([[scale, 0., dx+shift], [0., scale, dy+shift]])
    aligned = cv2.warpAffine(patch, matrix, (w, h), borderMode=cv2.BORDER_REPLICATE)
    actual = area[v:v+h, u:u+w]
    if aligned.std() < 10 or actual.std() < 10:
        raise ValueError('finger_match_unverified')
    return float(cv2.matchTemplate(actual, aligned, cv2.TM_CCOEFF_NORMED)[0, 0])


def finger_scales(reference, current):
    """등록한 320×240 회색조 영상. 물체와 턱 사이 간격은 배율 추정에 쓰지 않는다."""
    if any(im.shape != (240, 320) or im.dtype != np.uint8 for im in (reference, current)):
        raise ValueError('invalid_finger_frame')
    result = []
    for x, w in ((32, 75), (205, 80)):
        patch = reference[:120, x:x+w]
        area = current[:140, x-20:x+w+20]
        if patch.std() < 10:
            raise ValueError('finger_reference_missing')

        def match(s):
            template = cv2.resize(patch, None, fx=s, fy=s)
            _, score, _, (u, v) = cv2.minMaxLoc(cv2.matchTemplate(area, template, cv2.TM_CCOEFF_NORMED))
            return score, s, u, v

        _, scale, u, v = max((match(i/1000) for i in range(970, 1081, 2)),
                                 key=lambda m: (m[0], -abs(m[1]-1)))
        if abs(u-20) > 10 or v > 5 or not _registered_score(area, patch, scale, u, v) >= .98:
            raise ValueError('finger_match_unverified')
        result.append(scale)
    return result


def registered_anchors(reference, samples, sources):
    """원 배율을 증명한 두 사진 모두와 새 열린 턱의 고정 좌표·배율을 대조한다."""
    if len(samples) != 2 or len(sources) != 2 or samples[0]['source'] == samples[1]['source']:
        raise ValueError('invalid_finger_sources')
    anchors = []
    for sample, data in zip(samples, sources):
        if hashlib.sha256(data).hexdigest() != sample['source']:
            raise ValueError('finger_source_changed')
        anchor = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if anchor is None or finger_scales(reference, anchor) != sample['scales']:
            raise ValueError('finger_scale_changed')
        anchors.append(anchor)
    return anchors


def verify_registered_fingers(reference, samples, sources, current):
    return verify_fixed_fingers(registered_anchors(reference, samples, sources), current)


def verify_fixed_fingers(anchors, current):
    if len(anchors) != 2 or current.shape != (240, 320) or current.dtype != np.uint8:
        raise ValueError('invalid_finger_sources')
    scores = []
    for anchor in anchors:
        if finger_scales(anchor, current) != [1., 1.]:
            raise ValueError('registered_finger_resized')
        for x, w in ((32, 75), (205, 80)):
            # 같은 구도의 검증에서는 평행 이동이나 재배율 없이 양쪽 전체를 비교한다.
            score = cv2.matchTemplate(current[:120, x:x+w], anchor[:120, x:x+w],
                                      cv2.TM_CCOEFF_NORMED)[0, 0]
            if not score >= .999:
                raise ValueError('registered_finger_moved')
            scores.append(float(score))
    return min(scores)


def register(policy, calibration):
    from learning.table_regrip import clear
    if (not isinstance(calibration, dict) or set(calibration) != {'boot', 'samples'}
            or calibration['boot'] != policy.boot or not isinstance(calibration['samples'], list)
            or len(calibration['samples']) != 2):
        raise ValueError('invalid_table_calibration')
    samples = calibration['samples']
    if (any(not isinstance(s, dict) or set(s) != {'source', 'scales', 'features'}
            or not isinstance(s['source'], str) or not re.fullmatch('[0-9a-f]{64}', s['source'])
            or not isinstance(s['scales'], list) or len(s['scales']) != 2
            or not all(finite(v) and 1 <= v <= 1.05 for v in s['scales']) for s in samples)
            or samples[0]['source'] == samples[1]['source']):
        raise ValueError('invalid_finger_samples')
    values = samples[0]['scales'] + samples[1]['scales']
    if max(values)-min(values) > .015:
        raise ValueError('inconsistent_finger_scales')
    policy.finger_range = min(values), max(values)
    old = policy.recovery_reference
    release = policy.contract['completedRelease']['settled']
    pair = [calibrated(policy, s['features']) for s in samples]
    for f in pair:
        if (not clear(f) or not centered(f) or not _near(f) or not route_scene(pair[0], release, f)
                or not open_gap(policy, f) or not policy._room(f)
                or not 0 <= f['sx'] < f['width']/2-JITTER or max(f['distalDepth']) >= 70
                or max(abs(x-y) for x, y in zip(old['sideBox'], f['sideBox'])) > 16
                or max(abs(old[k]-f[k]) for k in ('width', 'height', 'sy')) > 4
                or max(abs(x-y) for x, y in zip(old['distalDepth'], f['distalDepth'])) > 4):
            raise ValueError('calibration_pose_changed')
    if not stable(*pair, 'realign_with_wrist'):
        raise ValueError('unstable_table_calibration')
    policy.start_pair = pair
    policy.recovery_reference = pair[-1]
    policy.anchor = dict(policy.anchor, **{k: pair[-1][k] for k in ('sideBox', 'width', 'height')})


def _scaled(f, scale):
    raw = f['rawNear']
    values = {k: raw[k]/scale for k in raw if k != 'contourDistances'}
    return dict(f, **values, contourDistances=[v/scale for v in raw['contourDistances']])


def calibrated(policy, raw):
    # 큰 배율에서 여유와 간격이 더 작다. 닫기 제동도 일찍 판정한다.
    # 정지·역행 검사를 위해 원본 거리와 상자를 함께 보존한다.
    keys = ('gap', 'nx', 'ny', 'objectWidth', 'objectHeight', 'nearTop', 'leftMargin', 'rightMargin',
            'contourDistances')
    return _scaled(dict(raw, rawNear={k: raw[k] for k in keys}), policy.finger_range[1])


def other_scale(policy, f):
    return _scaled(f, policy.finger_range[0])


def open_gap(policy, f):
    low, high = policy.finger_range
    ref = policy.contract['completedRelease']['settled']['gap']
    raw = f.get('rawNear')
    return (raw is not None and f['gap'] == raw['gap']/high
            and raw['gap'] <= 150 and raw['ny'] <= 44 and centered(raw)
            and all(110 <= gap <= 145 and abs(gap-ref) <= JITTER
                    for gap in (raw['gap']/low, f['gap'])))

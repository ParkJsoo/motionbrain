"""탁상 재생 전용. 관측과 별도 영상 표기의 오차를 구하고 실행 허가는 만들지 않는다."""
import math

import cv2
import numpy as np

from learning.near_gripper_tip_observer import NearGripperTipObserver
from learning.open_side_approach import observe_open_side, observe_table_side


def _component(mask, roi, target):
    """관측기가 실제 선택한 성분만 복원한다. 상자 안의 다른 성분과 가림은 채우지 않는다."""
    x, y, xx, yy = roi
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask[y:yy, x:xx])
    bx, by, w, h = target['bbox']
    match = np.flatnonzero(np.all(stats[1:] == [bx-x, by-y, w, h, target['area']], axis=1))
    if len(match) != 1:
        raise ValueError('component_identity_ambiguous')
    return np.nonzero(labels == 1+match[0]) + np.array([[y], [x]])


def _finger(mask, roi, target, left):
    ys, xs = _component(mask, roi, target)
    bottom = ys > ys.max()-8
    tip = [float(xs[bottom].mean()), float(ys[bottom].mean())]
    inside = int((max if left else min)(xs[bottom]))
    # 행마다 같은 가중치. 영상 아래쪽이 +Y, 오른쪽으로 기울면 양수.
    rows = np.unique(ys)
    centers = [xs[ys == row].mean() for row in rows]
    angle = math.degrees(math.atan(np.polyfit(rows, centers, 1)[0]))
    return tip, inside, angle


def near_geometry(near):
    rgb = np.asarray(near.convert('RGB'))
    ok, raw = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if not ok:
        raise ValueError('near_encode_failed')
    observer = NearGripperTipObserver(policy_version=3)
    data = observer.observe(raw.tobytes())
    policy = observer.policy
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    dark = np.uint8(hsv[:, :, 2] < policy['blackMaximumValue'])
    left, li, la = _finger(dark, policy['leftRoi'], data['components']['left'], True)
    right, ri, ra = _finger(dark, policy['rightRoi'], data['components']['right'], False)
    pink = cv2.inRange(hsv, np.uint8(policy['objectHsvLow']), np.uint8(policy['objectHsvHigh']))
    mask = np.zeros_like(pink)
    fragments = data['objectFragments']['components']
    for target in fragments:
        ys, xs = _component(pink, policy['objectRoi'], target)
        mask[ys, xs] = 1
    return dict(nearBox=data['object']['bbox'], left=left, right=right, inner=[li, ri],
                axisDeg=[la, ra], gap=data['state'][2], innerGap=ri-li,
                fragments=len(fragments), objectPixels=int(mask.sum())), mask


def measure(policy, side, near):
    rgb = np.asarray(side.convert('RGB'))
    result = {}
    mask = None
    try:
        result, mask = near_geometry(near)
    except ValueError as exc:
        result['nearFailure'] = str(exc)
    try:
        try:
            observed = observe_table_side(rgb, view_id=policy.view_id, anchor_box=policy.anchor['sideBox'])
        except ValueError as exc:
            # 구도 불일치는 보존하고, 단독 외부 좌표 오차만 따로 잰다.
            result['tableFailure'] = str(exc)
            observed = observe_open_side(rgb, view_id=policy.view_id, check_repeated_tip=True)
        result.update(sideBox=observed['box'], sideTip=observed['toolPoint'],
                      tracking=observed['trackingMode'])
    except ValueError as exc:
        result['sideFailure'] = str(exc)
    return result, mask


def _points(value, shape, width, height):
    data = np.asarray(value)
    if data.shape != shape or data.dtype.kind not in 'iuf' or not np.isfinite(data).all() or (data < 0).any() or (
            data >= [width, height]).any():
        raise ValueError('invalid_label_points')
    return data.astype(float)


def score(g, mask, label, view):
    """정답이 없는 항목은 제외한다. 표기가 있는데 검출이 빠진 항목은 null을 남긴다."""
    if label['visibility'] not in ('visible', 'partial', 'unknown'):
        raise ValueError('invalid_visibility')
    if label['visibility'] == 'unknown':
        return dict(visibility='unknown', metrics={})
    errors = {}
    if view == 'side':
        if label['tip'] is not None:
            tip = _points(label['tip'], (2,), 1920, 1080)
            errors['sideTipPx'] = math.dist(tip, g['sideTip']) if 'sideTip' in g else None
        if label['box'] is not None:
            x, y, w, h = _points(np.reshape(label['box'], (2, 2)), (2, 2), 1920, 1080).ravel()
            if min(w, h) <= 0 or x+w > 1920 or y+h > 1080:
                raise ValueError('invalid_box_extent')
            errors['sideBoxIoU'] = None
            if 'sideBox' in g:
                a, b, c, d = g['sideBox']
                common = max(0, min(a+c, x+w)-max(a, x))*max(0, min(b+d, y+h)-max(b, y))
                errors['sideBoxIoU'] = float(common/(w*h+c*d-common))
    elif view == 'near':
        for key in ('left', 'right'):
            if label[key] is not None:
                tip = _points(label[key], (2,), 320, 240)
                errors[key+'Px'] = math.dist(tip, g[key]) if key in g else None
        if label['inner'] is not None:
            a, b = _points(label['inner'], (2,), 320, 320)
            if a >= b:
                raise ValueError('invalid_inner_order')
            errors['innerMaxPx'] = max(abs(a-g['inner'][0]), abs(b-g['inner'][1])) if 'inner' in g else None
        poly = label['polygon']
        if poly is not None:
            points = _points(poly, (len(poly), 2), 320, 240).round().astype(np.int32)
            if len(poly) < 3 or (points >= [320, 240]).any() or cv2.contourArea(points) < 1:
                raise ValueError('invalid_object_polygon')
            ref = cv2.fillPoly(np.zeros((240, 320), np.uint8), [points], 1)
            errors['nearMaskIoU'] = (float((mask & ref).sum()/(mask | ref).sum())
                                     if mask is not None else None)
    else:
        raise ValueError('unknown_label_view')
    return dict(visibility=label['visibility'], metrics=errors)

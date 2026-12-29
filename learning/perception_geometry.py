"""탁상 재생 전용. 관측과 별도 영상 표기의 오차를 구하고 실행 허가는 만들지 않는다."""
import math

import cv2
import numpy as np

from learning.near_gripper_tip_observer import NearGripperTipObserver, _object, _tip, observer_policy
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


def _finger(ys, xs, left):
    bottom = ys > ys.max()-8
    tip = [float(xs[bottom].mean()), float(ys[bottom].mean())]
    inside = int((max if left else min)(xs[bottom]))
    # 행마다 같은 가중치. 영상 아래쪽이 +Y, 오른쪽으로 기울면 양수.
    counts = np.bincount(ys)
    rows = np.flatnonzero(counts)
    centers = np.bincount(ys, weights=xs)[rows] / counts[rows]
    angle = math.degrees(math.atan(np.polyfit(rows, centers, 1)[0]))
    return tip, inside, angle


def _pivots(hsv):
    """현재 근접 구도의 노란 받침과 어두운 연결부 안쪽의 밝은 회전축 두 개."""
    mount = observer_policy(version=6)['centerMount']
    x, y, xx, yy = mount['yellowRoi']
    yellow = cv2.inRange(hsv[y:yy, x:xx], tuple(mount['hsvLow']), tuple(mount['hsvHigh']))
    if np.count_nonzero(yellow) < yellow.size * mount['minYellowFraction']:
        raise ValueError('near_linkage_mount_missing')
    # 창 경계에 잘린 배경을 축으로 세지 않도록 원본 전체에서 성분을 나눈다.
    candidates = []
    for threshold in (95, 100):
        _, _, stats, centers = cv2.connectedComponentsWithStats(np.uint8(hsv[:, :, 2] >= threshold))
        candidates.append([(cx, cy) for (_, _, w, h, area), (cx, cy) in zip(stats[1:], centers[1:])
                           if 10 <= w <= 21 and 10 <= h <= 22 and 50 <= area <= 300])
    # 양쪽 축이 모두 안으로 내려온 구도와 열린 구도를 섞지 않는다.
    opened = ((35, 80), (230, 275))
    narrow = ((87, 118), (188, 220))

    def window(xs, ymin, ymax):
        return [[(x, y) for x, y in group if ymin <= y <= ymax and
                 any(lo <= x <= hi for lo, hi in xs)] for group in candidates]

    wide = window(opened, 45, 87)
    close = window(narrow, 90, 112)
    if any(wide) and any(close):
        raise ValueError('near_linkage_pivot_ambiguous')
    contracted = any(close)
    pivots = []
    for lo, hi in (narrow if contracted else opened):
        matches = []
        for group in (close if contracted else wide):
            points = [point for point in group if lo <= point[0] <= hi]
            if len(points) > 1:
                raise ValueError('near_linkage_pivot_ambiguous')
            matches.extend(points)
        if not matches or np.ptp(matches, axis=0).max() > 4:
            raise ValueError('near_linkage_pivot_ambiguous')
        pivots.append(matches[0])
    if abs(pivots[0][1] - pivots[1][1]) > 6:
        raise ValueError('near_linkage_pivot_mismatch')
    return np.asarray(pivots), contracted


def _shaft(ys, xs, target, pivot, direction, start, contracted):
    """회전축 아래의 한쪽 턱이 끊김 없이 안쪽으로 기울고 끝에서 좁아지는지 확인한다."""
    px, py = pivot
    tx, ty = target['point']
    dy, dx = ty-py, direction*(tx-px)
    if contracted:
        valid = 87 <= dy <= 106 and 14 <= dx <= 30
    else:
        valid = 102 <= dy <= 115 and 22 <= dx <= 36
    if not valid:
        raise ValueError('near_linkage_length')
    # 양쪽이 함께 가려져도 잘린 단면을 턱끝으로 채택하지 않는다.
    widths = np.bincount(ys-start)
    if (ys.min() != start or widths[:-8].min() < (12 if contracted else 15) or widths.max() > 40
            or np.abs(np.diff(widths[-9:])).max() > 8
            or widths[-1] > 13 or widths[-1] >= .7 * widths[-9]):
        raise ValueError('near_linkage_tip_obscured')
    # 한두 행에 붙은 가는 선은 안쪽 경계의 근거가 될 수 없다.
    inner = [np.max(direction*xs[ys == y]) for y in range(int(ty)-7, int(ty)+1)]
    if max(inner) - np.median(inner) > 3:
        raise ValueError('near_linkage_edge_unsupported')
    _, _, angle = _finger(ys, xs, direction == 1)
    if not 3 <= direction*angle <= 14:
        raise ValueError('near_linkage_axis')


def _connected(value, pivot, mid, start):
    """축 양옆의 어두운 고리와 턱 몸체가 해당 축 근처에서 직접 이어져야 한다."""
    px, py = map(round, pivot)
    x0 = px-24
    _, labels = cv2.connectedComponents(np.uint8(value[py:start+1, x0:px+25] < 100))
    shaft = labels[-1, round(mid)-x0] if x0 <= round(mid) < px+25 else 0
    if not shaft or shaft not in labels[0, :24] or shaft not in labels[0, 25:]:
        raise ValueError('near_linkage_disconnected')
    line = np.arange(py+11, start)
    # 축 무게중심은 소수 좌표를 유지하고 영상에 대입할 때 한 번만 반올림한다.
    path = np.rint(np.interp(line, [pivot[1]+11, start], [pivot[0], mid])).astype(int)
    if not (value[line[:, None], path[:, None]+np.arange(-2, 3)] < 85).all():
        raise ValueError('near_linkage_disconnected')


def _visible_edges(hsv, policy, obj, start):
    """분홍 성분에서 직접 보이는 행만 쓴다. 턱 뒤의 물체 윤곽을 복원하지 않는다."""
    pink = cv2.inRange(hsv, np.uint8(policy['objectHsvLow']), np.uint8(policy['objectHsvHigh']))
    ys, xs = _component(pink, policy['objectRoi'], obj)
    _, y, w, h = obj['bbox']
    if not (y < start and h >= 75 and obj['area'] >= .78*w*h):
        raise ValueError('near_linkage_object_incomplete')
    # JPEG 경계에 남은 짧은 색 띠를 기둥의 외곽으로 오인하지 않는다.
    # 행별로 9픽셀 이상 이어진 부분만 검사하며 원본 마스크나 중심은 바꾸지 않는다.
    visible = np.zeros_like(pink)
    visible[ys, xs] = 1
    body = visible[start:y+h-10]
    core = cv2.morphologyEx(body, cv2.MORPH_OPEN, np.ones((1, 9), np.uint8))
    left = core.argmax(axis=1)
    right = core.shape[1]-1-core[:, ::-1].argmax(axis=1)
    widths = core.sum(axis=1)
    if (len(widths) < 45 or widths.min() < .45*w or np.any(right-left+1 != widths)
            or (body-core).sum() > .01 * body.sum()):
        raise ValueError('near_linkage_object_occluded')
    return visible, (left, right)


def _edge_gap(ys, xs, edges, sign, bottom):
    """각 행에서 보이는 턱과 물체 경계 사이의 빈 픽셀 수를 대조한다."""
    visible, sides = edges
    edge = sides[0 if sign == 1 else 1]
    if visible[ys, xs].any() or bottom < ys.max()-8 or ys.max() < ys.min()+len(edge)-1:
        raise ValueError('near_linkage_contour_unverified')
    inside = np.full(len(visible), -visible.shape[1])
    np.maximum.at(inside, ys, sign*xs)
    contour = inside[ys.min():ys.max()+1]
    # 분홍색이 턱을 덮거나 그림자가 붙어도 두 마스크는 서로 겹치지 않을 수 있다.
    # 몸체 대비 돌출량과 끝 8행에서 내측 바로 옆에 보이는 분리선을 함께 확인한다.
    extent = contour[-8:].max() - np.median(contour[20:30])
    adjacent = sign * (contour[-8:]+1)
    if (not 5 <= extent <= 10 or np.abs(np.diff(contour)).max() > 4
            or visible[np.arange(ys.max()-7, ys.max()+1), adjacent].any()):
        raise ValueError('near_linkage_edge_unsupported')
    gaps = sign*edge - contour[:len(edge)] - 1
    if gaps.min() < 0 or np.median(gaps) > 6 or np.percentile(gaps, 90) > 12:
        raise ValueError('near_linkage_contour_unverified')
    return dict(rows=len(gaps), medianPx=float(np.median(gaps)), minimumPx=int(gaps.min()))


def _linked_jaws(hsv):
    """연결 막대가 턱에 붙는 구도의 재생 전용 측정."""
    pivots, contracted = _pivots(hsv)
    policy = observer_policy(version=3)
    start, end = (122, 212) if contracted else (100, 204)
    policy.update(leftRoi=[20, start, 160, end], rightRoi=[160, start, 300, end])
    obj, fragments = _object(hsv, policy)
    x, y, w, h = obj['bbox']
    x0, y0, x1, y1 = policy['objectRoi']
    # 이 구도에서 보이는 기둥의 일부 띠만 남으면 상대 위치를 보고하지 않는다.
    if (len(fragments['components']) != 1 or not (x0 < x < x+w < x1 and y0 < y < y+h < y1)
            or not (45 <= w <= 80 and 1.35*w <= h <= 2*w and obj['area'] >= .7*w*h)):
        raise ValueError('near_linkage_object_incomplete')
    edges = _visible_edges(hsv, policy, obj, start) if contracted else None
    tips = []
    gaps = {}
    primary = policy['blackMaximumValue']
    for threshold in (primary-10, primary, primary+10):
        check = dict(policy, blackMaximumValue=threshold)
        mask = np.uint8(hsv[:, :, 2] < threshold)
        pair = {}
        for name, pivot, sign in zip(('left', 'right'), pivots, (1, -1)):
            roi = check[name+'Roi']
            finger = _tip(hsv, roi, check)
            ys, xs = _component(mask, roi, finger)
            _shaft(ys, xs, finger, pivot, sign, start, contracted)
            if threshold == primary:
                _connected(hsv[:, :, 2], pivot, xs[ys == roi[1]].mean(), roi[1])
                # 보조 밝기 기준은 턱끝의 위치와 모양만 교차 확인한다.
                if contracted:
                    gaps[name] = _edge_gap(ys, xs, edges, sign, y+h)
            pair[name] = finger
        l, r = pair['left'], pair['right']
        if (abs(l['point'][1]-r['point'][1]) > 4
                or not contracted and (l['bbox'][0]+l['bbox'][2] >= x or r['bbox'][0] <= x+w)):
            raise ValueError('near_linkage_separation')
        tips.append([l['point'], r['point']])
        if threshold == primary:
            components = pair
    if np.max(np.ptp(tips, axis=0)) > 3:
        raise ValueError('near_linkage_tip_unstable')
    return policy, dict(components=components, object=obj, objectFragments=fragments,
                        pivots=pivots.tolist(), visibleEdgeGaps=gaps)


def near_geometry(near):
    rgb = np.asarray(near.convert('RGB'))
    ok, raw = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if not ok:
        raise ValueError('near_encode_failed')
    observer = NearGripperTipObserver(policy_version=3)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    try:
        data = observer.observe(raw.tobytes())
        policy = observer.policy
    except ValueError as exc:
        if str(exc) != 'near_tip_missing_or_ambiguous':
            raise
        policy, data = _linked_jaws(hsv)
    dark = np.uint8(hsv[:, :, 2] < policy['blackMaximumValue'])
    left, li, la = _finger(*_component(dark, policy['leftRoi'], data['components']['left']), True)
    right, ri, ra = _finger(*_component(dark, policy['rightRoi'], data['components']['right']), False)
    pink = cv2.inRange(hsv, np.uint8(policy['objectHsvLow']), np.uint8(policy['objectHsvHigh']))
    mask = np.zeros_like(pink)
    fragments = data['objectFragments']['components']
    for target in fragments:
        ys, xs = _component(pink, policy['objectRoi'], target)
        mask[ys, xs] = 1
    # 좌표 표기용 left/right는 아래 8행의 무게중심이다. 정책의 상대 y는 맨 끝 행 기준이다.
    (lx, ly), (rx, ry) = (data['components'][k]['point'] for k in ('left', 'right'))
    cx, cy = data['object']['center']
    result = dict(nearBox=data['object']['bbox'], left=left, right=right, inner=[li, ri],
                  axisDeg=[la, ra], gap=rx-lx, innerGap=ri-li,
                  fragments=len(fragments), objectPixels=int(mask.sum()), tipBottomY=[ly, ry],
                  objectOffsetFromBottomPx=[cx-(lx+rx)/2, cy-(ly+ry)/2])
    if 'pivots' in data:
        result.update(nearMethod='linked_jaws_v1', pivots=data['pivots'],
                      primaryNearFailure='near_tip_missing_or_ambiguous')
        if data['visibleEdgeGaps']:
            result.update(nearMethod='narrow_jaws_v1', visibleEdgeGaps=data['visibleEdgeGaps'])
    return result, mask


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

"""현재 구도 M3 하강 중 노란 하트와 같은 검은 턱의 상대 위치 검사.

한 번의 하강에서 관측한 투영 범위만 다룬다. 턱의 왼쪽 끝과 색 중심의
원본 좌표는 바꾸지 않는다. 영상 기울기는 관절각이 아니다.
"""
from math import atan, degrees, hypot, isfinite

import cv2
import numpy as np

from learning.m3_visual_measurement import _distal, _require, _yellow


def _edges(jaw):
    # 앞쪽 끝 5열과 스티커를 피해서 아래쪽 직선을 추정한다.
    rows = np.arange(jaw.shape[0])[:, None] - 80
    low = np.where(jaw, rows, -81).max(axis=0)[54:94]
    high = np.where(jaw, rows, 56).min(axis=0)[9:53]
    _require(low.min() > -80 and low.max() < 55 and high.min() > -80 and high.max() < 55,
             'm3_jaw_edge_missing')
    columns = np.arange(50., 90.)
    centered = columns - columns.mean()
    slope = float(centered @ low / (centered @ centered))
    tangent = np.array([1., slope]) / hypot(1, slope)
    normal = np.array([-tangent[1], tangent[0]])
    bottom = np.column_stack((columns, low)) @ normal
    top = np.column_stack((np.arange(5., 49.), high)) @ normal
    lower, upper = float(np.median(bottom)), float(np.median(top))
    _require(np.max(abs(bottom-lower)) <= 1 and np.mean(abs(top-upper) <= 1) >= .9,
             'm3_jaw_edges_inconsistent')
    y, x = np.nonzero(jaw)
    front = float(np.min((x-4)*tangent[0] + (y-80)*tangent[1]))
    return dict(slope=slope, lower=lower, upper=upper, front=front), tangent, normal


def verify_jaw_marker(sample):
    pose = sample.get('jawPose')
    _require(isinstance(pose, dict) and set(pose) == {'slope', 'front', 'upper', 'lower'}
             and all(type(v) in (int, float) and isfinite(v) for v in pose.values()),
             'm3_jaw_pose_missing')
    slope = pose['slope']
    width = pose['lower'] - pose['upper']
    _require(-54 <= degrees(atan(slope)) <= -42 and 34 <= width <= 51
             and abs(pose['front']) <= 5 and abs(pose['upper']) <= 2, 'm3_jaw_pose_changed')
    dx = sample['markX'] - sample['sideX']
    dy = sample['markY'] - round(sample['sideY'])
    length = hypot(1, slope)
    along = (dx + slope*dy)/length - pose['front']
    inset = pose['lower'] - (dy - slope*dx)/length
    # 36쌍에서 끝면까지 18.5~23px, 아래 변까지 9.4~11.3px.
    _require(18 <= along <= 24 and 9 <= inset <= 12 and .80 <= hypot(dx, dy)/width <= .95,
             'm3_sample_marker_changed')


def _inside(mark, contour, lower, normal, *, jaw=None):
    outside = mark & (contour == 0)
    if not outside.any():
        return True
    # 단 한 개의 경계 픽셀만 양자화로 설명 가능한지 검사한다. 그 픽셀의
    # 정사각형은 실측 모서리와 겹치고, 표식의 내부와 구별되어야 한다.
    if np.count_nonzero(outside) != 1:
        return False
    kernel = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    core = cv2.morphologyEx(mark.astype(np.uint8), cv2.MORPH_OPEN, kernel)
    if not cv2.dilate(contour, kernel)[outside].all():
        return False
    y, x = np.argwhere(outside)[0]
    if core[outside].any():
        # 기울어진 턱에서는 십자 열기 마지막 팽창으로 계단 모서리 한 점이 복원된다.
        # 두 안쪽 이웃 모두 원래 검은 턱에 속하고 한 쪽만 색이 겹치는 경우만 구분한다.
        if (jaw is None or x == 0 or y == 0 or x+1 >= mark.shape[1] or y+1 >= mark.shape[0]
                or not (normal > 0).all() or not jaw[y-1, x] or not jaw[y, x-1]
                or contour[y+1, x] or contour[y, x+1]
                or mark[y-1, x] == mark[y, x-1]):
            return False
        square = cv2.morphologyEx(mark.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        if square[y, x]:
            return False
    distance = abs(float(np.array([x, y-28]) @ normal) - lower)
    return distance <= .5 * np.abs(normal).sum()


def _return_body(mark, contour, jaw, lower, normal):
    """모서리로만 닿은 점은 모양 판독에서 분리하고, 원본 위치와 가장자리는 모두 검사한다."""
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mark.astype(np.uint8), connectivity=4)
    label = 1 + int(np.argmax(stats[1:, 4]))
    body = labels == label
    fringe = mark & ~body
    if not fringe.any():
        return body
    _require((stats[labels[fringe], 4] == 1).all() and body.sum() >= 240,
             'm3_distal_shape_changed')
    # 작은 별도 성분이라도 중심이 흔들리거나 턱의 실측 직선과 만나지 않으면 거부한다.
    offset = np.argwhere(body).mean(axis=0) - np.argwhere(mark).mean(axis=0)
    _require(np.linalg.norm(offset) < .5, 'm3_distal_center_changed')
    for y, x in np.argwhere(fringe):
        gap = abs(float(np.array([x, y-28]) @ normal) - lower)
        _require(gap <= .5 * np.abs(normal).sum(), 'm3_distal_mark_hidden')
        if not contour[y, x]:
            _require(0 < x < mark.shape[1]-1 and 0 < y < mark.shape[0]-1
                     and jaw[y-1, x] and jaw[y, x-1] and not contour[y+1, x] and not contour[y, x+1]
                     and body[y-1:y+2, x-1:x+2].any(), 'm3_distal_mark_hidden')
    return body


def _heart_notch(mark, center, tangent, normal):
    # 단순 사다리꼴도 폭의 비대칭 검사를 통과할 수 있다. 위쪽의 두 돌출부
    # 사이에서 중심선 부근으로 적어도 2px 들어간 홈을 확인한다.
    contours, _ = cv2.findContours(mark.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if len(contours) != 1:
        return False
    contour = contours[0]
    try:
        defects = cv2.convexityDefects(contour, cv2.convexHull(contour, returnPoints=False))
    except cv2.error:
        return False
    # OpenCV 4는 (N, 1, 4), 5는 (N, 4)로 같은 홈 정보를 반환한다.
    if defects is None or defects.shape[1:] not in ((1, 4), (4,)):
        return False
    offsets = contour[:, 0] - center
    u, v = offsets @ tangent, offsets @ normal
    return any(depth >= 2*256 and u[start]*u[end] < 0 and abs(u[mid]) <= 3 and v[mid] < 0
               for start, end, mid, depth in defects.reshape(-1, 4))


def _reject_duplicates(yellow, component):
    # 창 밖 꼬리 때문에 작은 후보의 밀도가 달라질 수 있어 기존 창에서도 대조한다.
    # 좁은 창에서 잘린 하트는 넓은 창에서 확인한 동일 성분일 때만 허용한다.
    for roi in (np.s_[:, :], np.s_[7:64, 4:52], np.s_[7:64, 4:]):
        _, ids, boxes, _ = cv2.connectedComponentsWithStats(yellow[roi])
        for i, (_, _, w, h, area) in enumerate(boxes[1:], 1):
            if 8 <= w <= 30 and 8 <= h <= 29 and area >= .45*w*h:
                _require(np.all(component[roi][ids == i]), 'm3_distal_mark_ambiguous')
    y, x = np.nonzero(component)
    w, h = int(np.ptp(x))+1, int(np.ptp(y))+1
    _require(w <= 30 and h <= 29 and len(x) >= .45*w*h, 'm3_distal_shape_changed')


def jaw_marker(hsv, x, y, *, check_step=False):
    left, top = x-4, round(y)-80
    _require(0 <= left <= hsv.shape[1]-100 and 0 <= top <= hsv.shape[0]-136, 'm3_jaw_clipped')
    patch = hsv[top:top+136, left:left+100]
    _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch[:, :, 2] < 90))
    jaws = [i for i, (bx, _, w, _, area) in enumerate(stats[1:], 1)
            if bx == 4 and w >= 90 and area >= 500]
    _require(len(jaws) == 1, 'm3_distal_contour_missing')
    jaw = labels == jaws[0]
    _require(np.count_nonzero(jaw[:, 4:9]) >= 20, 'm3_distal_mark_hidden')
    pose, tangent, normal = _edges(jaw)
    # 원본 성분 하나만 검사한다. 바깥의 같은 색이나 잘린 표식은 인정하지 않는다.
    # 이전 외곽 탐색창과 확장 창 모두에서 작은 노란 후보도 중복으로 거부한다.
    window = patch[45:116, :68]
    center, component = _yellow(window, component=True)
    yellow = cv2.inRange(window, (15, 55, 60), (40, 255, 255))
    _reject_duplicates(yellow, component)
    roi = np.s_[52:109, 4:68]
    mark = component[7:64, 4:68]
    _require(mark.sum() == component.sum() and not mark[:, 0].any()
             and not mark[0].any() and not mark[-1].any(), 'm3_distal_mark_clipped')
    center = center - [4, 7]
    contours, _ = cv2.findContours(jaw.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    inside = np.zeros(jaw.shape, np.uint8)
    cv2.drawContours(inside, contours, -1, 255, cv2.FILLED)
    body = _return_body(mark, inside[roi], jaw[roi], pose['lower'], normal) if check_step else mark
    _require(_inside(body, inside[roi], pose['lower'], normal, jaw=jaw[roi] if check_step else None),
             'm3_distal_mark_hidden')
    my, mx = np.nonzero(mark)
    shape = np.column_stack((mx, my)) - center
    u, v = shape @ tangent, shape @ normal
    # 하트의 두 돌출부가 아래쪽 꼭짓점보다 넓다. 같은 색 원이나 타원과 구분한다.
    _require(240 <= len(mx) <= 360 and np.mean(u*u*v) < -.10*np.mean(u*u)*np.std(v)
             and _heart_notch(body, center, tangent, normal),
             'm3_distal_shape_changed')
    result = dict(markX=float(center[0]+x), markY=float(center[1]+top+52), jawPose=pose)
    verify_jaw_marker(dict(result, sideX=x, sideY=y))
    return result


def start_marker(hsv, x, y):
    """시작 검사와 구동 중 추적기가 같은 표식을 읽을 때만 제출 후보로 쓴다."""
    initial = _distal(hsv, x, y)
    tracking = jaw_marker(hsv, x, y)
    _require(all(abs(initial[k]-tracking[k]) < 1e-6 for k in initial), 'm3_distal_center_changed')
    return initial

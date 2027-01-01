"""열린 팔의 측면 1080p RGB 영상에서 집게 끝과 세워진 분홍 물체를 독립 판독한다."""
from itertools import combinations

import cv2
import numpy as np

from learning.pink_prism_height import (_pink_mask, jaw_occluded_prism_candidate,
                                       open_scene_prism_candidate)


def _forearm_pairs(hsv, *, green_core=False, verify_support=False):
    # 전완에 붙은 녹색 표식 두 개로 탐색 창의 중심·크기를 정한다.
    mask = cv2.inRange(hsv, (45, 24, 50), (90, 180, 230))
    if verify_support:
        _, original, bounds, centers_raw = cv2.connectedComponentsWithStats(mask)
    if green_core:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    _, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    marks = []
    for (x, y, w, h, area), center in zip(stats[1:], centers[1:]):
        if 16 <= w <= 65 and 15 <= h <= 65 and area >= 220:
            clipped = x == 0 or y == 0 or x + w == mask.shape[1] or y + h == mask.shape[0]
            marks.append((center, clipped))
    pairs = []
    for (left, left_clipped), (right, right_clipped) in combinations(
            sorted(marks, key=lambda item: item[0][0]), 2):
        dx, dy = right - left
        span = float(np.hypot(dx, dy))
        if 55 <= span <= 85 and 30 < dx < 82 and dy < 0:
            if left_clipped or right_clipped:
                raise ValueError('side_forearm_marker_clipped')
            if verify_support:
                # 가는 돌기를 제거해도 원본에서 잘리거나 다른 성분과 합쳐진 표식은 제외한다.
                for mark in (left, right):
                    u, v = np.rint(mark).astype(int)
                    label = original[v, u]
                    x, y, w, h, area = bounds[label]
                    if not label or not x or not y or x+w == mask.shape[1] or y+h == mask.shape[0]:
                        raise ValueError('side_forearm_marker_clipped')
                    if area < 220 or max(w, h) > 85 or np.linalg.norm(centers_raw[label]-mark) > 8:
                        raise ValueError('side_forearm_core_unverified')
            pairs.append((left, right, span))
    return pairs


def _forearm_window(left, right, span):
    # 표식 축의 연장점은 창을 배치하는 용도다. 반환할 집게 끝은 원본 픽셀에서 측정한다.
    cx, cy = left - 2.6 * (right - left) + (0., .22 * span)
    return cx, cy, span


def _forearm_regions(hsv, *, green_core=False):
    return [_forearm_window(*pair) for pair in _forearm_pairs(hsv, green_core=green_core)]


def _forearm_region(hsv):
    pairs = _forearm_regions(hsv)
    if len(pairs) > 1:
        raise ValueError('side_forearm_pair_missing_or_ambiguous')
    return pairs[0] if pairs else None


class _NearMarkerEdge(ValueError):
    """유일한 검은 턱 윤곽이 표식 기준 최소 수평 간격에 걸린 경우."""

    def __init__(self, tip):
        super().__init__('side_jaw_contour_missing_or_ambiguous')
        self.tip = tip


def _paired_marker_tip(rgb, cx, cy, span, *, closing=False):
    x0, x1 = round(cx - 4.7 * span), round(cx + .8 * span)
    y0, y1 = round(cy - 1.3 * span), round(cy + 3.4 * span)
    if closing:
        # 끝점 아래의 턱 하단까지 검사한다. 끝점 자체의 한계는 3.4배로 유지한다.
        y1 += 28
    if not (0 <= x0 < x1 <= rgb.shape[1] and 0 <= y0 < y1 <= rgb.shape[0]):
        raise ValueError('side_jaw_search_region_clipped')

    mask = np.uint8(rgb[y0:y1, x0:x1].max(axis=2) < 90)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    components = 0
    near_edge = None
    for label, (x, y, w, h, area) in enumerate(stats[1:], 1):
        tip_x = int(x0 + x)
        if w < 1.4 * span or area < .35 * span ** 2 or tip_x + w < cx - .55 * span:
            continue
        components += 1
        # 보이는 왼쪽 끝 5개 열만 사용한다. 창 경계가 끝점을 가르면 보류한다.
        ys = np.nonzero(labels[y:y+h, x:x+5] == label)[0] + y
        if len(ys) < 4:
            continue
        tip_y = float(y0 + np.median(ys))
        if x < 2 and -.9 * span < tip_y - cy < 2.8 * span:
            raise ValueError('side_jaw_tip_clipped')
        # Forearm marker pixels can move the estimated center by a few pixels
        # while the same visible jaw edge stays fixed near this boundary.
        if not 1.85 * span < cx - tip_x < 4.45 * span:
            if (0 < cx-tip_x <= 1.85*span and -.9*span < tip_y-cy < 2.8*span
                    and ys.min() > 0 and ys.max() < mask.shape[0]-1):
                near_edge = (tip_x, tip_y)
            continue
        if ys.min() == 0 or ys.max() == mask.shape[0] - 1:
            raise ValueError('side_jaw_tip_clipped')
        if closing:
            # 열린 턱 창 아래의 추가 후보만 반환한다.
            if 2.8 * span <= tip_y - cy < 3.4 * span and x >= 2 and y+h < mask.shape[0]:
                candidates.append((tip_x, tip_y))
        elif -.9 * span < tip_y - cy < 2.8 * span:
            candidates.append((tip_x, tip_y))
    if closing and components != 1:
        raise ValueError('closing_jaw_ambiguous')
    if components == 1 and near_edge is not None:
        raise _NearMarkerEdge(near_edge)
    if len(candidates) != 1:
        raise ValueError('side_jaw_contour_missing_or_ambiguous')
    return candidates[0]


def _compact_patches(hsv, lower, upper, limits, *, remove_thin_edges=False):
    mask = cv2.inRange(hsv, lower, upper)
    kernel = np.ones((3, 3), np.uint8)
    if remove_thin_edges:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    _, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    min_w, max_w, min_h, max_h, min_area = limits
    for label, ((x, y, w, h, area), center) in enumerate(zip(stats[1:], centers[1:]), 1):
        if (min_w <= w <= max_w and min_h <= h <= max_h and area >= min_area
                and area >= .49*w*h and x > 0 and y > 0
                and x+w < mask.shape[1] and y+h < mask.shape[0]):
            yield center, (x, y, w, h), labels[y:y+h, x:x+w] == label


class _SingleJawMissing(ValueError):
    """단일 전완 표식 경로에서 유효한 후보가 하나도 없는 경우."""


def _distal_mark_pixels(hsv, component, left, tip_y, *, width, dark_fringe=None,
                        min_saturation=55):
    # 노란 표식이 동일한 검은 턱 내부에 있어야 한다. 가까운 배경색은 제외한다.
    lo, hi = max(0, tip_y-28), min(component.shape[0], tip_y+29)
    roi = np.s_[lo:hi, left:left+width]
    yellow = cv2.inRange(hsv[roi], (15, min_saturation, 60), (40, 255, 255))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(yellow)
    marks = [(i, x, y, w, h) for i, (x, y, w, h, area) in enumerate(stats[1:], 1) if 8 <= w <= 30 and
             8 <= h <= 29 and area >= .45*w*h]
    if len(marks) != 1:
        return None
    label, x, y, w, h = marks[0]
    patch = np.s_[y:y+h, x:x+w]
    if not (0 < x and x+w < yellow.shape[1] and 0 < y and y+h < yellow.shape[0]):
        return None

    def enclosed(mask):
        contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        inside = np.zeros(yellow.shape, np.uint8)
        cv2.drawContours(inside, contours, -1, 255, cv2.FILLED)
        return np.all(inside[patch][yellow[patch] != 0])

    body = component[roi]
    if not enclosed(body):
        # 닫힌 턱의 표식 경계에서 한 색 채널만 밝은 픽셀은 휘도로 교차 확인한다.
        # 원래 성분이 표식의 네 방향에 모두 있어야 하며 투영 면에는 추가하지 않는다.
        mid_x, mid_y = x+w//2, y+h//2
        if dark_fringe is None or not (body[mid_y, :x].any() and body[mid_y, x+w:].any()
                                      and body[:y, mid_x].any() and body[y+h:, mid_x].any()):
            return None
        # 가장 작은 유효 표식 폭(8px)의 절반 미만만 살핀다.
        around = cv2.dilate(np.uint8(labels == label), np.ones((7, 7), np.uint8))
        fringe = dark_fringe[roi] & (around != 0) & (yellow == 0)
        if not enclosed(body | fringe):
            return None
    ys, xs = np.where(labels == label)
    return ys+lo, xs+left


def _has_distal_mark(hsv, component, left, tip_y, *, width=40):
    return _distal_mark_pixels(hsv, component, left, tip_y, width=width) is not None


def _sloping_jaw(component, left, tip_y, *, steeper=False):
    """두 전완 창과 손목이 같은 점을 읽었을 때만 기울어진 턱의 원본 픽셀을 대조한다."""
    edge = component[tip_y-15:tip_y+16, left:left+20]
    if edge.shape != (31, 20):
        return False
    # 가로로 한 열씩 들어갈 때 윗변이 약 한 행씩 올라오는 모서리만 검사한다.
    # 열별 첫 픽셀부터 끊김 없이 두꺼워져야 하며 보간하거나 빈틈을 메우지 않는다.
    top = edge[:, :12].argmax(axis=0)
    offset = top + np.arange(12) - top[0]
    if abs(top[0]-15) > 3 or np.max(np.abs(offset[:-1])) > 1:
        return False
    if steeper:
        # 가까워진 턱의 윗변이 마지막 열에서 한 행 더 올라간 경우다.
        # 첫 11열은 같은 경사 범위에 있고 윗변이 끊기거나 되돌아가면 안 된다.
        if offset[-1] != -2 or np.any(np.diff(top) > 0) or np.any(np.diff(top) < -2):
            return False
    elif abs(offset[-1]) > 1:
        return False
    # 45°에서 세로 9행은 가장자리 법선 방향 약 6픽셀이다.
    for x, y in enumerate(top):
        thickness = (1, 3, 4, 5)[x] if x < 4 else 9
        if not edge[y:y+thickness, x].all():
            return False
    # 경사면 마지막 열부터 안쪽 블록에 걸쳐 8행이 연속으로 꽉 차야 한다.
    # 블록이 오른쪽으로 치우쳐도 얇은 배선만으로 두 영역을 연결할 수 없다.
    if not (edge[17:23, 9:12].all()
            and any(edge[11:19, x:x+5].all() and edge[15:23, 11:x+5].all() for x in range(12, 16))):
        return False
    # 밝은 홈이 노란 표식 창을 가로지를 수 있다. 턱 안쪽으로 전완 표식 간격
    # 상한(85px)까지만 따라가며, 경사면에서 내부 블록까지 2×2 면이 이어져야 한다.
    if tip_y < 28:
        return False
    above = min(tip_y, 85)
    patch = component[tip_y-above:tip_y+29, left:left+85].astype(np.uint8)
    size = 4 if steeper else 2
    solid = cv2.erode(patch, np.ones((size, size), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    _, labels = cv2.connectedComponents(solid, connectivity=4)
    return labels[above-4, 7] != 0 and labels[above-4, 7] == labels[above+3, 15]


def _lower_jaw_face(component, left, tip_y, *, hsv=None):
    """윗면에 밝은 홈이 난 경우 아래 경사면부터 표식 너머까지 원본 두께를 확인한다."""
    if tip_y < 28:
        return None
    patch = component[tip_y-28:tip_y+29, left:left+52]
    if patch.shape != (57, 52):
        return None
    edge = patch[13:44, :20]
    top = edge[:, :5].argmax(axis=0)
    bottom = 30 - edge[::-1, :12].argmax(axis=0)
    # 첫 두 열이 최소 두 행 겹치고 양쪽 경사면 사이에 빈틈이 없어야 한다.
    if (not edge[13:15, :5].all() or np.max(abs(top + np.arange(5) - 14)) > 1
            or np.max(abs(bottom[2:] - np.arange(2, 12) - 17)) > 1):
        return None
    for x, minimum in enumerate((2, 5, 7, 9, 10)):
        if bottom[x]-top[x]+1 < minimum or not edge[top[x]:bottom[x]+1, x].all():
            return None
    required = np.zeros_like(edge, dtype=bool)
    required[13:22, 4:] = True
    required[9:22, 11:] = True
    for x in range(5, 12):
        required[13:bottom[x]+1, x] = True
    gaps = np.argwhere(required & ~edge)
    if gaps.size:
        # 면 내부 명도 경계에 걸린 단 한 점만 허용한다. 원본에서 8방향 모두
        # 같은 성분이어야 하며 아래 두께·표식 검사는 이 점을 채우지 않고 한다.
        row, col = gaps[0]
        if (len(gaps) != 1 or hsv is None or not 5 <= col < 11 or not 14 <= row < 21
                or not 90 <= hsv[tip_y+row-15, left+col, 2] <= 92
                or np.count_nonzero(edge[row-1:row+2, col-1:col+2]) != 8):
            return None
    return _connected_face(patch, 28, 9)


def _connected_face(patch, row, col):
    # 표식 오른쪽까지 6×6 면이 이어져야 한다. 얇은 배선으로 이어진 성분은 제외한다.
    if patch.shape != (57, 52):
        return None
    solid = cv2.erode(patch.astype(np.uint8), np.ones((6, 6), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0)
    _, labels = cv2.connectedComponents(solid, connectivity=4)
    face = labels[row, col]
    if not face or not np.any(labels[:, 48] == face):
        return None
    # 표식 테두리는 더 좁으므로 같은 위치에서 2×2 이상인 면만 따라간다.
    # 제자리 복원을 위해 침식 기준점 (1,1)을 반전한다.
    kernel = np.ones((2, 2), np.uint8)
    rim = cv2.erode(patch.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    _, labels = cv2.connectedComponents(rim, connectivity=4)
    return cv2.dilate(np.uint8(labels == labels[row, col]), kernel, anchor=(0, 0))


def _verify_distal_edge(hsv, component, left, tip_y, *, wrist_rim, check_slope=False, require_lower=False,
                        near_boundary=False):
    # 두 탐색 창이 같은 얇은 배선에 닿아도 끝점은 일치할 수 있다.
    # 끝을 읽은 5열 중 4열 이상에서 같은 턱 성분이 6행 이상 이어져야 한다.
    edge = component[max(0, tip_y-15):tip_y+16, left:left+12].astype(np.uint8)
    solid = cv2.erode(edge[:, :5], np.ones((6, 1), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0)
    # 고리 모양 배선의 세로 부분을 지나서도 턱 안쪽의 두께가 유지돼야 한다.
    inner = cv2.erode(edge[:, 5:], np.ones((8, 5), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0)
    thin = np.count_nonzero(solid.any(axis=0)) < 4 or not inner.any()
    if require_lower or near_boundary or thin:
        if not check_slope:
            raise ValueError('side_jaw_edge_too_thin')
        if near_boundary or require_lower or not _sloping_jaw(component, left, tip_y):
            patch = hsv[tip_y-28:tip_y+29, left:left+52]
            if near_boundary:
                # 창 경계에서 얇은 끝점은 일반 윗면 경사만 허용한다.
                # 끝점 두께와 관계없이 내부 블록부터 손목까지 6×6 검사도 통과해야 한다.
                dy, dx = 3, 15
                original = component[tip_y-28:tip_y+29, left:left+52]
                if thin and not _sloping_jaw(component, left, tip_y):
                    raise ValueError('side_jaw_edge_too_thin')
                face = _connected_face(original, 28+dy, dx)
                if face is None:
                    raise ValueError('side_jaw_edge_too_thin')
                # 노란 표식 모서리의 한 픽셀 테두리는 같은 면에 바로 붙은 원본만 쓴다.
                face = original & (cv2.dilate(face, np.ones((3, 3), np.uint8)) != 0)
            else:
                face = _lower_jaw_face(component, left, tip_y, hsv=hsv)
                dy, dx = 0, 9
                if face is None and not require_lower and _sloping_jaw(component, left, tip_y, steeper=True):
                    # 위 경사면과 4×4로 연결된 같은 내부 블록에서 표식과 손목까지 추적한다.
                    dy, dx = 3, 15
                    face = _connected_face(component[tip_y-28:tip_y+29, left:left+52], 28+dy, dx)
                if face is None:
                    raise ValueError('side_jaw_edge_too_thin')
            if not _has_distal_mark(patch, face, 0, 28, width=48):
                raise ValueError('side_distal_mark_unverified')
            # 표식 창 밖에서 별도 물체가 배선으로만 손목에 닿는 경우도 거부한다.
            # 같은 6×6 턱 면을 원본 손목 창 끝까지 따라가 분홍 테두리와 대조한다.
            window, rim = wrist_rim
            kernel = np.ones((6, 6), np.uint8)
            solid = cv2.erode(component.astype(np.uint8), kernel,
                              borderType=cv2.BORDER_CONSTANT, borderValue=0)
            _, labels = cv2.connectedComponents(solid, connectivity=4)
            jaw = labels[tip_y+dy, left+dx]
            contact = cv2.dilate(np.uint8(labels == jaw), kernel, anchor=(2, 2))
            if not jaw or np.count_nonzero(contact[window][rim]) < 8:
                raise ValueError('side_jaw_edge_too_thin')
            return
    # 기울어진 턱에서는 노란 표식의 오른쪽 끝이 40열을 넘을 수 있다.
    if not _has_distal_mark(hsv, component, left, tip_y, width=48):
        raise ValueError('side_distal_mark_unverified')


def _single_marker_tip(rgb, hsv, *, marked_wrist=False, green_core=False, verify_distal=False,
                       check_slope=False, core_marks=None, near_boundary=False):
    # 표식 하나만으로 팔 방향을 외삽할 수 없다. 전완의 녹색 표식과
    # 손목에 붙은 작은 분홍 표식을 독립 판독하고 손목에 연결된 턱 윤곽을 찾는다.
    greens = list(_compact_patches(hsv, (45, 23, 50), (95, 170, 230), (16, 58, 15, 58, 220),
                                  remove_thin_edges=green_core))
    wrists = _compact_patches(hsv, (135, 25, 45), (179, 230, 235), (14, 43, 10, 34, 105))
    candidates = []
    for wrist, (x, y, w, h), patch in wrists:
        if marked_wrist:
            neighbours = [g for g, _, _ in greens if 18 <= g[0]-wrist[0] <= 45
                          and abs(g[1]-wrist[1]) < g[0]-wrist[0]]
            if not neighbours:
                continue
        elif not any(130 < g[0]-wrist[0] < 325 and 50 < wrist[1]-g[1] < 240 for g, _, _ in greens):
            continue
        wx, wy = np.rint(wrist).astype(int)
        x0, x1, y0, y1 = wx-252, wx+54, wy-150, wy+150
        if x0 < 0 or y0 < 0 or x1 > rgb.shape[1] or y1 > rgb.shape[0]:
            raise ValueError('side_jaw_search_region_clipped')
        dark = np.uint8(rgb[y0:y1, x0:x1].max(axis=2) < 90)
        _, labels, stats, _ = cv2.connectedComponentsWithStats(dark)
        # 서로 가까이 투영되더라도 별도 물체의 검은 윤곽을 턱으로 쓰지 않는다.
        rim = np.pad(patch.astype(np.uint8), 1)
        rim = cv2.dilate(rim, np.ones((3, 3), np.uint8)) > rim
        window = np.s_[y-y0-1:y-y0+h+1, x-x0-1:x-x0+w+1]
        around = labels[window][rim]
        for label, (left, top, width, height, area) in enumerate(stats[1:], 1):
            if area < 1500 or width < 150 or np.count_nonzero(around == label) < 8:
                continue
            ys = np.where(labels[:, left:left+5] == label)[0]
            if not ys.size:
                continue
            if left < 2 or ys.min() == 0 or ys.max() == labels.shape[0]-1:
                raise ValueError('side_jaw_tip_clipped')
            tip = (int(x0 + left), float(y0 + np.median(ys)))
            dx, dy = wrist - tip
            if 150 <= dx <= 226 and abs(dy) < 114 and 168 <= np.hypot(dx, dy) <= 232:
                # 전완 창을 만든 두 점이 손목 기준에서도 실제 같은 두 표식인지 확인한다.
                if core_marks is not None and not all(
                        130 < mark[0]-wx < 325 and 50 < wy-mark[1] < 240
                        and sum(np.linalg.norm(mark-g) <= 2 for g, _, _ in greens) == 1
                        for mark in core_marks):
                    raise ValueError('side_forearm_core_unverified')
                if marked_wrist and not _has_distal_mark(
                        hsv[y0:y1, x0:x1], labels == label, left, round(tip[1])-y0):
                    continue
                if marked_wrist and len(neighbours) != 1:
                    raise ValueError('side_single_marker_jaw_missing_or_ambiguous')
                # 교차 확인에서는 표식이 없는 경쟁 후보도 버려서 단일화하지 않는다.
                if verify_distal:
                    _verify_distal_edge(hsv[y0:y1, x0:x1], labels == label, left, round(tip[1])-y0,
                                        check_slope=check_slope, require_lower=green_core,
                                        wrist_rim=(window, rim), near_boundary=near_boundary)
                candidates.append(tip)
    if not candidates:
        raise _SingleJawMissing('side_single_marker_jaw_missing_or_ambiguous')
    if len(candidates) != 1:
        raise ValueError('side_single_marker_jaw_missing_or_ambiguous')
    return candidates[0]


LEGACY_SIDE_VIEW = 'held-resume-external-20261118'
WIDE_SIDE_VIEW = 'wide-side-manual-20261121'


class _WideJawMissing(ValueError):
    """표식과 연결된 유효한 턱끝 후보가 하나도 없는 경우."""


def _wide_tip(rgb, hsv, *, green_core=False):
    # 새 측면 구도의 손목에는 작은 분홍·녹색 표식이 나란히 붙어 있다.
    # 두 표식은 탐색 방향·대략적인 투영 크기를 제공한다. 끝점 자체는
    # 매 프레임 손목에 연결된 검은 턱의 실제 말단 픽셀에서 찾는다.
    pink = _compact_patches(hsv, (128, 20, 30), (179, 230, 235), (9, 45, 7, 36, 75))
    green = list(_compact_patches(hsv, (45, 18, 45), (96, 180, 235), (8, 40, 8, 42, 80),
                                  remove_thin_edges=green_core))
    candidates = []
    for wrist, (x, y, w, h), patch in pink:
        for neighbour, _, _ in green:
            axis = wrist - neighbour
            span = float(np.linalg.norm(axis))
            if not 18 <= span <= 41:
                continue
            axis /= span
            # The annotated jaw is the distal left-facing digit. When the
            # projected wrist axis is steeper than it is leftward or points
            # right, the two tips can exchange order in this view.
            if axis[0] >= -abs(axis[1]):
                continue
            # The aperture includes the complete visible jaw and some surrounding
            # background. Its boundary may never supply an apparent endpoint.
            cx, cy = np.rint(wrist).astype(int)
            radius = int(np.ceil(8 * span))
            x0, x1 = max(0, cx-radius), min(rgb.shape[1], cx+radius+1)
            y0, y1 = max(0, cy-radius), min(rgb.shape[0], cy+radius+1)
            dark = np.uint8(rgb[y0:y1, x0:x1].max(axis=2) < 90)
            _, labels = cv2.connectedComponents(dark)
            rim = np.pad(patch.astype(np.uint8), 1)
            rim = cv2.dilate(rim, np.ones((3, 3), np.uint8)) > rim
            touch = labels[y-y0-1:y-y0+h+1, x-x0-1:x-x0+w+1][rim]
            for label in np.unique(touch):
                if label == 0 or np.count_nonzero(touch == label) < 8:
                    continue
                yy, xx = np.nonzero(labels == label)
                xx += x0
                yy += y0
                dx, dy = xx-wrist[0], yy-wrist[1]
                forward = dx*axis[0] + dy*axis[1]
                across = -dx*axis[1] + dy*axis[0]
                distal = forward > 3.1*span
                if not distal.any():
                    continue
                end = forward[distal].max()
                if not 4.4*span <= end <= 7.1*span:
                    continue
                # Reject a broad background/lead or a clipped end rather than
                # interpreting the calibrated marker distance as visible travel.
                blade = forward > end-1.2*span
                if (np.max(np.abs(across[blade])) > 2.1*span
                        or np.min(xx[blade]) < 2 or np.max(xx[blade]) >= rgb.shape[1]-2
                        or np.min(yy[blade]) < 2 or np.max(yy[blade]) >= rgb.shape[0]-2):
                    continue
                if any(np.count_nonzero((forward >= end-(i+1)*.25*span)
                                        & (forward < end-i*.25*span)) < .045*span**2
                       for i in range(1, 5)):
                    continue
                # Both distal along the wrist and leftmost in the image must
                # identify the same observed tip. Disagreement indicates a
                # second visible digit or an off-axis contour, not evidence
                # for choosing between them.
                tip_x = int(xx[distal].min())
                edge = distal & (xx < tip_x+5)
                far = forward >= end-3
                if np.hypot(np.median(xx[far])-tip_x,
                            np.median(yy[far])-np.median(yy[edge])) > .65*span:
                    continue
                candidates.append((tip_x, float(np.median(yy[edge]))))
    if not candidates:
        raise _WideJawMissing('wide_wrist_jaw_missing_or_ambiguous')
    if len(candidates) != 1:
        raise ValueError('wide_wrist_jaw_missing_or_ambiguous')
    return candidates[0]


def _green_core_wrist_tip(rgb, hsv):
    """원본에 손목 후보가 없을 때만 녹색 중심 한 쌍과 원본 턱 아래 면을 대조한다."""
    pairs = _forearm_pairs(hsv, green_core=True, verify_support=True)
    if len(pairs) != 1:
        raise ValueError('side_forearm_core_unverified')
    tip = _paired_marker_tip(rgb, *_forearm_window(*pairs[0]))
    if _single_marker_tip(rgb, hsv, green_core=True, verify_distal=True,
                          check_slope=True, core_marks=pairs[0][:2]) != tip:
        raise ValueError('side_wrist_forearm_disagree')
    return tip


def repeated_forearm_tip(rgb, *, view_id):
    """같은 턱을 중복으로 가리킨 전완 후보만 V2의 별도 손목·말단 검사와 대조한다."""
    if view_id != LEGACY_SIDE_VIEW:
        raise ValueError('cross_check_requires_legacy_view')
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    regions = _forearm_regions(hsv)
    if len(regions) < 2:
        raise ValueError('multiple_forearm_pairs_required')
    # 탐색 창이 잘리거나 한 후보라도 다른 점을 가리키면 순서·다수결로 선택하지 않는다.
    tips = {_paired_marker_tip(rgb, *region) for region in regions}
    if len(tips) != 1:
        raise ValueError('side_wrist_forearm_disagree')
    try:
        wrist = _single_marker_tip(rgb, hsv, verify_distal=True, check_slope=True)
    except _SingleJawMissing:
        wrist = _green_core_wrist_tip(rgb, hsv)
    if wrist not in tips:
        raise ValueError('side_wrist_forearm_disagree')
    return tips.pop()


def observe_side_tip(rgb, *, view_id=None, diagnose_green_core=False):
    """등록한 측면 구도에서 현재 프레임에 보이는 턱끝과 판독 방식을 반환한다."""
    if not isinstance(rgb, np.ndarray) or rgb.shape != (1080, 1920, 3) or rgb.dtype != np.uint8:
        raise ValueError('side_1080p_rgb_required')
    if view_id not in (None, LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW):
        raise ValueError('unregistered_side_view')
    if diagnose_green_core and view_id != WIDE_SIDE_VIEW:
        raise ValueError('wide_view_required_for_green_core')
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    if view_id == WIDE_SIDE_VIEW:
        try:
            return _wide_tip(rgb, hsv), 'wide_wrist_jaw_contour'
        except _WideJawMissing:
            if not diagnose_green_core:
                raise
        # 진단 요청 시에만 녹색 표식의 가는 돌기를 제거해 같은 프레임을 재검사한다.
        # 복수 후보는 재검사하지 않고, 검은 턱 윤곽은 두 경로 모두 원본에서 측정한다.
        return _wide_tip(rgb, hsv, green_core=True), 'wide_wrist_jaw_green_core'
    region = _forearm_region(hsv)
    if region is None:
        return _single_marker_tip(rgb, hsv), 'single_marker_wrist_contour'
    return _paired_marker_tip(rgb, *region), 'paired_markers'


def observe_open_side(rgb, *, view_id=None, diagnose_green_core=False, check_repeated_tip=False):
    """물체 상자와 측면 집게 끝, 물체 중심 X·윗면 Y 대비 집게의 오프셋(px)."""
    if not isinstance(rgb, np.ndarray) or rgb.shape != (1080, 1920, 3) or rgb.dtype != np.uint8:
        raise ValueError('side_1080p_rgb_required')
    box = open_scene_prism_candidate(rgb)
    if box is None:
        raise ValueError('side_single_upright_prism_required')
    if diagnose_green_core:
        (tip_x, tip_y), mode = observe_side_tip(rgb, view_id=view_id, diagnose_green_core=True)
    else:
        try:
            (tip_x, tip_y), mode = observe_side_tip(rgb, view_id=view_id)
        except _SingleJawMissing:
            if check_repeated_tip is not True or view_id != LEGACY_SIDE_VIEW:
                raise
            tip_x, tip_y = _green_core_wrist_tip(rgb, cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV))
            mode = 'green_core_tip_cross_checked'
        except _NearMarkerEdge as exc:
            if check_repeated_tip is not True or view_id != LEGACY_SIDE_VIEW:
                raise
            # 같은 프레임의 녹색 표식만 정리한다. 턱은 원본에서 세 번 같은 점이어야 한다.
            hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
            regions = _forearm_regions(hsv, green_core=True)
            if (len(regions) != 1 or _paired_marker_tip(rgb, *regions[0]) != exc.tip
                    or _single_marker_tip(rgb, hsv, verify_distal=True, check_slope=True,
                                          near_boundary=True) != exc.tip):
                raise ValueError('side_wrist_forearm_disagree') from exc
            tip_x, tip_y = exc.tip
            mode = 'green_core_tip_cross_checked'
        except ValueError as exc:
            if check_repeated_tip is not True or str(exc) != 'side_forearm_pair_missing_or_ambiguous':
                raise
            tip_x, tip_y = repeated_forearm_tip(rgb, view_id=view_id)
            mode = 'repeated_tip_cross_checked'
    bx, by, bw, _ = box
    return dict(box=list(box), toolPoint=[tip_x, tip_y],
                trackingMode=mode,
                sideOffsetPx=[tip_x - (bx + bw / 2), tip_y - by])


def observe_table_side(rgb, *, view_id, anchor_box, closing=False):
    """탁상 집기 전용. 기준 상자는 위치 비교에만 쓰고 턱과 기둥은 현재 영상에서 읽는다."""
    if view_id != LEGACY_SIDE_VIEW:
        raise ValueError('unregistered_side_view')
    if (not isinstance(anchor_box, (tuple, list)) or len(anchor_box) != 4
            or any(type(v) is not int for v in anchor_box)):
        raise ValueError('invalid_table_anchor')
    ax, ay, aw, ah = anchor_box
    if not (0 < ax < ax+aw < 1920 and 0 < ay < ay+ah < 1080 and 0.22 <= aw/ah <= 0.41):
        raise ValueError('invalid_table_anchor')
    try:
        if closing:
            region = _forearm_region(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV))
            box = open_scene_prism_candidate(rgb)
            if region is None or box is None:
                raise ValueError('closing_landmarks_missing')
            u, v = _paired_marker_tip(rgb, *region, closing=True)
            x, y, w, h = box
            if not (x <= u < x+w and y < v < y+h):
                raise ValueError('closing_tip_outside_object')
            observed = dict(box=list(box), toolPoint=[u, v], trackingMode='paired_markers',
                            sideOffsetPx=[u-x-w/2, v-y])
        else:
            observed = observe_open_side(rgb, view_id=view_id, check_repeated_tip=True)
    except ValueError as exc:
        if closing or str(exc) != 'side_single_upright_prism_required':
            raise
        tip, mode = observe_side_tip(rgb, view_id=view_id)
        # 같은 턱 성분이 가린 내부 틈만 연결한다. 원본의 한쪽 세로 면은 이어져 있어야 한다.
        box = jaw_occluded_prism_candidate(rgb, tip)
        if mode != 'paired_markers' or box is None:
            raise
        x, y, w, h = box
        if not (x <= tip[0] < x+w and y < tip[1] < y+h):
            raise
        pink = _pink_mask(rgb[y:y+h, x:x+w])
        _, labels, stats, _ = cv2.connectedComponentsWithStats(pink)
        component = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        visible = labels == component
        band = h//10
        top, bottom = visible[:band], visible[-band:]
        if (stats[component, cv2.CC_STAT_HEIGHT] != h
                or min(top.mean(), bottom.mean()) < 0.8
                or abs(np.nonzero(top)[1].mean()-np.nonzero(bottom)[1].mean()) > w/10
                or visible[band:-band].sum(axis=1).min() < w/10):
            raise
        observed = dict(box=list(box), toolPoint=list(tip), trackingMode=mode,
                        sideOffsetPx=[tip[0]-(x+w/2), tip[1]-y])
    x, y, w, h = observed['box']
    if max(abs(x-ax), abs(x+w-ax-aw), abs(y-ay), abs(y+h-ay-ah)) > 4:
        raise ValueError('table_prism_moved')
    return observed


def observe_open_side_height(rgb, *, view_id):
    """등록한 측면 영상 한 장으로 열린 턱 끝이 물체 높이 범위에 있는지 검사한다."""
    if view_id != LEGACY_SIDE_VIEW:
        raise ValueError('height_check_requires_registered_legacy_view')
    try:
        tip, mode = observe_side_tip(rgb, view_id=view_id)
    except _SingleJawMissing:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        try:
            tip = _single_marker_tip(rgb, hsv, marked_wrist=True)
        except _SingleJawMissing:
            tip = _single_marker_tip(rgb, hsv, marked_wrist=True, green_core=True)
        mode = 'wrist_and_distal_mark'
    box = jaw_occluded_prism_candidate(rgb, tip)
    if box is None:
        raise ValueError('side_single_upright_prism_required')
    y_offset = tip[1] - box[1]
    return dict(box=list(box), toolPoint=list(tip), trackingMode=mode,
                withinHeight=0 <= y_offset < box[3], tipOffsetFromTopPx=y_offset)


def _unique_forearm_tip(rgb, regions, object_bottom):
    tips = []
    for region in regions:
        try:
            tips.append(_paired_marker_tip(rgb, *region))
        except ValueError as exc:
            # A search entirely below the table-supported object cannot
            # describe the raised jaw. Other clipped or ambiguous pairs veto.
            _, cy, span = region
            if str(exc) != 'side_jaw_search_region_clipped' or round(cy-1.3*span) < object_bottom:
                raise
    if len(tips) != 1:
        raise ValueError('side_forearm_pair_missing_or_ambiguous')
    return tips[0]


def observe_cross_checked_side(rgb, *, view_id):
    """저장된 접근 영상에서 전완 후보가 여러 개인 경우 손목과 턱 표식으로 대조한다."""
    if view_id != LEGACY_SIDE_VIEW:
        raise ValueError('cross_check_requires_legacy_view')
    if not isinstance(rgb, np.ndarray) or rgb.shape != (1080, 1920, 3) or rgb.dtype != np.uint8:
        raise ValueError('side_1080p_rgb_required')
    box = open_scene_prism_candidate(rgb)
    if box is None:
        raise ValueError('side_single_upright_prism_required')
    bx, by, bw, bh = box
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    regions = _forearm_regions(hsv)
    if len(regions) < 2:
        raise ValueError('multiple_forearm_pairs_required')
    tip = _unique_forearm_tip(rgb, regions, by+bh)
    if not -.5*bh < tip[1]-by < bh:
        raise ValueError('side_tip_outside_approach')
    wrist = _single_marker_tip(rgb, hsv, verify_distal=True)
    if np.linalg.norm(np.subtract(tip, wrist)) > 2:
        raise ValueError('side_wrist_forearm_disagree')
    return dict(box=list(box), toolPoint=list(tip), trackingMode='cross_checked_forearm',
                sideOffsetPx=[tip[0]-(bx+bw/2), tip[1]-by])


def observe_open_start_side(rgb):
    """Use a unique original-pixel jaw contour when a second green pair is visible."""
    box = open_scene_prism_candidate(rgb)
    if box is None:
        raise ValueError('side_single_upright_prism_required')
    bx, by, bw, bh = box
    regions = _forearm_regions(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV))
    tip_x, tip_y = _unique_forearm_tip(rgb, regions, by+bh)
    if tip_y-by > -.5*bh:
        raise ValueError('side_forearm_pair_missing_or_ambiguous')
    return dict(box=list(box), toolPoint=[tip_x, tip_y], trackingMode='open_start_paired_markers',
                sideOffsetPx=[tip_x-(bx+bw/2),tip_y-by])


if __name__ == '__main__':
    import argparse
    import json

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', help='외부 카메라의 1920×1080 정지 영상')
    parser.add_argument('--height-check', action='store_true', help='등록된 기본 측면 구도의 턱 높이 검사')
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None:
        parser.error('측면 영상을 읽을 수 없습니다.')
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    result = observe_open_side_height(rgb, view_id=LEGACY_SIDE_VIEW) if args.height_check else observe_open_side(rgb)
    print(json.dumps(result))

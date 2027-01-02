"""유한 단발 출력 뒤 독립적인 두 정지 관측을 받아 다음 후보만 선택한다."""

import cv2
import numpy as np

from learning.near_gripper_tip_observer import profile_distances
from learning.open_side_approach import (
    LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW, _distal_mark_pixels, observe_cross_checked_side,
    observe_side_tip,
)
from learning.relative_response_policy import distal_depth
from learning.supervised_collection import PROFILES, SCHEMA, number as _number, plan_digest, validate_plan

CLOSE = 'gripper/close'
LIFT = 'elbow/up'
DEFAULT_START = ('wrist/down', 'wrist/up', LIFT, CLOSE)
# 320×240 고정 근접 카메라에서 흐린 윤곽을 서로 분해하기 어려운 픽셀 범위.
UNRESOLVED_PX = 4


def _vector(values, size):
    return isinstance(values, (list, tuple)) and len(values) == size and all(map(_number, values))


def _contour(mask, box):
    x, y, w, h = box
    left, top = max(0, x-4), max(0, y-4)
    region = mask[top:y+h+4, left:x+w+4]
    contours, _ = cv2.findContours(region.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        raise ValueError('empty_raw_contour')
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < 20:
        raise ValueError('tiny_raw_contour')
    return largest[:, 0, :] + (left, top)


def _closed_jaw_anchor(patch, hsv, gray, edge, sx, sy):
    """전완 표식으로 찾은 끝점과 노란 표식을 같은 밝기 90의 턱에서 확인한다."""
    _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch < 90))
    visible = np.unique(labels[edge])
    hits = visible[visible != 0]
    aligned = [i for i in hits if stats[i, cv2.CC_STAT_LEFT] == sx]
    if len(aligned) != 1 or sx <= 0 or len(hits) > 2:
        return None
    anchor = labels == aligned[0]
    mark = _distal_mark_pixels(hsv, anchor, sx, sy, width=48, dark_fringe=(patch >= 90) & (gray < 90))
    fragment = None
    if len(hits) == 2:
        # 전완 판독기가 찾은 본체와 왼쪽 끝 조각을 구분한다. 조각은 표식
        # 소속·깊이에 보태지 않고 밝기 95에서 같은 턱으로 이어지는지 확인한다.
        fragment = labels == next(i for i in hits if i != aligned[0])
        ys, xs = np.where(fragment)
        edge_y = np.nonzero(anchor[:, sx:sx+5])[0]
        if not (0 < xs.min() < sx and xs.max() < sx+48 and ys.min() >= sy-28 and ys.max() <= sy+28
                and len(edge_y) >= 4 and abs(np.median(edge_y)-sy) <= .5):
            return None
    return (anchor, mark, fragment) if mark is not None else None


def _same_closed_jaw(anchor, hsv, gray, labels, label, edge, sx, sy, threshold):
    """밝은 홈이 끝단을 분리해도 표식을 감싼 본체만 물체에 투영한다."""
    body = labels == label
    if threshold > 90:
        return np.all(body[anchor]) and not np.any((labels[edge] != 0) & ~body[edge])
    if not np.all(anchor[body]):
        return False
    hits = set(np.unique(labels[edge])) - {0}
    if hits == {label}:
        return True
    # 더 어두운 기준에서만 갈라진 한 조각이어야 한다. 다른 물체나 배선은 합치지 않는다.
    fragments = hits - {label}
    if len(fragments) != 1 or _distal_mark_pixels(
            hsv, body, sx, sy, width=48, dark_fringe=(labels == 0) & (gray < threshold)) is None:
        return False
    ys, xs = np.where(labels == fragments.pop())
    return (xs.max() < sx+48 and ys.min() >= sy-28 and ys.max() <= sy+28
            and np.all(anchor[ys, xs]))


def _solid_face(body):
    """손목 판독과 같은 6×6 면으로 이어진 가장 큰 부분만 남긴다."""
    kernel = np.ones((6, 6), np.uint8)
    solid = cv2.erode(body.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(solid, connectivity=4)
    if count < 2:
        return None
    label = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    # 짝수 커널의 침식 기준점 (3, 3)을 반전해 원본 좌표를 유지한다.
    face = cv2.dilate(np.uint8(labels == label), kernel, anchor=(2, 2)) != 0
    return face & body


def _closed_jaw_face(body, sx, sy, mark, neutral):
    face = _solid_face(body)
    if face is None or not np.any(face[max(0, sy-8):sy+9, sx:sx+48]):
        return None
    # 최소 표식 너비(8px)만큼의 표식 픽셀이 같은 면에 직접 닿아야 한다.
    # 한 픽셀 이웃 검사는 표식에만 사용하고 겹침 투영에는 포함하지 않는다.
    adjacent = cv2.dilate(face.astype(np.uint8), np.ones((3, 3), np.uint8))[mark]
    if np.count_nonzero(adjacent) < 8:
        return None
    # 색이 번진 경계를 제거한 뒤에도 표식 쪽에서 투영부까지 같은 폭으로 이어져야 한다.
    # 원래 닿은 표식 픽셀 중 8개 이상이 한 픽셀 이내의 추가 차이로 남아야 한다.
    neutral_face = face & neutral
    core = _solid_face(neutral_face)
    if core is None or not np.any(core[max(0, sy-8):sy+9, sx:sx+48]):
        return None
    # 6×6 면의 가는 가장자리는 표식에 닿더라도 깊이로 세지 않는다.
    # 이웃한 다른 무채색 조각이 접점을 제공하지 않도록 같은 성분만 쓴다.
    _, labels = cv2.connectedComponents(np.uint8(neutral_face), connectivity=4)
    component = labels == labels[core][0]
    directly = cv2.dilate(component.astype(np.uint8), np.ones((3, 3), np.uint8))[mark]
    nearby = cv2.dilate(core.astype(np.uint8), np.ones((5, 5), np.uint8))[mark]
    if not np.any(directly) or np.count_nonzero(adjacent & nearby) < 8:
        return None
    return face, core


def _closing_masks(rgb, sx, sy, left, w, h):
    """세로 창 밖의 닫는 턱. 전완이 가리킨 끝과 노란 표식이 같은 성분일 때만 측정한다."""
    patch = rgb.max(axis=2)
    if sx < 2 or sx+48 > patch.shape[1] or sy < 28 or sy+28 >= patch.shape[0]:
        return None
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    edge = np.s_[sy-8:sy+9, sx:sx+5]
    previous = fragment = None
    masks = []
    for threshold in (65, 80, 90, 95):
        _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch < threshold))
        if len(stats) < 2:
            return None
        label = 1+np.argmax(stats[1:, 4])
        x, y, _, height, area = stats[label]
        body = labels == label
        if (area < 200 or y+height >= len(patch) or abs(x-sx) > 2 or not body[edge].any()
                or previous is not None and not body[previous].all()):
            return None
        if threshold == 90:
            rows = np.nonzero(body[:, sx:sx+5])[0]
            if x != sx or len(rows) < 4 or abs(np.median(rows)-sy) > .5:
                return None
        # 65에서만 분리된 한 픽셀은 80에서 같은 턱으로 이어져야 한다.
        # 분리된 픽셀은 65의 깊이나 겹침에 더하지 않는다.
        extra = set(np.unique(labels[edge])) - {0, label}
        if extra:
            if threshold != 65 or len(extra) != 1:
                return None
            other = extra.pop()
            if stats[other, 4] != 1:
                return None
            fragment = labels == other
        if threshold == 80 and fragment is not None and not body[fragment].all():
            return None
        pixels = _distal_mark_pixels(hsv, body, sx, sy, width=48,
                                     dark_fringe=gray < 90, min_saturation=85)
        if pixels is None:
            return None
        my, mx = map(np.mean, pixels)
        if not (22 <= mx-sx <= 28 and abs(my-sy) <= 4 and 14 <= y+height-1-my <= 27):
            return None
        previous = body
        if threshold != 90:
            masks.append(body[60:60+h, left:left+w])
    return masks


def _marked_jaw_masks(side, box, view_id, *, cross_check_forearm=False, sequence_tip=None,
                      postclose=False, closing=False):
    """표식에서 추적한 같은 턱 성분을 밝기 기준별로 물체 상자 안에 투영한다."""
    if (view_id not in (LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW)
            or side.shape != (1080, 1920, 3) or side.dtype != np.uint8 or not _vector(box, 4)
            or not all(type(i) is int for i in box)):
        return None
    x, y, w, h = box
    if not (x >= 25 and y >= 60 and 0 < w <= 130 and h > 0 and x+130 <= 1920 and y+135 <= 1080):
        return None
    # 새 근접 범위에서 복구한 턱은 기존 25px 안에 다른 검은 면이 보여도
    # 넓은 창에서 표식과 같은 면인지 확인한다. 실패 시 좁은 창으로 되돌리지 않는다.
    left = 45 if postclose else 25
    depths = distal_depth(side, box, left_margin=left)
    if depths is None:
        return None
    mode = None
    try:
        if sequence_tip is not None:
            # 동일 원본의 observe_open_side(check_repeated_tip=True)로 교차 확인한 끝점.
            tip = sequence_tip
        elif cross_check_forearm is True:
            observed = observe_cross_checked_side(side, view_id=view_id)
            if observed['box'] != list(box):
                return None
            tip = observed['toolPoint']
        else:
            tip, mode = observe_side_tip(side, view_id=view_id)
    except ValueError:
        return None
    if postclose and (mode != 'paired_markers' or view_id != LEGACY_SIDE_VIEW):
        return None
    rgb = side[y-60:y+135, x-left:x+130]
    patch = rgb.max(axis=2)
    sx, sy = round(tip[0])-x+left, round(tip[1])-y+60
    if not (0 <= sx < patch.shape[1] and 0 <= sy < patch.shape[0]):
        return None
    if closing:
        if postclose or sequence_tip is None or view_id != LEGACY_SIDE_VIEW:
            return None
        masks = _closing_masks(rgb, sx, sy, left, w, h)
        return (depths, masks) if masks is not None else None
    # 두 구도의 판독기 모두 턱끝 왼쪽 경계 5열에서 중앙 y를 구한다.
    edge = np.s_[max(0, sy-8):sy+9, sx:sx+5]
    if postclose:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        reference = _closed_jaw_anchor(patch, hsv, gray, edge, sx, sy)
        if reference is None:
            return None
        anchor, mark, fragment = reference
        membership = anchor if fragment is None else anchor | fragment
    masks = []
    for threshold in (65, 80, 95):
        _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch < threshold))
        label = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
        visible = labels[edge]
        if postclose:
            if (stats[label, cv2.CC_STAT_LEFT] == 0
                    or not _same_closed_jaw(membership, hsv, gray, labels, label, edge, sx, sy, threshold)):
                return None
            body = labels == label
            if fragment is not None:
                body &= ~fragment
            # 노란 표식과 같은 채도 경계로 무채색 쪽만 투영한다.
            faces = _closed_jaw_face(body, sx, sy, mark, hsv[:, :, 1] < 55)
            if faces is None:
                return None
            face, core = faces
            inside = face[60:60+h, left:left+w]
            # 물체 안에 보이는 면이 노란 표식의 세로 탐색 범위보다 아래로 이어지면
            # 다른 검은 부분을 말단으로 오인할 수 있다. 잘라서 깊이를 대신하지 않는다.
            if inside[max(0, sy+29-60):].any():
                return None
            masks.append(core[60:60+h, left:left+w])
        else:
            if not np.any(visible == label) or np.any((visible != 0) & (visible != label)):
                return None
            masks.append(labels[60:60+h, left:left+w] == label)
    return depths, masks


def _column_depths(masks, columns):
    """각 밝기에서 연속한 열이 보인 마지막 행. 관측하지 못한 열의 깊이는 비워 둔다."""
    depths = []
    for inside in masks:
        covered = inside
        for shift in range(1, columns):
            covered = covered[:, :-1] & inside[:, shift:]
        rows = np.flatnonzero(covered.any(axis=1))
        depths.append(int(rows[-1])+1 if len(rows) else None)
    return depths


def _open_jaw_profile(masks, height, edge, face):
    """65·80·95 밝기별 측면 투영. 3행에 걸쳐 같은 위치에서 보이는 폭만 센다."""
    # 물체 높이의 1/5까지 닿은 구간에서 센다. 한두 행의 돌출부를 턱의 폭으로 쓰지 않는다.
    start = (height+4)//5 - 1
    supported = [mask[:-2] & mask[1:-1] & mask[2:] for mask in masks]
    widths = []
    for mask in supported:
        rows = mask[max(0, start-2):]
        edges = np.diff(np.pad(rows.astype(np.int8), ((0, 0), (1, 1))), axis=1)
        runs = np.nonzero(edges == -1)[1] - np.nonzero(edges == 1)[1]
        widths.append(int(runs.max(initial=0)))
    # 세 행의 AND에서는 첫 행 인덱스가 남는다. 끝 행 기준인 기존 깊이로 환산한다.
    depths = [None if d is None else d+2 for d in _column_depths(supported, 3)]
    return dict(widthPx=widths, oneColumnDepthPx=_column_depths(masks, 1),
                twoColumnDepthPx=edge, threeColumnDepthPx=face, supportedDepthPx=depths)


def _marked_jaw_projection(side, box, view_id, *, sequence_tip=None, postclose=False, closing=False):
    measured = _marked_jaw_masks(side, box, view_id, sequence_tip=sequence_tip,
                                 postclose=postclose, closing=closing)
    if measured is None:
        return None
    depths, masks = measured

    face = _column_depths(masks, 3)
    result = dict(sideDistalDepthPx=depths, sideOverlapDepthPx=None if None in face else face,
                  sideJawComponentVerified=True)
    if sequence_tip is not None:
        edge = _column_depths(masks, 2)
        result['edgeOverlapDepthPx'] = None if None in edge else edge
        if not closing and not postclose:
            result['sideProjectionProfile'] = _open_jaw_profile(masks, box[3], edge, face)
    return result


def stationary_pick_evidence(side_rgb, near_jpeg, side_box, near_observation, *, view_id=LEGACY_SIDE_VIEW,
                             extended_tips=False):
    """등록된 측면 구도의 표식 턱과 물체의 투영 겹침, 근접 원본의 윤곽 간 거리를 읽는다.

    4인수 호출은 정지 관측기의 기존 등록 구도를 사용한다. 광각 구도는 view_id를 명시한다.
    """
    evidence = dict(sideDistalDepthPx=None, sideOverlapDepthPx=None, sideJawComponentVerified=False,
                    nearGapPx=None, nearContourDistancesPx=None)
    _near_evidence(evidence, near_jpeg, near_observation, check_profile=True)
    distances = evidence['nearContourDistancesPx']
    closed = (extended_tips and distances is not None and max(distances) <= UNRESOLVED_PX
              and near_observation['nearClosingVisibilityGate']['passed'] is True)
    measured = _marked_jaw_projection(np.asarray(side_rgb), side_box, view_id, postclose=closed)
    if measured is not None:
        evidence.update(measured)
    return evidence


def _near_evidence(evidence, near_jpeg, near_observation, *, check_profile=False):
    if not isinstance(near_jpeg, bytes) or not near_jpeg or not isinstance(near_observation, dict):
        return evidence
    image = cv2.imdecode(np.frombuffer(near_jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (240, 320, 3):
        return evidence
    try:
        gap = near_observation['state'][2]
        boxes = [near_observation['object']['bbox']] + [
            near_observation['components'][key]['bbox'] for key in ('left', 'right')]
        if not _number(gap) or not all(_vector(b, 4) and all(type(i) is int for i in b)
                and b[0] >= 0 and b[1] >= 0 and b[2] > 0 and b[3] > 0
                and b[0]+b[2] <= 320 and b[1]+b[3] <= 240 for b in boxes):
            return evidence
        redness = image[:, :, 2].astype(np.int16) - image[:, :, 1]
        pink = _contour(redness > 75, boxes[0])
        dark = (cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) < 90) & (redness < 35)
        jaws = [_contour(dark, box) for box in boxes[1:]]
        distances = [float(np.sqrt(((pink[:, None] - jaw)**2).sum(axis=2).min())) for jaw in jaws]
        evidence.update(nearGapPx=gap, nearContourDistancesPx=distances)
        if check_profile:
            evidence['nearProfileDistancesPx'] = profile_distances(image, near_observation)
    except (TypeError, ValueError, KeyError, IndexError, cv2.error):
        pass
    return evidence


def _pair(rows):
    if not isinstance(rows, (tuple, list)) or len(rows) != 2:
        return False
    a, b = rows
    if not all(isinstance(r, dict) and _number(r.get('decidedAt')) and
               type(r.get('controllerCursor')) is int and r['controllerCursor'] >= 0 and
               isinstance(r.get('controllerBootId'), str) and r['controllerBootId'] and
               isinstance(r.get('frameIds'), (list, tuple)) and len(r['frameIds']) == 2 for r in rows):
        return False
    if a['controllerBootId'] != b['controllerBootId'] or a['controllerCursor'] != b['controllerCursor']:
        return False
    for first, last in zip(a['frameIds'], b['frameIds']):
        if not isinstance(first, str) or not isinstance(last, str):
            return False
        prefix, _, n = first.rpartition(':')
        other, _, m = last.rpartition(':')
        if not prefix or prefix != other or not n.isascii() or not m.isascii() or not n.isdecimal() or not m.isdecimal() or int(n) >= int(m):
            return False
    return a['decidedAt'] < b['decidedAt']


def _evidence(row):
    box = row.get('sideObjectBox')
    near = row.get('nearObject')
    distances = row.get('nearContourDistancesPx')
    gap = row.get('nearGapPx')
    return (row.get('registeredBackground', True) is True
            and row.get('atTableHeight') is True and row.get('upright') is True
            and _vector(box, 4) and all(type(n) is int for n in box)
            and 0 < box[0] < 1920-box[2] and 0 < box[1] < 1080-box[3]
            and 120 <= box[3] <= 210 and .22 <= box[2]/box[3] <= .41
            and _vector(row.get('sideDistalDepthPx'), 3)
            and isinstance(near, dict) and near.get('occlusion') != 'unresolved' and near.get('centerBetweenJaws') is True
            and near.get('visibleComponents') == 'single_visible_component'
            and _vector(distances, 2) and min(distances) >= 0 and _number(gap) and 12 <= gap <= 145)


def _overlap(row):
    depths, overlap = row.get('sideDistalDepthPx'), row.get('sideOverlapDepthPx')
    height = row['sideObjectBox'][3]
    return (row.get('sideJawComponentVerified') is True and row['nearObject'].get('verticalOverlap') is True
            and _vector(depths, 3) and _vector(overlap, 3)
            and 0 < min(depths) <= max(depths) < height-4 and max(depths)-min(depths) <= 4
            and min(overlap) >= .20*height and max(overlap) < height-4 and max(overlap)-min(overlap) <= 4)


def _start(row):
    geometry = row.get('geometry')
    if not isinstance(geometry, dict) or not all(_number(geometry.get(k)) for k in ('sx','sy','nx','ny','gap')):
        return False
    _, _, w, h = row['sideObjectBox']
    return (abs(geometry['sx']) <= w/2 and -h/3 <= geometry['sy'] <= h/2
            and abs(geometry['nx']) <= 12 and abs(geometry['ny']) <= 44
            and 100 <= row['nearGapPx'] <= 145 and abs(row['nearGapPx']-geometry['gap']) <= 2)


def _receipt(entry, before, after):
    """원장 결합 및 사이의 추가 출력이 없다는 확인은 호출자의 OFF 증명에 의존한다."""
    action = entry.get('action')
    if action not in DEFAULT_START or not _pair(before) or not _pair(after):
        return False
    report = entry.get('report')
    if not isinstance(report, dict) or report.get('schemaVersion') != SCHEMA:
        return False
    plan = report.get('plan')
    trials = report.get('trials')
    if (not isinstance(plan, dict) or not isinstance(trials, list) or len(trials) != 1
            or report.get('status') != 'completed' or report.get('errors') != []
            or report.get('finalIdleOffVerified') is not True or not isinstance(trials[0], dict)):
        return False
    try:
        validate_plan(plan)
        if report.get('planSha256') != plan_digest(plan):
            return False
    except (KeyError, ValueError, TypeError):
        return False
    t = trials[0]
    pulse = t.get('pulse')
    trace = t.get('outputTrace')
    joint, direction = action.split('/')
    motor = PROFILES[joint]['motor']
    sign = PROFILES[joint]['directions'][direction][0]
    if (not isinstance(pulse, dict) or t.get('status') != 'executed' or t.get('offVerified') is not True
            or t.get('id') != plan['sessionId']+'-001' or t.get('motor') != motor
            or pulse != t.get('requestedPulse') or plan.get('pulses') != [pulse]
            or pulse.get('motor') != motor or f"{pulse.get('joint')}/{pulse.get('direction')}" != action
            or not isinstance(trace, list) or not trace or not all(isinstance(e, dict)
                and type(e.get('sequence')) is int and type(e.get('pwm')) is int
                and type(e.get('motor')) is int and 1 <= e['motor'] <= 5
                and type(e.get('actionOrdinal')) is int and type(e.get('atMs')) is int for e in trace)):
        return False
    seq = [e['sequence'] for e in trace]
    powered = [e for e in trace if e['pwm']]
    writes = [e for e in trace if e.get('motor') == motor]
    cursor = entry.get('afterCursor')
    trailing = entry.get('trailingOutputs')
    if not isinstance(trailing, list) or type(cursor) is not int or cursor-seq[-1] != len(trailing):
        return False
    for expected, event in enumerate(trailing, seq[-1]+1):
        if (not isinstance(event, dict) or type(event.get('sequence')) is not int
                or event['sequence'] != expected or type(event.get('motor')) is not int
                or not 1 <= event['motor'] <= 5 or type(event.get('pwm')) is not int or event['pwm'] != 0):
            return False
    start, off = t.get('dispatchBefore'), t.get('offAt')
    before_row, after_row = before[-1], after[0]
    return (plan.get('controllerBootId') == before_row['controllerBootId'] == after_row['controllerBootId']
            and before_row['frameIds'][1].rsplit(':',1)[0] == after_row['frameIds'][1].rsplit(':',1)[0]
            and before_row['frameIds'][0].rsplit(':',1)[0] != after_row['frameIds'][0].rsplit(':',1)[0]
            and int(before_row['frameIds'][1].rsplit(':',1)[1]) < int(after_row['frameIds'][1].rsplit(':',1)[1])
            and _number(start) and _number(off) and before_row['decidedAt'] < start < off < after_row['decidedAt']
            and type(cursor) is int and cursor == after_row['controllerCursor'] >= seq[-1]
            and seq == list(range(before_row['controllerCursor']+1, before_row['controllerCursor']+1+len(seq)))
            and len({e['actionOrdinal'] for e in trace}) == 1
            and all(a['atMs'] <= b['atMs'] for a, b in zip(trace, trace[1:]))
            and bool(powered) and all(e['motor'] == motor and 0 < e['pwm']*sign <= abs(pulse['expectedPwm']) for e in powered)
            and writes[-1]['pwm'] == 0)


def _vote(action, reason):
    return {'action': action, 'reason': reason}


def _choose(rows, history, start_candidates):
    closes = sum(entry['action'] == CLOSE for entry in history)
    if closes and history[-1]['action'] != CLOSE:
        return _vote('hold', 'lift_probe_finished')
    if not all(map(_evidence, rows)):
        return _vote('hold', 'missing_stationary_evidence')
    if closes:
        prior = history[-1]['beforeRows']
        if not all(map(_overlap, rows)):
            return _vote('hold', 'postclose_overlap_unresolved')
        previous_gap = min(r['nearGapPx'] for r in prior)
        new_gap = max(r['nearGapPx'] for r in rows)
        # 새 두 관측 중 하나라도 이전 확인 범위보다 해상 한계 이상 벌어지면 양안 근접을 사용할 수 없다.
        if new_gap-previous_gap >= 4:
            return _vote('hold', 'jaw_reopening_after_last_close')
        initial_close = next(e for e in history if e['action'] == CLOSE)
        initial_gap = min(r['nearGapPx'] for r in initial_close['beforeRows'])
        if all(max(r['nearContourDistancesPx']) <= UNRESOLVED_PX for r in rows) and initial_gap-new_gap >= 4:
            return _vote(LIFT, 'bilateral_image_proximity_after_verified_close_probe_once')
        if previous_gap-new_gap < 4 or closes >= 5:
            return _vote('hold', 'no_resolved_new_closure_or_close_budget')
        if all(min(r['nearContourDistancesPx']) > UNRESOLVED_PX
               and r['nearObject'].get('envelopeBetweenInnerEdges') is True for r in rows):
            return _vote(CLOSE, 'verified_narrowing_object_between_separated_jaws')
        return _vote('hold', 'asymmetric_or_unresolved_contact_candidate')
    if len(history) >= 4 or not all(map(_start, rows)):
        return _vote('hold', 'outside_fixed_open_start_or_approach_budget')
    requested = rows[0].get('fixedPolicyAction')
    if not isinstance(requested, str) or not all(r.get('effectiveAction') == r.get('fixedPolicyAction') == requested for r in rows):
        return _vote('hold', 'stationary_votes_disagree')
    if requested in DEFAULT_START and requested != CLOSE and requested in start_candidates:
        if history and history[-1]['action'] == requested:
            old = history[-1]['beforeRows']
            if not all(_start(r) for r in old):
                return _vote('hold', 'unverified_previous_approach_geometry')
            # 현 고정 반응 모델의 측면 축에서 down은 증가, 두 up은 감소한다.
            direction = 1 if requested == 'wrist/down' else -1
            before = max(direction*r['geometry']['sy'] for r in old)
            after = min(direction*r['geometry']['sy'] for r in rows)
            if after-before < 4:
                return _vote('hold', 'no_resolved_approach_response')
        return _vote(requested, 'fixed_two_view_approach')
    if requested == CLOSE or (requested == 'hold' and all(r.get('fixedPolicyReason') == 'no_predicted_close_coordinate_gain' for r in rows)):
        if (CLOSE in start_candidates and all(_overlap(r) and r['nearObject'].get('envelopeBetweenInnerEdges') is True
                and min(r['nearContourDistancesPx']) > UNRESOLVED_PX for r in rows)):
            return _vote(CLOSE, 'upright_target_overlaps_jaws_in_both_views')
    return _vote('hold', 'no_supported_stationary_action')


def propose_stationary_pick(rows, history=(), *, enabled=False, start_candidates=DEFAULT_START):
    """호출자가 OFF·원본 해시·신선도를 검증한 두 관측과 이번 시도의 전체 명령 이력을 전달한다.

    각 row의 atTableHeight와 upright는 동일 원본 측면 영상과 탁상 기준에서 검증한다.
    닫기와 닫기 이후의 들기에는 동일 원본에서 표식 턱의 귀속까지 검증한 겹침이 필요하다.
    이력 항목은 action, beforeRows, report, afterCursor, trailingOutputs를 가진다.
    trailingOutputs는 report의 마지막 출력 이후 OFF 확인 커서까지의 후속 쓰기 목록이다.
    미완료 시도도 이력에 넣는다. 접촉·파지·들림 결과는 별도 관측이 필요하다.
    """
    if enabled is not True:
        return _vote('hold', 'stationary_policy_disabled')
    if (not _pair(rows) or not isinstance(history, (list, tuple)) or len(history) > 10
            or not all(isinstance(entry, dict) for entry in history)
            or not isinstance(start_candidates, (list, tuple, set, frozenset)) or not start_candidates
            or not all(isinstance(action, str) and action in DEFAULT_START for action in start_candidates)):
        return _vote('hold', 'invalid_episode')
    for i, entry in enumerate(history):
        before = entry.get('beforeRows')
        after = history[i+1].get('beforeRows') if i+1 < len(history) else rows
        if not _receipt(entry, before, after):
            return _vote('hold', 'unverified_command_or_new_observation')
        decision = _choose(before, history[:i], start_candidates)
        if decision['action'] != entry['action']:
            return _vote('hold', 'past_output_not_selected_by_policy')
    return _choose(rows, history, start_candidates)

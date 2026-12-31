"""외부 카메라의 M3 동작 전후 측정값을 오프라인에서 비교한다.

입력은 1920×1080 측면 영상에서 추적한 픽셀 단위 측정값이다. 실제 관절각,
모터 고장 또는 다음 명령 실행 가능 여부를 추론하지 않는다.
"""

from dataclasses import dataclass
from itertools import combinations, product
from math import dist, hypot, isfinite


CUT = 1.5


@dataclass(frozen=True)
class Decisions:
    wrist: str
    radius: str
    tip: str


HOLD = Decisions('hold', 'hold', 'hold')


def _number(x):
    try:
        return type(x) in (int, float) and isfinite(x)
    except OverflowError:
        return False


def _xy(point):
    return (isinstance(point, (list, tuple)) and len(point) == 2
            and all(_number(x) for x in point))


def _in_frame(point):
    return _xy(point) and 0 <= point[0] < 1920 and 0 <= point[1] < 1080


def _valid(track):
    return (isinstance(track, dict)
            and all(_number(track.get(k)) for k in ('along', 'cross', 'arc', 'jitter'))
            # 두 점의 상대 변위도 화면 대각선 두 배를 넘을 수 없다.
            and all(abs(track[k]) <= 2 * hypot(1920, 1080) for k in ('along', 'cross', 'arc'))
            and 0 <= track['jitter'] <= CUT)


def _large(pair):
    # 원 추적이 누락된 경우에만 넓은 범위에서 재정합한 두 신호를 검사한다.
    if not isinstance(pair, dict):
        return False
    tracks = pair.get('lk'), pair.get('corr')
    for t in tracks:
        if not (_valid(t) and t['along'] >= 8 and t['arc'] > 0
                and _number(t.get('pivot')) and _number(t.get('shift'))
                and 0 <= t['pivot'] <= 16 and 5 * t['pivot'] <= t['shift']):
            return False
    return all(abs(tracks[0][k] - tracks[1][k]) <= 3 for k in ('along', 'cross'))


def _confirmed(evidence, sign, tip_x):
    """베이스 흔들림을 빼고 윤곽과 국소 정합이 3×3 쌍 전부에서 일치해야 한다."""
    if not isinstance(evidence, dict):
        return False
    points, pairs = evidence.get('points'), evidence.get('pairs')
    if not (isinstance(points, list) and len(points) == 6
            and isinstance(pairs, list) and len(pairs) == 9):
        return False
    coords = []
    for point in points:
        if not isinstance(point, dict) or not isinstance(point.get('method'), str):
            return False
        xy = point.get('x'), point.get('y')
        if not _in_frame(xy) or not point['method'] or point['method'] != points[0]['method']:
            return False
        coords.append(xy)
    if coords[2][0] != tip_x:
        return False
    for group in (coords[:3], coords[3:]):
        if any(dist(a, b) > CUT for a, b in combinations(group, 2)):
            return False
    for p, (i, j) in zip(pairs, product(range(3), range(3, 6))):
        if not (isinstance(p, dict) and type(p.get('i')) is int and type(p.get('j')) is int
                and (p['i'], p['j']) == (i, j)):
            return False
        base, jaw = p.get('base'), p.get('jaw')
        if not (isinstance(base, dict) and isinstance(jaw, dict)
                and type(base.get('n')) is int and base['n'] >= 20
                and _number(base.get('p90')) and 0 <= base['p90'] <= CUT
                and _xy(base.get('xy')) and hypot(*base['xy']) <= CUT
                and _number(jaw.get('peak')) and .85 <= jaw['peak'] <= 1
                and _xy(jaw.get('xy'))):
            return False
        for dy in (coords[j][1] - coords[i][1], jaw['xy'][1]):
            if sign * (dy - base['xy'][1]) < CUT:
                return False
    return True


def classify(direction, *, lk, corr, ends=None, tip_x=None, center=None, plate=None,
             direct=None):
    """손목, 회전 반경 환산, 직접 판독을 차례대로 적용한 세 판정을 반환한다.

    lk와 corr의 along·arc는 명령 방향이 양수인 손목 변위와 팔꿈치 대비
    상대 변위다. cross는 팔꿈치에서 손목을 향하는 축 성분이다.
    ends는 명령 전 팔꿈치·손목 좌표, tip_x는 마지막 명령 전 집게 끝 x다.
    """
    if direction not in ('up', 'down'):
        return HOLD
    tracks = lk, corr
    if lk is None or corr is None:
        if any(t is not None and not _valid(t) for t in tracks):
            return HOLD
        if isinstance(center, dict) and all(center.get(k) is not None for k in ('lk', 'corr')):
            return Decisions('move', 'move', 'move') if _large(center) else HOLD
        return Decisions('move', 'move', 'move') if _large(plate) else HOLD
    if not all(_valid(t) for t in tracks):
        return HOLD
    moving = [t['along'] >= CUT for t in tracks]
    positive = all(t['arc'] > 0 for t in tracks)
    if all(moving):
        return Decisions('move', 'move', 'move') if positive else HOLD
    wrist = 'hold' if any(moving) else 'flag'
    if not (isinstance(ends, (tuple, list)) and len(ends) == 2
            and all(_in_frame(p) for p in ends) and _number(tip_x) and 0 <= tip_x < 1920):
        return Decisions(wrist, 'hold', 'hold')
    (ex, ey), (wx, wy) = ends
    dx, dy = wx - ex, wy - ey
    length = hypot(dx, dy)
    if not length:
        return Decisions(wrist, 'hold', 'hold')
    sign = 1 if direction == 'down' else -1
    projected = [(-dx * t['along'] + sign * dy * t['cross'] + (wx - tip_x) * t['arc'])
                 / length for t in tracks]
    radius = 'hold'
    if wrist == 'flag' and all(isfinite(v) for v in projected):
        if min(projected) >= CUT and positive:
            radius = 'move'
        elif max(projected) < CUT:
            radius = 'flag'
    # 손목 판정이 엇갈린 경우 두 환산치와 두 영상 검사가 모두 필요하다.
    tip = radius
    if (wrist == 'hold' and positive and all(isfinite(v) and v >= CUT for v in projected)
            and _confirmed(direct, sign, tip_x)):
        tip = 'move'
    return Decisions(wrist, radius, tip)

"""측면 겹침이 남아 있는 동안 한 번의 이격만 검증한다. 재하강·닫기는 별도 판단이다."""
from itertools import product

from learning.action_execution import finite
from learning.open_grasp import supported_face
from learning.sequence_approach import (JITTER, _depth_verified, _jaw, _wrist_window,
                                        observed_progress, side_progress)
from learning.table_grip import centered, close_geometry_blockers, stable

UP, DOWN = 'elbow/up', 'wrist/down'
DEPTHS = ('distalDepth', 'edgeOverlapDepth', 'sideOverlapDepth')
END_REASONS = {'clear_before_descent', 'preemptive_window_unverified', 'preemptive_reentry_unverified',
               'preemptive_gain_unverified', 'preclose_ready'}


def _near_midpoint(f):
    """분홍색 무게중심과 별도로 양턱 기준 물체 외곽의 중간 높이를 본다."""
    return f['nearTop'] + f['objectHeight']/2


def supported(f):
    return bool(f and f.get('sideTracking') == 'paired_markers' and _depth_verified(f)
                and _wrist_window(f) and not close_geometry_blockers(f) and centered(f)
                and len(f.get('preemptiveBracket') or []) == 2 and supported_face(f)
                and all(max(f[k])-min(f[k]) <= JITTER for k in DEPTHS))


def motion_verified(start, f):
    return (supported(start) and supported(f)
            and abs(start['gap']-f['gap']) <= JITTER
            and f['nearTop']-start['nearTop'] <= JITTER
            and _near_midpoint(f)-_near_midpoint(start) <= JITTER
            and all(max(f[k])-min(start[k]) <= JITTER for k in DEPTHS))


def select(policy, f, eligible):
    """기존 재진입 후보가 우측 여유만으로 보류될 때 시연의 이격 기울기를 비교한다."""
    menu = policy.labels if eligible is None else eligible
    if (not supported(f) or f['sy'] < 0 or max(f['distalDepth']) >= 70
            or abs(f['nx']) > policy.center_band-JITTER
            or not {UP, DOWN, 'wrist/up'} <= set(menu)):
        return policy.result('hold', 'preemptive_window_unverified', f)
    path = policy._side_clearance(f, menu)
    if (not path or path['reason'] != 'descent_side_room_unverified' or path['rejectedLabel'] != DOWN):
        return policy.result('hold', 'preemptive_reentry_unverified', f)
    slopes = {}
    for label in (UP, 'wrist/up', DOWN):
        direction = policy._direction(label)
        if (direction is None or direction[0]*direction[1] <= 0 or direction[1]*direction[3] <= 0
                or 3 not in policy.responses[label]['progressChannels']):
            return policy.result('hold', 'side_direction_unverified', f)
        slopes[label] = float(direction[0]/direction[1])
    # 같은 깊이를 되찾을 때 소진하는 폭을 빼고도 이득이 있는 방향만 검토한다.
    # 동률 또는 전용 제동을 검증하지 않은 방향이 우세하면 대체 동작 없이 멈춘다.
    # 3열 지지를 유지하며 턱끝과 말단 깊이가 함께 변하는 선형 가정에서만
    # 성립하는 상한이다. 정지 후에는 각각의 실제 변화를 별도로 검사한다.
    headroom = min(min(f['sideProjectionProfile']['supportedDepthPx']), min(f['distalDepth'])+1) - .2*f['height']
    gain = headroom * (slopes[UP]-slopes[DOWN])
    if slopes[UP] <= slopes['wrist/up'] or gain <= JITTER:
        return policy.result('hold', 'preemptive_gain_unverified', f, netGainUpperPx=gain)
    return policy.result(UP, 'clear_before_descent', f, directionSlopes=slopes,
                         netGainUpperPx=gain, descentSideRoomPx=path['descentSideRoomPx'])


def stable_support(a, b):
    return (motion_verified(a, b) and motion_verified(b, a) and stable(a, b)
            and all(abs(x-y) <= JITTER for x, y in zip(a['preemptiveBracket'], b['preemptiveBracket']))
            and abs((a['preemptiveBracket'][1]-a['preemptiveBracket'][0])
                    - (b['preemptiveBracket'][1]-b['preemptiveBracket'][0])) <= JITTER
            and all(abs(x-y) <= JITTER for key in ('widthPx', 'supportedDepthPx', 'threeColumnDepthPx')
                    for x, y in zip(a['sideProjectionProfile'][key], b['sideProjectionProfile'][key])))


def improved(before, after, slope):
    """전후 두 쌍의 모든 조합에서 원래 깊이까지 되돌아가는 비용을 뺀 이득을 본다."""
    if (not finite(slope) or slope <= 0 or len(before) != 2 or len(after) != 2
            or not stable_support(*before) or not stable_support(*after)):
        return False
    for a, b in product(before, after):
        # 시연 기울기는 Δsx/Δsy다. 물체 상단이나 암부 경계의 이동으로
        # 복귀 거리가 작아 보일 때도 기존 깊이 손실과 턱끝 이동을 모두 반영한다.
        rise = max(max(a['distalDepth'])-min(b['distalDepth']),
                   a['sy']-b['sy'], _jaw(a)[1]-_jaw(b)[1])
        cost = slope * rise
        gain = min(b['width']/2-b['sx'] - (a['width']/2-a['sx']),
                   a['sx']-b['sx'], _jaw(a)[0]-_jaw(b)[0])
        if not (motion_verified(a, b) and observed_progress(a, b, UP) and side_progress(a, b)
                and min(a['distalDepth'])-max(b['distalDepth']) > JITTER
                and a['ny']-b['ny'] > JITTER and a['nearTop'] > b['nearTop']
                and _near_midpoint(a)-_near_midpoint(b) > JITTER
                and abs(b['nx']) <= abs(a['nx'])+JITTER and gain-cost > JITTER):
            return False
    return True

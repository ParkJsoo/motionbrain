"""측면 겹침이 남아 있는 동안 한 번의 이격만 검증한다. 재하강·닫기는 별도 판단이다."""
from itertools import product

from learning.action_execution import finite
from learning.open_grasp import supported_face
from learning.sequence_approach import (JITTER, RIGHT_DRIFT_PX, _depth_verified, _jaw, _wrist_window,
                                        observed_progress, side_progress)
from learning.table_grip import centered, close_geometry_blockers, stable

UP, DOWN = 'elbow/up', 'wrist/down'
DEPTHS = ('distalDepth', 'edgeOverlapDepth', 'sideOverlapDepth')
END_REASONS = {'clear_before_descent', 'preemptive_window_unverified', 'preemptive_reentry_unverified',
               'preemptive_gain_unverified', 'preemptive_reference_missing', 'preclose_ready'}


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


def _travel(a, b):
    """측면에서 실제로 얻은 폭과 복귀 시 보상할 최대 상승량."""
    gain = min(b['width']/2-b['sx'] - (a['width']/2-a['sx']),
               a['sx']-b['sx'], float(_jaw(a)[0]-_jaw(b)[0]))
    rise = max(max(a['distalDepth'])-min(b['distalDepth']),
               a['sy']-b['sy'], float(_jaw(a)[1]-_jaw(b)[1]))
    return gain, rise, a['ny']-b['ny']


def _nearby(a, b):
    # 실측 전이의 출발점만 비교한다. 종단에서 닮은 사례를 고르지 않는다.
    return (stable_support(a, b) and all(abs(a[k]-b[k]) <= JITTER
            for k in ('nearTop', 'objectHeight', 'objectWidth', 'leftMargin', 'rightMargin')))


def _verified_rise(a, b):
    # 사후 판정에서 거부할 상승을 사전 예측에서도 인정하지 않는다.
    return (motion_verified(a, b) and observed_progress(a, b, UP) and side_progress(a, b)
            and min(a['distalDepth'])-max(b['distalDepth']) > JITTER
            and a['ny']-b['ny'] > JITTER and a['nearTop'] > b['nearTop']
            and _near_midpoint(a)-_near_midpoint(b) > JITTER
            and abs(b['nx']) <= abs(a['nx'])+JITTER)


def forecast(policy, f, slopes):
    """같은 출력·제동의 상승→복귀를 한 단위로 비교한다. 불리한 관측도 포함한다."""
    down = policy.responses[DOWN]['delta']
    # 구형 시연은 방향과 복귀 비용의 하한에만 사용한다.
    side_cost = slopes[DOWN]
    near_cost = float(down[0]/down[3])
    samples = getattr(policy, 'clearance_trials', ())
    trials = [i for i, t in enumerate(samples) if all(_nearby(f, start) for start in t[0])]
    if not trials or not policy.clearance_angles:
        return None
    gains, rises, near_rises, costs = [], [], [], []
    for index in trials:
        before, raised, returned = samples[index]
        for a, b, c in product(before, raised, returned):
            lost_room = max(0., a['width']/2-a['sx'] - (f['width']/2-f['sx']))
            if (not _verified_rise(a, b) or not _verified_rise(f, b)
                    or not motion_verified(c, b) or not observed_progress(b, c, DOWN)
                    or c['ny']-b['ny'] <= JITTER
                    or abs(c['ny']-a['ny']) > JITTER or abs(c['sy']-a['sy']) > JITTER
                    or abs(_jaw(c)[1]-_jaw(a)[1]) > JITTER
                    or any(abs(x-y) > JITTER for x,y in zip(a['distalDepth'], c['distalDepth']))
                    or abs(b['nx']) > policy.center_band
                    or (policy.descent_side_room(b, DOWN) or 0) <= lost_room):
                return None
            gain, rise, near = _travel(a, b)
            # 복귀 폭은 측면·근접 영상의 실제 세로 이동량 중 불리한 비율을 적용한다.
            drift = max(c['sx']-b['sx'], float(_jaw(c)[0]-_jaw(b)[0]),
                        b['width']/2-b['sx'] - (c['width']/2-c['sx']))
            fall = min(c['sy']-b['sy'], float(_jaw(c)[1]-_jaw(b)[1]),
                       min(c['distalDepth'])-max(b['distalDepth']))
            if fall <= JITTER or drift < 0:
                return None
            query_gain, query_rise, query_near = _travel(f, b)
            gains.append(min(gain, query_gain))
            rises.append(max(rise, query_rise))
            near_rises.append(max(near, query_near))
            costs.append(drift)
            side_cost = max(side_cost, drift/fall)
            near_cost = max(near_cost, drift/(c['ny']-b['ny']))
    cost = max(max(costs), side_cost*max(rises), near_cost*max(near_rises))
    return dict(side=side_cost, near=near_cost, drift=max(costs), trials=trials,
                angles=[min(policy.clearance_angles), max(policy.clearance_angles)],
                netGainPx=min(gains)-cost)


def same_estimate(first, second):
    """선택부터 최종 제출까지 같은 참고 전이와 같은 복귀 비용을 요구한다."""
    a, b = (row.get('clearanceEstimate') for row in (first, second))
    return (all(isinstance(v, dict) and finite(v.get('netGainPx')) and v['netGainPx'] > JITTER
                and all(finite(v.get(k)) and v[k] > 0 for k in ('side', 'near'))
                and finite(v.get('drift')) and v['drift'] >= 0
                and v.get('trials') and len(v.get('angles', [])) == 2
                and all(finite(x) for x in v['angles']) for v in (a, b))
            and all(a[k] == b[k] for k in ('side', 'near', 'drift', 'trials', 'angles')))


def select(policy, f, eligible):
    """기존 재진입 후보가 우측 여유만으로 보류될 때 실측 왕복의 순이득을 비교한다."""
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
    if slopes[UP] <= slopes['wrist/up']:
        return policy.result('hold', 'preemptive_gain_unverified', f)
    estimate = forecast(policy, f, slopes)
    if estimate is None:
        return policy.result('hold', 'preemptive_reference_missing', f)
    if not finite(estimate['netGainPx']) or estimate['netGainPx'] <= JITTER:
        return policy.result('hold', 'preemptive_gain_unverified', f, clearanceEstimate=estimate)
    return policy.result(UP, 'clear_before_descent', f, directionSlopes=slopes,
                         clearanceEstimate=estimate, descentSideRoomPx=path['descentSideRoomPx'])


def stable_support(a, b):
    return (motion_verified(a, b) and motion_verified(b, a) and stable(a, b)
            and all(abs(x-y) <= JITTER for x, y in zip(a['preemptiveBracket'], b['preemptiveBracket']))
            and abs((a['preemptiveBracket'][1]-a['preemptiveBracket'][0])
                    - (b['preemptiveBracket'][1]-b['preemptiveBracket'][0])) <= JITTER
            and all(abs(x-y) <= JITTER for key in ('widthPx', 'supportedDepthPx', 'threeColumnDepthPx')
                    for x, y in zip(a['sideProjectionProfile'][key], b['sideProjectionProfile'][key])))


def improved(before, after, slope, *, near_cost=0., drift=0., reentry_slope=None):
    """전후 두 쌍의 모든 조합에서 원래 깊이까지 되돌아가는 비용을 뺀 이득을 본다."""
    if (not finite(slope) or slope <= 0 or not finite(near_cost) or near_cost < 0
            or not finite(drift) or drift < 0 or len(before) != 2 or len(after) != 2
            or not stable_support(*before) or not stable_support(*after)):
        return False
    for a, b in product(before, after):
        if reentry_slope is not None:
            if not finite(reentry_slope) or reentry_slope <= 0:
                return False
            room = b['width']/2-b['sx']
            if room <= JITTER + max(RIGHT_DRIFT_PX[DOWN], (70-min(b['distalDepth']))*reentry_slope):
                return False
        gain, rise, near = _travel(a, b)
        cost = max(slope * rise, near_cost * near, drift)
        if not (_verified_rise(a, b) and gain-cost > JITTER):
            return False
    return True

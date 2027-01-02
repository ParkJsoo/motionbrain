"""V2 접근 전용. 시연에서 방향을 얻고 남은 오차는 매번 영상에서 다시 읽는다."""
import numpy as np

from learning.action_execution import finite
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_open_side
from learning.relative_response_policy import (APPROACH, MAX_TIP_OFFSET_PX, RelativeResponsePolicy,
                                              feature_vector, normalized, optical_profile)


LATERAL = ('base/left', 'base/right')
DIRECTIONS = (*APPROACH, *LATERAL)
PLANNED = ('visual_waypoint', 'visual_alignment', 'visual_preclose', 'visual_brake')
# 두 쌍에서 허용하는 영상 흔들림과 움직임 판정의 사각대. 단위는 픽셀이다.
JITTER = 2.
# 근접 하강 뒤 정지 영상까지 관측한 우측 이동량. M2 17px, M3 21px.
# 다음 명령의 예상 이동량이나 최대치가 아니라 재관측 전 소진할 수 있는 여유다.
RIGHT_DRIFT_PX = {'wrist/down': 17., 'elbow/down': 21.}
# 일반 접근 후보의 방향 내적은 이 값을 초과해야 한다.
MIN_DIRECTION_GAIN_PX = 1.


def _object(f):
    x, y, w, h = f['sideBox']
    return np.array([x+w/2, y, y+h])


def _same_scene(start, now):
    # 과거 탁상 기준에는 추적 방식이 없을 수 있다. 관측에 기록된 방식은 이후에도 유지한다.
    return (all(now.get(k) == start.get(k) for k in ('nearObservationMode', 'sideObservationMode'))
            and ('sideTracking' not in start or start['sideTracking'] == now.get('sideTracking'))
            and np.max(np.abs(_object(now)-_object(start))) <= 4)


def _jaw(f):
    x, y, w, _ = f['sideBox']
    return np.array([x+w/2+f['sx'], y+f['sy']])


def side_progress(start, after):
    """물체 상자가 움직인 것만으로 측면 여유가 생겼다고 판정하지 않는다."""
    return start['sx']-after['sx'] > JITTER and _jaw(start)[0]-_jaw(after)[0] > JITTER


def side_window(f):
    """말단 검출 영역은 기둥 윗변 60px 위부터다. 깊이 유실로 검사 범위를 벗어나지 않는다."""
    return f['objectHeight'] > 50 and f['sx'] >= 0 and f['sy'] >= -60


def _withdrawal_brake(start, f, band, label):
    """중심 띠를 벗어나는 순간 두 영상이 이격을 입증할 때만 정지를 계획한다."""
    return (side_window(start) and start['sy'] >= 0 and side_window(f)
            and abs(start['nx']) <= band and abs(f['nx']) <= 8
            and abs(f['nx']-start['nx']) <= JITTER
            and min(f['leftMargin'], f['rightMargin']) >= 12 and 110 <= f['gap'] <= 145
            and observed_progress(start, f, label) and side_progress(start, f)
            and _depth_verified(start) and min(start['distalDepth'])-max(f['distalDepth']) > JITTER
            and start['ny']-f['ny'] > JITTER)


def stable_pair(first, second, *, check_depth=False, check_side=False):
    return _stable_features(first.get('features'), second.get('features'),
                            check_depth=check_depth, check_side=check_side)


def _near_depth_required(f):
    # 턱끝보다 최대 35px 아래의 말단은 이미 기둥과 겹칠 수 있다.
    depth = f.get('distalDepth')
    return f['sy'] >= -MAX_TIP_OFFSET_PX or (depth is not None and any(x >= 0 for x in depth))


def _stable_features(a, b, *, check_depth, check_side):
    if check_depth and a and b and (_near_depth_required(a) or _near_depth_required(b)
                                  or check_side and (side_window(a) or side_window(b))):
        if (not _depth_verified(a) or not _depth_verified(b)
                or max(abs(x-y) for x, y in zip(a['distalDepth'], b['distalDepth'])) > JITTER):
            return False
    return bool(a and b and _same_scene(a, b)
                and np.max(np.abs(feature_vector(a)-feature_vector(b))) <= JITTER
                and np.max(np.abs(_object(a)-_object(b))) <= JITTER
                and np.max(np.abs(_jaw(a)-_jaw(b))) <= JITTER)


def observed_progress(start, after, label):
    """실제 정지 장면으로 진행을 확인한다. 미변화·역행을 같은 명령으로 덮지 않는다."""
    if not _same_scene(start, after):
        return False
    if label in LATERAL:
        return abs(start['nx'])-abs(after['nx']) > JITTER
    direction = 1 if label.endswith('/down') else -1
    return bool(direction * (after['sy']-start['sy']) > JITTER
                and direction * (_jaw(after)[1]-_jaw(start)[1]) > JITTER)


def _brake_cue(start, now, label):
    """작은 이동은 정지 요청에만 쓴다. 출력 차단 후 진행 판정과 구분한다."""
    sign = 1 if label == 'base/left' else -1
    shift = sign * (now['nx'] - start['nx'])
    # 중심과 물체 양쪽 경계의 상대 변화가 같은 방향인지 확인한다.
    left = sign * (now['leftMargin'] - start['leftMargin'])
    right = sign * (start['rightMargin'] - now['rightMargin'])
    return shift > JITTER or (shift >= .5 and min(left, right) >= 0 and left + right >= 1)


def _depth_verified(f):
    """세 밝기 기준의 측정이 일치하고 같은 턱끝을 가리키는지 확인한다."""
    depth = f.get('distalDepth')
    return (not f.get('distalDepthAmbiguous') and depth is not None and len(depth) == 3 and np.isfinite(depth).all()
            and 8 <= min(depth)-f['sy'] and max(depth)-f['sy'] <= MAX_TIP_OFFSET_PX and max(depth)-min(depth) <= 4)


def left_edge_start(f, band):
    """왼쪽 정렬 경계 바로 밖에서만 짧은 정지 검사를 시험한다."""
    return (0 < -f['nx'] - band <= JITTER and f.get('sideTracking') == 'paired_markers'
            and _depth_verified(f) and SequenceApproachPolicy._sweep_clear(f)
            and min(f['leftMargin'], f['rightMargin']) >= 12 and 110 <= f['gap'] <= 145)


def _side_room(f, slope):
    # 남은 깊이에 대한 여유를 평가한다. 명령 길이나 실제 도달량으로 쓰지 않는다.
    return 35-f['sx']-slope*max(0, 70-f['distalDepth'][1])


def wrist_clearance_gain(start, after, slope):
    """상승으로 잃은 깊이를 다시 채울 때 필요한 폭까지 빼고 실제 이득을 본다."""
    return (_depth_verified(after) and min(start['distalDepth'])-max(after['distalDepth']) > JITTER
            and start['ny']-after['ny'] > JITTER
            and _side_room(after, slope)-_side_room(start, slope) > JITTER)


def wrist_descent_gain(start, after):
    """외부 턱끝만 내려가거나 두 영상이 서로 반대이면 하강을 이어가지 않는다."""
    return (_depth_verified(after) and min(after['distalDepth'])-max(start['distalDepth']) > JITTER
            and after['ny']-start['ny'] > JITTER)


def _depth_room(f):
    # 직전 근접 하강에서 오른쪽 3px, 세 밝기 기준 최소 깊이 증가 11px.
    # 남은 깊이에 필요한 폭만 예약한다. 한 명령의 변위를 예측하지 않는다.
    return 35 - f['sx'] - max(0, 70-min(f['distalDepth'])) * 3/11


def shoulder_reentry_gain(start, after, band, slope, *, depth_step=False):
    """하강 깊이가 늘어도 확보한 측면 여유를 소진하면 진전으로 세지 않는다."""
    if not _depth_verified(after) or not _depth_verified(start):
        return False
    drift = max(after['sx']-start['sx'], _jaw(after)[0]-_jaw(start)[0])
    if depth_step:
        gain = min(after['distalDepth']) - max(start['distalDepth'])
        if _depth_room(after) < JITTER or 11*drift > 3*gain:
            return False
    elif drift > JITTER:
        return False
    return (_wrist_window(after) and abs(after['nx']) <= band
            and (max(after['distalDepth']) < 97 and after['sy'] < 82
                 and after['height'] > max(after['distalDepth']) + 4)
            and min(after['distalDepth']) - max(start['distalDepth']) > JITTER
            and after['ny'] >= start['ny'] - JITTER
            and _side_room(after, slope) >= JITTER)


def _wrist_window(f):
    return (side_window(f) and min(f['leftMargin'], f['rightMargin']) >= 12
            and 110 <= f['gap'] <= 145 and abs(f['nx']) <= 8 and f['ny'] < 44)


def alignment_geometry_stable(start, now):
    """좌표와 물체 크기의 변화만 비교한다. 턱끝 자체의 유효성은 별도다."""
    # 중심이 그대로여도 물체가 커지면서 양쪽 턱 여유가 동시에 줄 수 있다.
    geometry = ('leftMargin', 'rightMargin', 'objectWidth', 'objectHeight', 'nearTop')
    return (_stable_features(start, now, check_depth=False, check_side=False)
            and all(abs(a-b) <= JITTER for a,b in zip(start['distalDepth'], now['distalDepth']))
            and all(abs(now[k] - start[k]) <= JITTER for k in geometry))


def alignment_stable(start, now):
    return bool(start and now and _depth_verified(start) and _depth_verified(now)
                and alignment_geometry_stable(start, now))


def _descent_room(f, goals, *, reentry_slope=None):
    """턱끝이 기둥 윗변을 지난 뒤에는 관측된 광학 창에 하강 여유가 있어야 한다."""
    if reentry_slope is not None:
        if not side_window(f) or _side_room(f, reentry_slope) < JITTER:
            return False
    elif f['sy'] < 0:
        return True
    depth = f['distalDepth']
    margin = min(f['leftMargin'], f['rightMargin'])
    profiles = {g['profile'] for g in goals}
    shallow = ('observed_shallow' in profiles and abs(f['sx']) <= f['width']/2-2
               and 38 <= f['objectHeight'] <= 50 and f['height']-max(depth)-4 >= 100
               and 38 <= f['objectWidth'] <= 52 and margin >= 20 and f['gap'] <= 135
               and f['sy'] < 42 and max(depth) < 61)
    deep = ('observed_deep' in profiles and -6 <= f['sx'] < 35 and margin >= 12 and f['gap'] <= 145
            and f['sy'] < 82 and max(depth) < 97)
    return (shallow or deep) and f['gap'] >= 110 and f['ny'] < 44 and f['height'] > max(depth)+4


def corrective_pair(prior, pairs, band):
    """확인된 계획 정지 후 중심을 넘어선 경우에만 반대쪽으로 한 번 보정한다."""
    start = prior['start']
    sign = 1 if prior['label'] == 'base/right' else -1
    reverse = 'base/left' if sign == 1 else 'base/right'
    return (prior['planned'] and sign * start['nx'] > band
            and SequenceApproachPolicy._sweep_clear(start)
            and all(p['action'] == reverse and sign * p['features']['nx'] < -band
                    and _same_scene(start, p['features'])
                    and SequenceApproachPolicy._sweep_clear(p['features']) for p in pairs))


class SequenceApproachPolicy(RelativeResponsePolicy):
    """시연 속도와 별개의 새 명령에 시연 한 번의 전체 변위를 예측값으로 쓰지 않는다."""

    excluded = frozenset()
    stop_at_side_window = False

    def __init__(self, artifact, **kwargs):
        super().__init__(artifact, **kwargs)
        if self.approach_evaluation != 'close_coordinates' or self.open_start_approach:
            raise ValueError('sequence_v2_requires_registered_close_coordinates')
        self.labels = list(DIRECTIONS)
        self.timings = {}

    def observe(self, side, near):
        if getattr(self, 'timings', {}).get('elbow/up', {}).get('preemptiveClearance'):
            from learning.close_observation import _ApproachObservation
            return _ApproachObservation(self).observe(side, near)
        rgb = np.asarray(side.convert('RGB'))
        observed = observe_open_side(rgb, view_id=self.view_id, check_repeated_tip=True)
        features = self._features_from_side(rgb, near, observed)
        features['sideTracking'] = observed['trackingMode']
        return features

    @staticmethod
    def _sweep_clear(f):
        # 턱끝이 판독 창보다 위에 있고 창도 비어 있을 때만 말단 미검출을 허용한다.
        depth = f['distalDepth']
        if f.get('distalDepthAmbiguous'):
            return False
        if depth is None:
            return f['sy'] < -60
        return (f['sy'] <= -35 and isinstance(depth, (list, tuple)) and len(depth) == 3
                and all(finite(d) and d < 0 for d in depth) and _depth_verified(f))

    def _return_view(self, f, q):
        # 오른쪽 구동 한 건에서 실제 관찰한 중심 통과~정지 구간(픽셀, 흔들림 2px 포함).
        # 모델 범위의 nx 하한만 벗어난 경우다. 다른 축이나 목표 판정에는 사용하지 않는다.
        return (self.timings.get('base/left', {}).get('visualBrake')
                and q[2] < self.bounds[0, 2]
                and all(self.bounds[0, i] <= q[i] <= self.bounds[1, i] for i in (0, 1, 3))
                and -31 <= f['nx'] < -self.center_band and 8 <= f['ny'] <= 16
                and 130 <= f['gap'] <= 135 and min(f['leftMargin'], f['rightMargin']) >= 7
                and 30 <= f['objectWidth'] <= 38 and 49 <= f['objectHeight'] <= 53
                and 56 <= f['width'] <= 60 and 180 <= f['height'] <= 185
                and -20 <= f['sx'] <= -10 and -74 <= f['sy'] <= -67 and self._sweep_clear(f))

    def _direction(self, label):
        # 단위 영상 방향. 주 채널 부호가 시연의 동작 의미와 맞지 않으면 후보에서 제외한다.
        delta = np.asarray(self.responses[label]['delta'], dtype=float)
        index = 2 if label in LATERAL else 1
        sign = 1 if label.endswith(('/down', '/left')) else -1
        if sign * delta[index] <= 0 or index not in self.responses[label]['progressChannels']:
            return None
        return delta / np.linalg.norm(delta)

    def descent_side_room(self, f, label, *, start=None):
        """등록된 근접 하강에만 적용한다. 왼쪽 밖에서 안으로 들어올 여유는 보존한다."""
        if label not in RIGHT_DRIFT_PX or not self.timings.get(label, {}).get('nearReviewMs'):
            return None
        # 정지 두 쌍 중 한 쪽만 근접 경계에 걸쳐도 양쪽의 실측 여유를 확인한다.
        if f['sy'] < -MAX_TIP_OFFSET_PX-JITTER and not (start is not None and _near_depth_required(start)):
            return None
        direction = self._direction(label)
        if direction is None or not _depth_verified(f):
            return None  # decide에서 방향·깊이를 별도로 검사한다.
        # 한 번의 관측 변위와 남은 깊이에 대한 시연 기울기를 더하지 않는다.
        remaining = max(0., 70-min(f['distalDepth'])) if f['objectHeight'] > 50 else 0.
        drift = max(RIGHT_DRIFT_PX[label], remaining * float(direction[0]/direction[1]))
        return f['width']/2-f['sx']-drift-JITTER

    def _approach_vote(self, label, reason, f, **details):
        room = self.descent_side_room(f, label)
        if room is not None and room <= 0:
            return self.result('hold', 'descent_side_room_unverified', f, rejectedLabel=label,
                               descentSideRoomPx=room)
        return self.result(label, reason, f, **details)

    def _residual(self, f):
        # 기존 두 광학 창에서 가장 가까운 좌표를 구한다. 창 진입만으로 정렬을 선언하지 않는다.
        half = f['width']/2-2
        windows = dict(observed_shallow=([-half, 20, -8, 14, 110], [half, 42, 8, 44, 135]),
                       observed_deep=([-6, 22, -8, 8, 110], [35, 82, 8, 44, 145]))
        point = feature_vector(f)
        # 가까워져 얕은 창의 물체 높이를 넘으면 깊은 창의 말단 깊이도 비교한다.
        # sy만 창 안에 들어가도 말단이 부족할 수 있다. 성공은 _matched에서만 판정한다.
        if (self.timings.get('elbow/down', {}).get('nearReviewMs') and f['sy'] >= 0
                and f['objectHeight'] > 50 and f.get('distalDepth')
                and any(g['profile'] == 'observed_deep' for g in self.goals)):
            diff = np.clip(point, *windows['observed_deep'])-point
            diff[1] = max(diff[1], 70-f['distalDepth'][1])
            return diff
        return min((np.clip(point, *windows[g['profile']])-point for g in self.goals), key=np.linalg.norm)

    def _matched(self, f, q):
        profile = optical_profile(f, use_shallow_color_core=self.check_shallow_color_core)
        return next((g for g in self.goals if profile == g['profile'] and
                     np.linalg.norm((q-g['point'])/[.65, .22, .10, .24]) <= 1), None)

    def _side_clearance(self, f, eligible):
        """깊은 목표의 오른쪽 경계에서 이격과 재진입 방향만 비교한다."""
        if (not self.timings.get('elbow/up', {}).get('clearanceReviewMs') or not side_window(f)
                or not any(g['profile'] == 'observed_deep' for g in self.goals)):
            return None
        depth = f['distalDepth'][1]
        if depth >= 70 and f['sx'] <= 35:
            return None
        return self._side_direction(f, eligible)

    def _side_direction(self, f, eligible):
        # 시연 한 번의 변위 대신 하강 높이당 측면 이동 방향을 비교한다.
        # M3가 더 오른쪽으로 향할 때만 M3로 물러나 M2로 내려가는 경로를 쓴다.
        slopes = {}
        for label in ('elbow/up', 'wrist/down', 'elbow/down'):
            direction = self._direction(label)
            if (direction is None or direction[1]*direction[3] <= 0
                    or 3 not in self.responses[label]['progressChannels']):
                return self.result('hold', 'side_direction_unverified', f)
            slopes[label] = float(direction[0]/direction[1])
        wrist = slopes['wrist/down']
        if not 0 <= wrist < min(slopes['elbow/up'], slopes['elbow/down']):
            return self.result('hold', 'side_direction_unverified', f)
        room = _side_room(f, wrist)
        withdraw = room < JITTER
        if withdraw and f['sy'] < -MAX_TIP_OFFSET_PX:
            # 이미 기둥 위로 이격한 상태에서 추가 상승을 새로 허용하지 않는다.
            return self.result('hold', 'side_path_unavailable', f, sideRoomPx=room,
                               blockedBy='already_above_withdrawal_window')
        label = 'elbow/up' if withdraw else 'wrist/down'
        if ((eligible is not None and label not in eligible)
                or not withdraw and not _descent_room(f, self.goals, reentry_slope=wrist)):
            return self.result('hold', 'side_path_unavailable', f)
        return self._approach_vote(label, 'clear_before_descent' if withdraw else 'wrist_reentry', f,
                                   sideRoomPx=room, directionSlopes=slopes)

    def _depth_step(self, f, eligible):
        """V9은 가까운 쪽 턱의 정렬 여유가 부족하면 하강 전에 M2로 이격한다."""
        label = 'shoulder/down'
        shoulder = self._direction(label)
        wrist = self._direction('wrist/down')
        if (shoulder is None or shoulder[0] > 0 or shoulder[3] < 0
                or wrist is None or wrist[0] <= 0 or wrist[3] <= 0
                or 3 not in self.responses['wrist/down']['progressChannels']):
            return self.result('hold', 'side_direction_unverified', f)
        slope = float(wrist[0]/wrist[1])
        reserve = self.timings[label].get('centerReservePx', 0)
        if reserve and abs(f['nx']) > self.center_band - reserve:
            up = self._direction('wrist/up')
            if (f['nx'] >= 0 or not _wrist_window(f) or not _depth_verified(f) or f['sy'] < 0
                    or up is None or up[0] >= 0 or up[2] <= 0 or up[3] >= 0
                    or 3 not in self.responses['wrist/up']['progressChannels']
                    or not _descent_room(f, self.goals, reentry_slope=slope) or _depth_room(f) < JITTER
                    or eligible is not None and not {'wrist/up', label}.issubset(eligible)):
                return self.result('hold', 'side_path_unavailable', f)
            return self.result('wrist/up', 'clear_before_descent', f,
                               directionSlopes={'wrist/down': slope}, centerReservePx=reserve)
        if (not _wrist_window(f) or not _depth_verified(f) or f['sy'] < 0
                or abs(f['nx']) > self.center_band or max(f['distalDepth']) >= 70
                or not any(g['profile'] == 'observed_deep' for g in self.goals)
                or not _descent_room(f, self.goals, reentry_slope=slope)
                or _depth_room(f) < JITTER or eligible is not None and label not in eligible):
            return self.result('hold', 'side_path_unavailable', f)
        return self.result(label, 'shoulder_reentry', f,
                           sideRoomPx=min(_side_room(f, slope), _depth_room(f)),
                           directionSlopes={'wrist/down': slope})

    def _wrist_clearance(self, f, eligible, lateral):
        """M3를 제외한 근접 경로. 한 번의 M2 왕복으로 가로 오차가 줄어든다고 가정하지 않는다."""
        if (not _wrist_window(f) or not _depth_verified(f)
                or not any(g['profile'] == 'observed_deep' for g in self.goals)):
            return self.result('hold', 'wrist_window_unverified', f)
        slopes = {}
        for label in ('wrist/up', 'wrist/down'):
            direction = self._direction(label)
            if (direction is None or direction[1]*direction[3] <= 0 or direction[0]*direction[1] <= 0
                    or 3 not in self.responses[label]['progressChannels']):
                return self.result('hold', 'side_direction_unverified', f)
            slopes[label] = float(direction[0]/direction[1])
        slope = slopes['wrist/down']
        room = _side_room(f, slope)
        shoulder = 'shoulder/down' in self.timings
        withdraw = lateral or room < JITTER
        label = 'wrist/up' if withdraw else 'wrist/down'
        reason = 'clear_before_descent' if withdraw else 'wrist_reentry'
        if shoulder and not withdraw:
            # 손목 하강은 방금 확보한 여유를 되돌릴 수 있다. 시연 방향은
            # 후보 선택에만 쓰고, 실제 가로 이동과 깊이는 정지 후 다시 측정한다.
            label, reason = 'shoulder/down', 'shoulder_reentry'
            direction = self._direction(label)
            if (direction is None or direction[0] > 0 or direction[3] < 0
                    or f['sy'] >= 0 or abs(f['nx']) > self.center_band):
                return self.result('hold', 'shoulder_reentry_unverified', f)
        if ((eligible is not None and label not in eligible)
                or withdraw and self._sweep_clear(f)
                or not withdraw and (f['distalDepth'][1] >= 70
                                     or not _descent_room(f, self.goals, reentry_slope=slope))):
            return self.result('hold', 'side_path_unavailable', f)
        return self._approach_vote(label, reason, f, sideRoomPx=room, directionSlopes=slopes)

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        if self.view_id != LEGACY_SIDE_VIEW or self.calibrated_view != self.view_id:
            return self.result('hold', 'response_model_view_mismatch', f)
        if (close_receipt is not None or compare_goal_set or f.get('nearObservationMode')
                or f.get('sideObservationMode') or not 100 <= f['gap'] <= 150):
            return self.result('hold', 'unsupported_open_approach', f)
        q = normalized(f)
        if not np.isfinite(q).all():
            return self.result('hold', 'outside_demonstrated_visual_extent', f)
        returning = (q < self.bounds[0]).any() or (q > self.bounds[1]).any()
        if returning:
            if not self._return_view(f, q):
                return self.result('hold', 'outside_demonstrated_visual_extent', f)
            if active_action is not None:
                start, label = active_action['startFeatures'], active_action['label']
                if not ((label == 'base/right' and start['nx'] > self.center_band)
                        or (label == 'base/left' and self._return_view(start, normalized(start)))):
                    return self.result('hold', 'visual_motion_context_changed', f)
        if min(f['leftMargin'], f['rightMargin']) < 3 or f['sy'] >= f['height']*.45:
            return self.result('hold', 'approach_clearance_unverified', f)
        if f.get('distalDepthAmbiguous'):
            return self.result('hold', 'lateral_sweep_clearance_unverified', f)
        wrist_mode = self.timings.get('wrist/up', {}).get('clearanceReviewMs')
        depth_step = self.timings.get('shoulder/down', {}).get('depthStep')
        side_mode = wrist_mode or self.timings.get('elbow/up', {}).get('clearanceReviewMs')
        depth_required = _near_depth_required(f) or bool(side_mode and side_window(f))
        if active_action:
            timing = self.timings.get(active_action['label'], {})
            if timing.get('nearReviewMs') or timing.get('clearanceReviewMs'):
                start = active_action['startFeatures']
                depth_required |= _near_depth_required(start) or bool(side_mode and side_window(start))
        servo = self.timings.get('shoulder/down', {}).get('visualServo')
        if ((depth_step or wrist_mode and not servo or depth_required and (
                servo or self.timings.get('elbow/down', {}).get('nearReviewMs')))
                and not _depth_verified(f)):
            return self.result('hold', 'approach_depth_unverified', f)
        matched = None if returning else self._matched(f, q)
        early = self.timings.get('elbow/up', {}).get('preemptiveClearance')
        if active_action is not None:
            if active_action['label'] in self.excluded:
                return self.result('hold', 'interrupted_approach_direction', f)
            if early:
                from learning.preemptive_clearance import UP, motion_verified
                if active_action['label'] != UP or not motion_verified(active_action['startFeatures'], f):
                    return self.result('hold', 'preemptive_motion_unverified', f)
            return self._during(f, active_action, matched)
        if matched:
            return self.result('hold', 'preclose_ready', f, profile=matched['profile'],
                               source=matched['source'], forceVerified=False)
        if self.excluded:
            eligible = [k for k in self.labels if k not in self.excluded and (eligible is None or k in eligible)]
        if early:
            from learning.preemptive_clearance import select
            return select(self, f, eligible)
        if servo:
            return self.select_stopped(f, eligible)
        if depth_step:
            return self._depth_step(f, eligible)
        lateral = abs(f['nx']) > self.center_band
        if wrist_mode and not (lateral and self._sweep_clear(f)):
            return self._wrist_clearance(f, eligible, lateral)
        if not lateral and not returning:
            path = self._side_clearance(f, eligible)
            if path is not None:
                return path
        return self._rank_directions(f, eligible, lateral=lateral, returning=returning)

    def _rank_directions(self, f, eligible, *, lateral, returning):
        """전용 경로에서 보류한 장면은 여기까지 오지 않는다. 정지 상태에서만 후보를 비교한다."""
        retreat = lateral and not self._sweep_clear(f)
        residual = self._residual(f)
        if retreat:
            # 물체와 겹쳐 보이는 상태에서 좌우로 휘두르지 않는다. 먼저 빈 턱을 위로 이격한다.
            residual[:] = 0
            residual[1] = -35-f['sy']
        scores = {}
        menu = ('wrist/up', 'elbow/up') if retreat else LATERAL if lateral else APPROACH
        if returning:
            menu = ('base/left',)
        for label in menu:
            if eligible is not None and label not in eligible:
                continue
            if self.timings.get(label, {}).get('nearReviewMs') and not _descent_room(f, self.goals):
                continue
            direction = self._direction(label)
            if direction is not None:
                scores[label] = float(-f['nx']*direction[2] if label in LATERAL else residual @ direction)
        if not scores or max(scores.values()) <= MIN_DIRECTION_GAIN_PX:
            return self.result('hold', 'no_visual_direction_gain', f, directionScores=scores)
        reason = 'clear_before_centering' if retreat else 'visual_direction_gain'
        if returning:
            reason = 'visual_lateral_return'
        return self._approach_vote(max(scores, key=scores.get), reason, f,
                                   residualPx=residual.tolist(), directionScores=scores)

    def _clearance_start(self, start, retreat, wrist_mode):
        return side_window(start) and (not retreat or wrist_mode)

    def _during(self, f, active, matched):
        """검증한 현재 명령만 유지·정지한다. 후보 순위 계산은 OFF 때만 한다."""
        label, start = active['label'], active['startFeatures']
        lateral = label in LATERAL
        direction = self._direction(label) if label in DIRECTIONS else None
        retreat = (label in ('wrist/up', 'elbow/up') and abs(start['nx']) > self.center_band
                   and not self._sweep_clear(start))
        # 이격 판독이 불명확해졌다고 기존 정지 시점보다 더 오래 상승하지 않는다.
        if retreat and f['sy'] <= -35 and not self._sweep_clear(f) and not _depth_verified(f):
            return self.result('hold', 'lateral_sweep_clearance_unverified', f)
        wrist_mode = self.timings.get('wrist/up', {}).get('clearanceReviewMs')
        shoulder = label == 'shoulder/down' and 'shoulder/down' in self.timings
        if wrist_mode and not lateral and (label not in self.timings or not _wrist_window(f)):
            return self.result('hold', 'wrist_window_unverified', f)
        depth_step = self.timings.get('shoulder/down', {}).get('depthStep')
        if depth_step and (not _wrist_window(f)
                           or self._depth_step(start, None)['action'] != label):
            return self.result('hold', 'shoulder_reentry_unverified', f)
        if shoulder and (not _depth_verified(start) or not depth_step and start['sy'] >= 0
                         or abs(start['nx']) > self.center_band or not _wrist_window(start)):
            return self.result('hold', 'shoulder_reentry_unverified', f)
        reentry = (label == 'wrist/down' and (wrist_mode or self.timings.get('elbow/up', {}).get('clearanceReviewMs'))
                   and side_window(start))
        if (direction is None or not _same_scene(start, f)
                or lateral and not (self._sweep_clear(start) and self._sweep_clear(f))):
            return self.result('hold', 'visual_motion_context_changed', f)
        slope = direction[0]/direction[1] if reentry else None
        movement = feature_vector(f)-feature_vector(start)
        if ((not lateral and (_jaw(f)[1]-_jaw(start)[1])*np.sign(direction[1]) < -JITTER)
                or any(movement[i]*np.sign(direction[i]) < -JITTER
                       for i in self.responses[label]['progressChannels'])):
            return self.result('hold', 'visual_motion_reversed', f)
        remaining = self._residual(f)
        evidence = dict(measuredDeltaPx=movement.tolist(), residualPx=remaining.tolist())
        timing = self.timings.get(label)
        if not retreat and abs(f['nx']) > self.center_band and (f['sy'] >= 0 or reentry) and not matched:
            if (timing and timing.get('clearanceReviewMs')
                    and _withdrawal_brake(start, f, self.center_band, label)):
                return self.result('hold', 'visual_brake', f, motionDecision='planned_stop', **evidence)
            return self.result('hold', 'visual_motion_context_changed', f)
        progressed = observed_progress(start, f, label) if timing else False
        if timing and 'onsetAllowanceMs' in timing and 'observedAfterAckMs' in active:
            elapsed = active['observedAfterAckMs']
            phase = ('progress' if progressed else
                     'starting' if elapsed < timing['onsetAllowanceMs'] else 'no_progress_yet')
            evidence.update(observedAfterAckMs=elapsed, onsetPhase=phase)
        if shoulder:
            wrist = self._direction('wrist/down')
            # 밝기별 기준점 차이를 역행 허용량에 더하지 않는다.
            reversing = all(old-new > JITTER for old, new in zip(start['distalDepth'], f['distalDepth']))
            if (abs(f['nx']) > self.center_band or f['ny'] < start['ny']-JITTER
                    or wrist is None or wrist[0] <= 0 or reversing):
                return self.result('hold', 'shoulder_motion_unverified', f)
            if (matched or progressed or movement[0] > JITTER or _jaw(f)[0]-_jaw(start)[0] > JITTER
                    or abs(f['nx']) > self.center_band - timing.get('centerReservePx', 0)
                    or depth_step and (f['sy'] < 0 or _depth_room(f) < JITTER or max(f['distalDepth']) >= 70)
                    or not _descent_room(f, self.goals, reentry_slope=wrist[0]/wrist[1])):
                return self.result('hold', 'visual_preclose' if matched else 'visual_brake', f,
                                   motionDecision='planned_stop', **evidence)
            return self.result(label, 'visual_continue', f, motionDecision='continue', **evidence)
        room = self.descent_side_room(f, label, start=start)
        if matched:
            reason = 'visual_preclose'
        elif timing and timing.get('clearanceReviewMs') and self._clearance_start(start, retreat, wrist_mode):
            # 상승 중에는 깊이 부족을 하강 신호로 해석하지 않는다.
            if movement[0] > JITTER or _jaw(f)[0]-_jaw(start)[0] > JITTER:
                return self.result('hold', 'visual_motion_reversed', f)
            reason = 'visual_brake' if progressed or side_progress(start, f) else None
            if retreat and self._sweep_clear(f):
                reason = 'visual_brake'
            elif retreat and abs(f['nx']) <= self.center_band:
                # M2 이격 중 경계 안으로 돌아온 한 쌍을 시작 장면과 비교한다.
                # 다른 움직임은 정지 근거로 남기고, 정렬 확정은 OFF 뒤에 한다.
                if abs(start['nx']) - abs(f['nx']) > JITTER:
                    reason = 'visual_alignment'
                elif not alignment_stable(start, f):
                    reason = 'visual_brake'
        elif (timing and timing.get('nearReviewMs') and
              ((self.stop_at_side_window and not side_window(start) and side_window(f)) or
               not _descent_room(f, self.goals, reentry_slope=slope) or
               (room is not None and room <= 0) or
               (start['sy'] >= -start['height']/2 and progressed and movement[3] >= 1))):
            # 정지 후 처음부터 재관측한다. 턱끝·기둥 상대 높이와 집게 영상 변화가 함께 보여야 한다.
            reason = 'visual_brake'
        elif retreat:
            reason = 'visual_alignment' if self._sweep_clear(f) or abs(f['nx']) <= self.center_band else None
        elif lateral:
            reason = 'visual_alignment' if abs(f['nx']) <= self.center_band or f['nx']*start['nx'] <= 0 else None
            if (reason is None and timing and timing.get('visualBrake')
                    and _brake_cue(start, f, label)):
                reason = 'visual_brake'
            # 긴 M5 펄스에서도 기동을 기다리며 정지 시점을 놓치지 않는다.
            # 정렬 띠까지 남은 거리가 절반 이하라면 OFF 뒤 다시 판단한다.
            if (reason is None and progressed and
                    abs(f['nx']) - self.center_band <= .5 * (abs(start['nx']) - self.center_band)):
                reason = 'visual_waypoint'
        elif abs(f['nx']) > self.center_band:
            reason = 'visual_alignment'
        else:
            # 남은 오차의 절반을 재관측 지점으로 삼는다. 관성량이나 통전시간을 외삽하지 않는다.
            initial = float(self._residual(start) @ direction)
            left = float(remaining @ direction)
            # 근접 광학 창이 바뀌면서 잔차만 줄어든 경우를 실제 이동으로 간주하지 않는다.
            require_progress = timing and timing.get('nearReviewMs')
            reason = 'visual_waypoint' if left <= initial*.5 and (not require_progress or progressed) else None
        if reason:
            return self.result('hold', reason, f, motionDecision='planned_stop', **evidence)
        return self.result(label, 'visual_continue', f, motionDecision='continue', **evidence)

"""시연 목표와 정착 후 실제 이동을 이용하는 양안 접근. 길이나 접촉을 추정하지 않는다."""
import numpy as np

from learning.action_execution import finite
from learning.relative_response_policy import feature_vector
from learning.sequence_approach import (
    JITTER, LATERAL, SequenceApproachPolicy, _depth_verified, _descent_room, _jaw, _same_scene,
    alignment_stable, observed_progress, side_progress,
)
from learning.table_grip import MAX_CENTER_OFFSET_PX

DOWN = 'shoulder/down'
UP = 'wrist/up'
FAR = 'elbow/down'


def _near(f, *, withdrawing=False):
    return (_depth_verified(f) and (f['sx'] >= 0 if withdrawing else -6 <= f['sx'] <= 35)
            and -60 <= f['sy'] <= 82
            and max(f['distalDepth']) <= 97 and f['height'] > max(f['distalDepth']) + 4
            and 110 <= f['gap'] <= 145 and abs(f['nx']) <= 8 and f['ny'] <= 44
            and min(f['leftMargin'], f['rightMargin']) >= 12)


def _gain(a, b):
    return min(b['distalDepth']) - max(a['distalDepth'])


def _margin(f):
    return min(f['leftMargin'], f['rightMargin'])


def descent_cost(a, b):
    """측면 기울기와 한 동작 중 소진된 정렬·턱 여유. 이동 거리의 예측값이 아니다."""
    if (not _near(a) or not _near(b) or not observed_progress(a, b, DOWN)
            or _gain(a, b) <= JITTER or b['ny'] < a['ny'] - JITTER
            or b.get('rawNear', b)['ny'] < a.get('rawNear', a)['ny'] - JITTER):
        raise ValueError('unverified_descent_response')
    return (max(0., b['sx']-a['sx'], float(_jaw(b)[0]-_jaw(a)[0])) / _gain(a, b),
            abs(b['nx']-a['nx']), max(0., _margin(a)-_margin(b)))


def fit_limits(rows):
    """한 명령의 전후 두 쌍에서 가장 불리한 조합을 사용한다."""
    costs, sources = [], set()
    for row in rows:
        source = row['source']
        if not source or source in sources:
            raise ValueError('duplicate_descent_response')
        sources.add(source)
        before, after = row['before'], row['after']
        for pair in (before, after):
            if len(pair) != 2 or not alignment_stable(*pair):
                raise ValueError('unstable_descent_response')
        costs.extend(descent_cost(a, b) for a in before for b in after)
    if not costs or not np.isfinite(costs).all():
        raise ValueError('missing_descent_response')
    return tuple(map(max, zip(*costs)))


def reserves(f, limits):
    slope, drift, margin = limits
    remaining = max(0, 70-min(f['distalDepth']))
    return (35-f['sx']-slope*remaining-JITTER, 8-abs(f['nx'])-drift, _margin(f)-12-margin)


def _close_room(f, limits=None):
    """서보 하강에만 적용한다. 중심 편차는 한 단계, 측면은 목표 깊이까지 예약한다."""
    width = f.get('width')
    if not finite(width) or width != f['sideBox'][2]:
        return False
    slope, drift, _ = limits if limits is not None else (0., 0., 0.)
    remaining = max(0, 70-min(f['distalDepth']))
    return (width/2-abs(f['sx'])-slope*remaining > JITTER
            and abs(f['nx'])+drift <= MAX_CENTER_OFFSET_PX)


def updated_limits(prior, pairs, initial):
    """정지 전후의 독립 표본 모두를 비교하고 이번 접근에서 확인한 큰 편차를 보존한다."""
    if not prior:
        return initial
    limits = prior['limits']
    if prior['label'] == DOWN:
        for start in prior['starts']:
            for pair in pairs:
                limits = tuple(map(max, limits, descent_cost(start, pair['features'])))
    return limits


def transition_error(prior, pairs, initial):
    """매번 같은 OFF 근거를 재검증한다. 검사 호출 횟수로 이력을 전진시키지 않는다."""
    label, a = prior['label'], prior['start']
    try:
        limits = updated_limits(prior, pairs, initial)
    except ValueError as exc:
        return str(exc)
    for pair in pairs:
        b = pair['features']
        if label == FAR and b['ny'] < a['ny']-JITTER:
            return 'visual_motion_reversed'
        # 다른 관절로 이격하거나 재진입해도 이번 접근의 큰 편차는 유지한다.
        if pair['action'] == DOWN and (not _near(b) or min(reserves(b, limits)) < 0
                                       or not _close_room(b, limits)):
            return 'observed_drift_exceeds_clearance'
        if label not in (UP, DOWN):
            continue
        if not _near(b, withdrawing=label == UP):
            return 'unverified_near_geometry'
        if label == DOWN and not _close_room(b):
            return 'observed_drift_exceeds_clearance'
        if label == UP:
            if (not side_progress(a, b) or _gain(b, a) <= JITTER or a['ny']-b['ny'] <= JITTER
                    or min(reserves(b, limits)) <= min(reserves(a, limits))):
                return 'wrist_clearance_unverified'
    return None


class VisualServo(SequenceApproachPolicy):
    def __init__(self, artifact, **kwargs):
        super().__init__(artifact, **kwargs)
        if not any(g['profile'] == 'observed_deep' for g in self.goals):
            raise ValueError('deep_goal_required')
        self.descent_limits = fit_limits(artifact.get('descentResponses', []))

    def select_stopped(self, f, eligible):
        menu = self.labels if eligible is None else eligible
        if self._sweep_clear(f):
            # 완전히 이격된 때만 M5. M3로 겹침 구간을 계속 내려가지 않는다.
            if abs(f['nx']) > self.center_band:
                label = 'base/left' if f['nx'] < 0 else 'base/right'
            else:
                label = FAR
            direction = self._direction(label)
            if label in menu and direction is not None and (
                    label in LATERAL or self._residual(f) @ direction > 1):
                return self.result(label, 'visual_direction_gain', f)
            return self.result('hold', 'no_visual_direction_gain', f)
        if not (_near(f) or _near(f, withdrawing=True)) or DOWN not in menu:
            return self.result('hold', 'side_path_unavailable', f)
        room = reserves(f, self.descent_limits)
        label = DOWN if min(room) >= 0 else UP
        d = self._direction(label)
        if (label not in menu or d is None
                or label == DOWN and (d[3] < 0 or max(f['distalDepth']) >= 70
                                      or not _descent_room(f, self.goals))
                or label == UP and (not _near(f, withdrawing=True) or f['sy'] < 0
                                    or d[0] >= 0 or d[3] >= 0
                                    or room[1] < 0 and f['nx']*d[2] >= 0)):
            return self.result('hold', 'side_path_unavailable', f)
        # 기존 하강 후보만 거부한다. 닫기 여유 미달을 새 상승 근거로 쓰지 않는다.
        if label == DOWN and not _close_room(f, self.descent_limits):
            return self.result('hold', 'descent_close_clearance_unverified', f)
        return self.result(label, 'shoulder_reentry' if label == DOWN else 'clear_before_descent',
                           f, reservesPx=list(room))

    def _during(self, f, active, matched):
        label, a = active['label'], active['startFeatures']
        if label in LATERAL:
            return super()._during(f, active, matched)
        limits = active.get('descentLimits')
        if (not isinstance(limits, (tuple, list)) or len(limits) != 3
                or not all(type(v) in (int, float) and np.isfinite(v) and v >= low
                           for v, low in zip(limits, self.descent_limits))):
            return self.result('hold', 'descent_limits_unverified', f)
        if (label not in (FAR, UP, DOWN) or not _same_scene(a, f)
                or label == FAR and not self._sweep_clear(a)
                or label == UP and (not _near(a, withdrawing=True) or min(reserves(a, self.descent_limits)) >= 0)
                or label == DOWN and (not _near(a) or min(reserves(a, limits)) < 0
                                      or not _close_room(a, limits))):
            return self.result('hold', 'visual_motion_context_changed', f)
        sign = -1 if label == UP else 1
        delta = feature_vector(f)-feature_vector(a)
        if (min(sign*delta[1], sign*delta[3], sign*(_jaw(f)[1]-_jaw(a)[1])) < -JITTER
                or label == UP and max(delta[0], _jaw(f)[0]-_jaw(a)[0]) > JITTER):
            return self.result('hold', 'visual_motion_reversed', f)
        if label != FAR:
            if not _near(f, withdrawing=label == UP) or all(
                    sign*(x-y) < -JITTER for x, y in zip(f['distalDepth'], a['distalDepth'])):
                return self.result('hold', 'unverified_near_geometry', f)
        elif not self._sweep_clear(f) and not _near(f):
            return self.result('hold', 'approach_clearance_unverified', f)
        brake = observed_progress(a, f, label)
        if label == FAR:
            brake = brake or not self._sweep_clear(f) or abs(f['nx']) > self.center_band
        elif label == DOWN:
            if not _close_room(f):
                return self.result('hold', 'descent_close_clearance_unverified', f)
            brake = (brake or max(delta[0], _jaw(f)[0]-_jaw(a)[0]) > JITTER
                     or min(reserves(f, limits)) < 0 or not _close_room(f, limits)
                     or max(f['distalDepth']) >= 70)
        else:
            brake = brake or side_progress(a, f) or self._sweep_clear(f)
        if matched or brake:
            return self.result('hold', 'visual_preclose' if matched else 'visual_brake',
                               f, motionDecision='planned_stop', measuredDeltaPx=delta.tolist())
        return self.result(label, 'visual_continue', f, motionDecision='continue', measuredDeltaPx=delta.tolist())

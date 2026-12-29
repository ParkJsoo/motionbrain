"""열린 빈 집게의 양안 목표와 저장된 시연 방향 비교. 실행기·제어 명령과 분리한다."""
from itertools import pairwise, product

import numpy as np

from learning.instruction_guard import UP, instruction_hold
from learning.relative_response_policy import COORDS, feature_vector
from learning.sequence_approach import JITTER, SequenceApproachPolicy, _same_scene, observed_progress, stable_pair
from learning.table_grip import centered


def _vector(values):
    if (len(values) != len(COORDS) or any(type(v) not in (int, float) for v in values)
            or not np.isfinite(values).all()):
        raise ValueError('invalid_pose_vector')
    return np.array(values, dtype=float)


def register(samples):
    """같은 정지 구간의 중앙값. 포즈 좌표는 기둥과 턱의 상대 픽셀이다."""
    if len(samples) < 2:
        raise ValueError('insufficient_goal_pairs')
    vectors = []
    for row in samples:
        f = row['features']
        if not (row['recordedAction'] == 'elbow/down' and f['sideTracking'] == 'paired_markers'
                and f['bothVisible'] and centered(f) and min(f['leftMargin'], f['rightMargin']) >= 3
                and 100 <= f['gap'] <= 150 and SequenceApproachPolicy._sweep_clear(f)):
            raise ValueError('unverified_goal_geometry')
        vectors.append(_vector([f[k] for k in COORDS]))
    if (not all(stable_pair(a, b, check_depth=True) for a, b in pairwise(samples))
            or np.max(np.ptp(vectors, axis=0)) > JITTER):
        raise ValueError('unstable_goal')
    return np.median(vectors, axis=0).tolist()


def gains(goal, start, end):
    """양수는 목표 절대 오차 감소. 카메라 간 픽셀을 더하거나 실거리로 바꾸지 않는다."""
    g = _vector(goal)
    return (np.abs(g - _vector(start)) - np.abs(g - _vector(end))).tolist()


def improves(change):
    # 두 세로 채널은 흔들림보다 크게 개선되고 좌우와 벌어짐도 허용 폭 내에 있어야 한다.
    sx, sy, nx, ny, gap = _vector(change)
    return bool(sy > JITTER and ny > JITTER and min(sx, nx, gap) >= -JITTER)


def _direction(response):
    delta = _vector(response['delta'])
    if delta[1] >= 0 or not {1, 3}.issubset(response['progressChannels']):
        raise ValueError('unverified_return_direction')
    return delta


def compare(goal, f, responses, instruction, menu):
    """시연 하나의 방향만 본다. 실물 한 번의 이동량·도착·접촉 여유는 예측하지 않는다."""
    result = dict(controlEligible=False, trainingEligible=False, directionCandidate=None, directions={})
    conflict = instruction_hold(instruction, menu, offline_return=True)
    if conflict:
        return dict(result, reason=conflict)
    if len(set(menu)) != len(menu):
        raise ValueError('duplicate_direction')
    point = [f[k] for k in COORDS]
    residual = _vector(goal) - _vector(point)
    result['remainingPx'] = residual.tolist()
    if not (f['sideTracking'] == 'paired_markers' and f['bothVisible'] and 100 <= f['gap'] <= 150
            and min(f['leftMargin'], f['rightMargin']) >= 3):
        return dict(result, reason='unverified_open_view')
    if np.max(np.abs(residual)) <= JITTER:
        matched = centered(f) and SequenceApproachPolicy._sweep_clear(f)
        return dict(result, reason='reference_match' if matched else 'unverified_goal_geometry')
    winners = []
    for label in menu:
        delta = _direction(responses[label])
        change = gains(goal, point, (point + delta).tolist())
        ok = improves(change)
        result['directions'][label] = dict(demoDeltaPx=delta.tolist(), errorReductionPx=change, improves=ok)
        if ok:
            winners.append(label)
    if len(winners) == 1:
        return dict(result, reason='single_demonstration_direction', directionCandidate=winners[0])
    return dict(result, reason='ambiguous_directions' if winners else 'no_two_view_gain')


def audit_transition(goal, label, responses, before, after):
    """별도로 원장 검증을 끝낸 상승 한 건. 실행된 방향에 대해서만 전후 2×2 조합을 채점한다."""
    if (label not in UP or len(before) != 2 or len(after) != 2
            or not all(stable_pair(*group, check_depth=True) for group in (before, after))):
        raise ValueError('invalid_return_transition')
    delta = _direction(responses[label])
    predictions = []
    for row in before:
        point = feature_vector(row['features'])
        predictions.append(improves(gains(goal, point.tolist(), (point+delta).tolist())))
    actual = []
    for b, a in product(before, after):
        start, end = b['features'], a['features']
        if not _same_scene(start, end):
            raise ValueError('return_scene_changed')
        change = gains(goal, feature_vector(start).tolist(), feature_vector(end).tolist())
        actual.append(observed_progress(start, end, label) and improves(change))
    return dict(label=label, predicted=predictions, observed=actual,
                agreement=(predictions[0] == actual[0] if len(set(predictions)) == len(set(actual)) == 1 else None))

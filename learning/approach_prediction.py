"""정지한 양안 관측과 예정 명령으로 정착 뒤 상대 좌표 변화만 추정한다.

입력은 원본·원장·종료·정착이 별도로 검증된 전이 목록이다. 각 행의 trajectory는
독립 배치/궤적, context는 카메라·자세·속도·제동 조건의 고정 식별자다. command는
예정된 여섯 필드, before/after는 각각 정지 판독 두 개, dispatchAt/offAt은 호스트의
제출 하한과 출력 차단 상한(초)이다. 실제 출력과 종료 관측은 예측 입력이 아니다.
추정 범위는 실측과 궤적 제외 오차의 요약일 뿐 안전 여유나 구동 허가가 아니다.
"""
from collections import Counter, defaultdict
from copy import deepcopy
from dataclasses import dataclass
import re

import numpy as np

from learning.action_execution import FIELDS, canonical_request, finite
from learning.dual_view_policy import ACTIONS, settled_after_off, usable


AXES = ('sx', 'sy', 'nx', 'ny')
_STATE = (*AXES, 'gap', 'width', 'height', 'objectWidth', 'objectHeight')
_CLOCKS = ('extClock', 'nearClock')
_COMMAND = sorted(FIELDS - {'commandId', 'bootId'})
_MAX_GROUP = 256  # 비교 계산량을 제한한다. 넘친 자료를 임의로 버려 결과를 만들지 않는다.


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


def _id(value):
    _require(isinstance(value, str) and value.strip() == value and value, 'prediction_identity_required')
    return value


def _key(context, command):
    _require(isinstance(command, dict) and set(command) == set(_COMMAND), 'exact_planned_command_required')
    checked = canonical_request(dict(command, commandId='prediction', bootId='0'*32))
    _require(checked['motor'] != 1, 'approach_command_required')
    return _id(context), tuple(checked[k] for k in _COMMAND)


def _px(values):
    return dict(zip(AXES, map(float, values)))


def _state(features):
    box = features['sideBox']
    vector = [features[k] for k in _STATE]
    _require(isinstance(box, (list, tuple)) and len(box) == 4
             and all(finite(n) and abs(n) <= 65536 for n in [*vector, *box])
             and min(vector[4:]) > 0 and list(box[2:]) == vector[5:7]
             and not features.get('distalDepthAmbiguous'), 'invalid_prediction_geometry')
    mode = tuple(features.get(k) for k in ('sideTracking', 'sideObservationMode', 'nearObservationMode'))
    _id(mode[0])
    _require(all(v is None or isinstance(v, str) for v in mode), 'invalid_observation_mode')
    depth = features.get('distalDepth')
    if depth is not None:
        _require(isinstance(depth, (list, tuple)) and len(depth) == 3 and all(map(finite, depth)),
                 'invalid_prediction_depth')
        vector.extend(depth)
    return (*mode, depth is not None), [*vector, *box[:2]]


def _window(votes, *, query=False):
    from learning.close_gate import stationary
    from learning.sequence_approach import JITTER, stable_pair

    _require(isinstance(votes, (list, tuple)) and len(votes) in ((1, 2) if query else (2,)),
             'prediction_window_required')
    timed = not query or any(any(k in v for k in (*_CLOCKS, 'frameId', 'nearFrameId',
                                                  'decidedAt', 'candidateVerifiedOffAt')) for v in votes)
    ids, sessions, values = set(), set(), []
    for i, vote in enumerate(votes):
        _require(stationary(vote), 'stationary_prediction_required')
        f = vote['features'] if timed else vote.get('features', vote)
        mode, vector = _state(f)
        if i:
            _require(mode == first_mode and stable_pair(dict(features=first), dict(features=f))
                     and np.max(np.abs(np.subtract(vector, values[0]))) <= JITTER,
                     'unstable_prediction_window')
        else:
            first_mode, first = mode, f
        values.append(vector)
        if not timed:
            continue
        frame, near = _id(vote['frameId']), _id(vote['nearFrameId'])
        _require(frame != near and ids.isdisjoint((frame, near)), 'duplicate_prediction_frame')
        ids.update((frame, near))
        session, _, number = frame.rpartition(':')
        if re.fullmatch('[0-9a-f]{32}', session) and number.isdecimal():
            sessions.add(session)
        boundary = vote['candidateVerifiedOffAt']
        _require(boundary == votes[0]['candidateVerifiedOffAt']
                 and usable(vote, boundary, vote['decidedAt'], .69, .69)
                 and usable(vote, boundary, votes[-1]['decidedAt'], .69, .69)
                 and (not i or votes[0]['decidedAt'] < vote['decidedAt'] and all(
                     votes[0][k]['sourceLatest'] < vote[k]['sourceEarliest'] for k in _CLOCKS)),
                 'invalid_prediction_clock')
    _require(len(sessions) <= 1, 'mixed_prediction_session')
    return first_mode, np.array(values, dtype=float), ids, sessions


@dataclass(frozen=True, eq=False)
class _Sample:
    trajectory: str
    start: np.ndarray
    delta: np.ndarray
    low: np.ndarray
    high: np.ndarray


def _sample(row):
    command, before, after = row['command'], row['before'], row['after']
    key = _key(row['context'], command)
    mode, starts, ids, sessions = _window(before)
    end_mode, ends, post_ids, post_sessions = _window(after)
    _require(mode[:3] == end_mode[:3] and sessions == post_sessions, 'prediction_view_changed')
    _require(ids.isdisjoint(post_ids), 'duplicate_prediction_frame')
    dispatch, off = row['dispatchAt'], row['offAt']
    _require(finite(dispatch) and finite(off) and before[-1]['decidedAt'] <= dispatch < off
             and after[0]['candidateVerifiedOffAt'] >= settled_after_off(off, command['motor']),
             'noncausal_prediction_transition')
    for v in before:
        if 'action' in v:
            motor, sign = ACTIONS.get(v['action'], (None, None))
            _require(motor == command['motor'] and (motor == 4 or sign * command['pwm'] > 0)
                     and v.get('modelAction', v['action']) == v['action'], 'prediction_action_mismatch')
    _require(before[0].get('action') == before[1].get('action'), 'prediction_action_mismatch')
    # 네 가지 전후 조합 모두 보존한다. 유리한 한 쌍만 택하지 않는다.
    changes = (ends[:, None, :4] - starts[None, :, :4]).reshape(-1, 4)
    sample = _Sample(_id(row['trajectory']), starts.mean(axis=0), changes.mean(axis=0),
                     changes.min(axis=0), changes.max(axis=0))
    return (*key, mode), sample, ids | post_ids, sessions


def _estimate(samples, state):
    """궤적별 최근접 한 표만 사용하고 측정한 시작점의 볼록 결합 밖은 거부한다."""
    from learning.sequence_approach import JITTER

    nearby = []
    for rows in samples.values():
        distances = np.max(np.abs(np.stack([r.start for r in rows]) - state), axis=1)
        best = distances.min()
        if best <= 2 * JITTER:
            tied = [r for r, d in zip(rows, distances) if d == best]
            nearby.append(tied)
    support = len(nearby)
    if support < 2:
        return support, 'insufficient_support', None
    all_near = [r for group in nearby for r in group]
    offsets = np.stack([r.start for r in all_near]) - state
    matrix = np.vstack((offsets.T, np.ones(len(offsets))))
    target = np.zeros(len(matrix))
    target[-1] = 1.
    # 음수 가중치가 필요한 경우 보수적으로 보류한다.
    weights = np.linalg.lstsq(matrix, target, rcond=None)[0]
    if weights.min() < -1e-10 or np.max(np.abs(matrix @ weights - target)) > 1e-9:
        return support, 'outside_observed_support', None
    low = np.min([r.low for r in all_near], axis=0)
    high = np.max([r.high for r in all_near], axis=0)
    estimate = np.median([np.mean([r.delta for r in group], axis=0) for group in nearby], axis=0)
    return support, None, (estimate, low, high, nearby)


def _baseline(samples):
    return np.median([np.median([r.delta for r in rows], axis=0) for rows in samples.values()], axis=0)


def _validate(samples, command_group):
    """한 궤적 전체를 빼고, 비교 가능한 같은 행에서 세 방법의 오차를 계산한다."""
    errors, rejected, residuals = [], Counter(), []
    scored = set()
    for trajectory, held in samples.items():
        train = {k: rows for k, rows in samples.items() if k != trajectory}
        fold = []
        baseline = None
        for row in held:
            _, reason, result = _estimate(train, row.start)
            if reason:
                rejected[reason] += 1
                continue
            if baseline is None:
                # 촬영 모드·말단 검출 유무도 명령 단독 기준에는 입력하지 않는다.
                baseline = _baseline({k: rows for k, rows in command_group.items() if k != trajectory})
            predicted = result[0]
            residuals.append(np.abs(predicted - row.delta))
            fold.append(np.abs(np.array([predicted, baseline, np.zeros(4)]) - row.delta))
            scored.add(row)
        if fold:
            errors.append(np.mean(fold, axis=0))
    model, command, still = (np.mean(errors, axis=(0, 2)).tolist() if errors else [None]*3)
    report = dict(evaluated=len(residuals), trajectories=len(errors), rejected=dict(rejected),
                  modelMaePx=model, commandOnlyMaePx=command, noChangeMaePx=still,
                  improved=len(errors) >= 2 and model < min(command, still),
                  maxErrorPx=_px(np.max(residuals, axis=0)) if residuals else None)
    return report, scored


class ApproachPredictor:
    """불변 전이를 메모리에 보관하고 검증 결과를 초기화 때 한 번만 계산한다."""

    def __init__(self, rows):
        self._frames, self._trajectories, self._groups = set(), set(), {}
        sessions, periods = {}, defaultdict(list)
        groups = defaultdict(lambda: defaultdict(list))
        commands = defaultdict(lambda: defaultdict(list))
        for row in rows:
            key, sample, ids, origins = _sample(row)
            _require(self._frames.isdisjoint(ids), 'duplicate_prediction_frame')
            for origin in origins:
                _require(sessions.setdefault(origin, sample.trajectory) == sample.trajectory,
                         'prediction_session_split')
            self._frames.update(ids)
            self._trajectories.add(sample.trajectory)
            groups[key][sample.trajectory].append(sample)
            commands[key[:2]][sample.trajectory].append(sample)
            periods[sample.trajectory].append((row['dispatchAt'], row['after'][-1]['decidedAt']))
        self._sessions = set(sessions)
        for times in periods.values():
            times.sort()
            _require(all(a[1] < b[0] for a, b in zip(times, times[1:])), 'overlapping_prediction_transitions')
        for key, group in groups.items():
            command_group = commands[key[:2]]
            count = sum(map(len, command_group.values()))
            _require(count <= _MAX_GROUP, 'prediction_group_too_large')
            validation, scored = _validate(group, command_group)
            self._groups[key] = group, _baseline(command_group), validation, scored

    def evaluate(self):
        groups = []
        for (context, command, mode), (samples, _, validation, _) in self._groups.items():
            groups.append(dict(context=context, command=dict(zip(_COMMAND, command)), mode=list(mode),
                               rows=sum(map(len, samples.values())), **deepcopy(validation)))
        return dict(groups=groups, controlEligible=False)

    def predict(self, before, command, *, trajectory, context):
        """실시간에는 실행기가 시계·신선도를 확인한 특징 한 쌍도 받는다."""
        out = dict(status='hold', reason='unseen_command_or_context', support=0, validatedSupport=0, deltaPx=None,
                   lowerPx=None, upperPx=None, commandOnlyPx=None, noChangePx=_px(np.zeros(4)),
                   validation=None, controlEligible=False)
        try:
            key = _key(context, command)
            mode, starts, ids, sessions = _window(before, query=True)
            if (_id(trajectory) in self._trajectories or trajectory in self._sessions
                    or ids & self._frames or sessions & self._sessions):
                return dict(out, reason='prediction_overlap')
            entry = self._groups.get((*key, mode))
            if entry is None:
                return out
            samples, baseline, validation, scored = entry
            out.update(validation=deepcopy(validation), commandOnlyPx=_px(baseline))
            support, reason, result = _estimate(samples, starts.mean(axis=0))
            out['support'] = support
            if reason:
                return dict(out, reason=reason)
            if not validation['improved']:
                return dict(out, reason='no_validated_improvement')
            estimate, low, high, nearby = result
            out['validatedSupport'] = sum(all(r in scored for r in group) for group in nearby)
            # 중앙값과 범위에 들어가는 동거리 표본도 모두 궤적 제외 검증을 거쳐야 한다.
            if out['validatedSupport'] != support:
                return dict(out, reason='unvalidated_local_support')
            error = np.array([validation['maxErrorPx'][k] for k in AXES])
            lower, upper = low - error, high + error
            out.update(lowerPx=_px(lower), upperPx=_px(upper))
            from learning.sequence_approach import JITTER
            axis = 2 if command['motor'] == 5 else 1
            if (np.any((lower < -JITTER) & (upper > JITTER))
                    or lower[axis] <= JITTER and upper[axis] >= -JITTER):
                return dict(out, reason='uncertain_movement')
            return dict(out, status='predicted', reason='validated_support', deltaPx=_px(estimate))
        except (KeyError, AttributeError, TypeError, ValueError, IndexError, np.linalg.LinAlgError):
            return dict(out, reason='invalid_prediction_input')

"""두 영상의 상대 좌표와 명령 이력으로 다음 이동량을 추정한다. 오프라인 비교 전용."""
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np


SCHEMA = 'motionbrain.approach_dynamics.offline.v1'
AXES = ('sx', 'sy', 'nx', 'ny')
FLOORS = np.array([.04, .03, .015, .015, .5])
METHODS = ('stationary', 'command', 'history', 'normalized', 'images', 'imagesHistory', 'anchored')


def _key(command):
    if set(command) != {'joint', 'direction', 'percent', 'durationMs'}:
        raise ValueError('expected exact manual command')
    j, d, p, t = (command[k] for k in ('joint', 'direction', 'percent', 'durationMs'))
    if (j not in ('elbow', 'wrist') or d not in ('up', 'down')
            or type(p) is not int or not 0 < p <= 100 or type(t) is not int or t <= 0):
        raise ValueError('invalid command')
    return f'{j}/{d}/{p}/{t}'


def _vector(values, n):
    if (not isinstance(values, list) or len(values) != n
            or any(type(v) not in (float, int) or not math.isfinite(v) for v in values)):
        raise ValueError('invalid measurement')
    return np.array(values, dtype=float)


def _state(view):
    _, _, w, h = _vector(view['box'], 4)
    gap, = _vector([view['gap']], 1)
    if min(w, h, gap) <= 0:
        raise ValueError('invalid scale')
    return _vector(view['state'], 4), np.array([w, h, gap, gap])


def _input(view, command, previous):
    pos, scale = _state(view)
    sign = 0
    if previous is not None:
        _key(previous)
        if any(previous[k] != command[k] for k in ('joint', 'percent', 'durationMs')):
            raise ValueError('incompatible predecessor')
        sign = 1 if previous['direction'] == command['direction'] else -1
    return np.r_[pos / scale, sign]


def _split(rows, events):
    """시간순 원장 색인과 좌표를 결합하고 평가 궤적 전체를 격리한다."""
    if (len(rows) != len(events) or any(type(e['id']) is not int for e in events)
            or {e['id'] for e in events} != set(range(len(rows)))):
        raise ValueError('incomplete event index')
    if any(type(e['chain']) is not int or (e['previous'] is not None and type(e['previous']) is not int)
           for e in events):
        raise ValueError('invalid event link')
    evaluation = {e['chain'] for e in events if e['role'] == 'evaluation'}
    seen = set()
    groups = defaultdict(lambda: {'training': [], 'evaluation': []})
    counts = dict(conditioning=0, purged=0, training=0, evaluation=0)
    last = None
    for e in events:
        i, role = e['id'], e['role']
        r = rows[i]
        if (role not in ('training', 'conditioning', 'evaluation')
                or (r['run'], r['originalRole']) != (e['run'], role)
                or not re.fullmatch('[0-9a-f]{64}', r['sourceHash'])):
            raise ValueError('inconsistent evidence')
        for field, value in [('source', r['sourceHash']), ('session', r['session'])] + [
                (k, r[t][k]) for t in ('before', 'after') for k in ('frame', 'near')]:
            if not isinstance(value, str) or not value or (field, value) in seen:
                raise ValueError('missing or repeated evidence')
            seen.add((field, value))
        start = _vector(e['before'], 2)
        end = _vector(e['after'], 2)
        dispatch, off = _vector([e['dispatch'], e['off']], 2)
        if not ((last is None or max(last['after']) < min(start))
                and max(start) < dispatch < off < min(end)):
            raise ValueError('noncausal observation')
        previous = None
        # 동일한 수집 묶음 안에서도 중간에 복귀 동작이 있으면 직전 명령을 사용하지 않는다.
        linked = last is not None and last['chain'] == e['chain'] and last['run'] == e['run']
        if not linked and e['chain'] != i:
            raise ValueError('invalid root')
        if e['previous'] is not None:
            if not linked or e['previous'] != last['id'] or dispatch - last['off'] >= 30:
                raise ValueError('broken chain')
            previous = rows[last['id']]['command']
        last = e
        key = _key(r['command'])
        if role == 'training' and e['chain'] in evaluation:
            role = 'purged'
        counts[role] += 1
        if role in ('training', 'evaluation'):
            if any(record.get(role+'Eligible', True) is not True for record in (r, e)):
                raise ValueError('ineligible evidence')
            group = groups[key]
            if role == 'training' and group['evaluation']:
                raise ValueError('future training data for command')
            group[role].append((r, previous, e['chain']))
    if not counts['evaluation']:
        raise ValueError('missing evaluation')
    return groups, counts


def _ridge(x, y, floor):
    center, target = x.mean(axis=0), y.mean(axis=0)
    spread = np.maximum(x.std(axis=0), floor)
    z = (x-center) / spread
    weights = np.linalg.solve(z.T @ z + 4*np.eye(x.shape[1]), z.T @ (y-target))
    return dict(center=center.tolist(), spread=spread.tolist(), target=target.tolist(),
                weights=weights.tolist())


def _sufficient(samples):
    return len(samples) >= 3 and len({chain for _, _, chain in samples}) >= 2


def _fit(samples):
    if not _sufficient(samples):
        raise ValueError('insufficient independent training data')
    x = np.array([_input(r['before'], r['command'], p) for r, p, _ in samples])
    deltas, normalized = [], []
    for r, _, _ in samples:
        a, sa = _state(r['before'])
        b, sb = _state(r['after'])
        deltas.append(b-a)
        normalized.append(b/sb - a/sa)
    y = np.array(deltas)
    return dict(n=len(samples), command=y.mean(axis=0).tolist(),
                history=_ridge(x[:, 4:], y, FLOORS[4:]),
                normalized=_ridge(x[:, :4], np.array(normalized), FLOORS[:4]),
                images=_ridge(x[:, :4], y, FLOORS[:4]),
                imagesHistory=_ridge(x, y, FLOORS))


def _estimate(fit, x):
    return fit['target'] + ((x-fit['center'])/fit['spread']) @ fit['weights']


def _anchor(mean, prediction, direction):
    # 평균 주 이동량(sy)을 고정하고, 영상과 이력으로 평균 경로에서 벗어난 잔차를 예측한다.
    # 주 이동이 흔들림 이내거나 반대 방향이면 작은 수로 나누지 않는다.
    if mean[1] * (1 if direction == 'down' else -1) <= 2:
        return mean.copy()
    return prediction + mean * ((mean[1]-prediction[1])/mean[1])


def predict(model, profile, before, command, previous=None):
    """입력은 실행 전 정보로 한정한다. 비교용 추정치는 지지 범위 밖에서도 채점한다."""
    if (model['schema'] != SCHEMA or model['controlEligible'] is not False
            or profile != model['profile']):
        raise ValueError('incompatible model')
    fit = model['commands'].get(_key(command))
    if not fit:
        raise ValueError('unseen command')
    x = _input(before, command, previous)
    _, scale = _state(before)
    mean = np.array(fit['command'])
    combined = _estimate(fit['imagesHistory'], x)
    return dict(stationary=np.zeros(4), command=mean,
                history=_estimate(fit['history'], x[4:]),
                normalized=_estimate(fit['normalized'], x[:4])*scale,
                images=_estimate(fit['images'], x[:4]),
                imagesHistory=combined, anchored=_anchor(mean, combined, command['direction']))


def _scores(errors):
    scores = {}
    for method in METHODS:
        delta = np.array([e[method] for e in errors])
        distance = np.linalg.norm(delta.reshape(-1, 2, 2), axis=2)
        scores[method] = dict(meanViewPx=float(distance.mean()), sidePx=float(distance[:, 0].mean()),
                              nearPx=float(distance[:, 1].mean()),
                              maePx=dict(zip(AXES, np.abs(delta).mean(axis=0).tolist())))
    return dict(n=len(errors), methods=scores)


def _errors(model, samples):
    for row, previous, _ in samples:
        outputs = predict(model, model['profile'], row['before'], row['command'], previous)
        actual = _state(row['after'])[0] - _state(row['before'])[0]
        yield {m: outputs[m]-actual for m in METHODS}


def experiment(data, history):
    """검증한 관측 파일의 순서와 수집 조건을 원장 색인에 고정한다."""
    manifest = json.loads(history)
    digest = hashlib.sha256(data).hexdigest()
    if digest != manifest.get('observationsSha256'):
        raise ValueError('observation digest mismatch')
    if manifest.get('trainingEligible', True) is not True or manifest.get('evaluationEligible', True) is not True:
        raise ValueError('ineligible evidence')
    profile = manifest['profile']
    if not isinstance(profile, str) or not profile.strip():
        raise ValueError('collection profile required')
    groups, counts = _split(json.loads(data), manifest['events'])
    model = dict(schema=SCHEMA, profile=profile, controlEligible=False,
                 commands={k: _fit(g['training']) for k, g in groups.items()})
    all_errors, by_command, cross = [], {}, []
    for key, group in groups.items():
        train = group['training']
        for chain in sorted({t[2] for t in train}):
            rest = [t for t in train if t[2] != chain]
            if _sufficient(rest):
                fold = dict(model, commands={key: _fit(rest)})
                cross.extend(_errors(fold, [t for t in train if t[2] == chain]))
        errors = list(_errors(model, group['evaluation']))
        if errors:
            by_command[key] = _scores(errors)
            all_errors.extend(errors)
    return dict(model=model, split=counts, overall=_scores(all_errors), byCommand=by_command,
                sha256=dict(observations=digest, history=hashlib.sha256(history).hexdigest()),
                leaveTrainingChainOut=_scores(cross) if cross else None)


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('observations', type=Path)
    parser.add_argument('history', type=Path, help='profile, observationsSha256, events가 있는 검증 색인')
    args = parser.parse_args()
    result = experiment(args.observations.read_bytes(), args.history.read_bytes())
    print(json.dumps(result, allow_nan=False))

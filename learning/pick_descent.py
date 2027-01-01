"""현재 정지 장면에서 M2 양방향과 M3 하강을 비교하는 가상 전용 접근 정책."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np

from learning.pick_transfer import (BINS, CHECK, COUNT, HOLD, LIFT_WRIST, LOWER, OFFSETS,
                                    SERVO_MAX, SERVO_MIN, Scene, Projection, contact_oracle,
                                    decide as _nearest, observe, transition)
from learning.sequence_approach import _depth_verified, _descent_room, _near_depth_required

LOWER_WRIST = 4
MOVES = (LOWER, LIFT_WRIST, LOWER_WRIST)
LABELS = ('hold', 'elbow/down', 'wrist/up', 'check', 'wrist/down')
HORIZON = 3
DEEP = ({'profile': 'observed_deep'},)


def entry(scene, obs):
    """가상 깊이 한 값으로 V2 근접 범위와 깊은 접근의 하강 여유를 따로 평가한다."""
    x0, _, gap, left, right, _ = scene.near
    valid, down = np.zeros((2, len(obs)), dtype=bool)
    for i, (sx, sy, nx, ny, depth, _) in enumerate(obs):
        # 투영에는 밝기별 차이가 없다. 세 실측값의 일치 여부는 별도 영상 검사다.
        f = dict(sx=sx, sy=sy, ny=ny, distalDepth=(depth,)*3, height=scene.box[3],
                 gap=gap, leftMargin=left+nx-x0, rightMargin=right-nx+x0)
        valid[i] = not _near_depth_required(f) or _depth_verified(f)
        down[i] = valid[i] and _descent_room(f, DEEP)
    return valid, down


def _guard(action, scene, obs):
    valid, down = entry(scene, obs)
    action[~valid | (~down & np.isin(action, (LOWER, LOWER_WRIST)))] = HOLD
    return action


def decide(policy, obs, *, scene):
    """구간 투표 결과를 반올림 전 출발 좌표로 다시 검사한다."""
    return _guard(_nearest(policy, obs), scene, obs)


class Descent(Projection):
    """각 축의 투영각과 집게 카메라의 이동량을 분리해 방향 전환 뒤에도 보존한다."""

    def __init__(self, scene, samples, seed, band):
        if not SERVO_MIN <= scene.shoulder <= SERVO_MAX or not 1 <= band <= 8:
            raise ValueError('invalid_descent_limits')
        super().__init__(scene, 0., seed, COUNT)
        self.band = band
        self.steps = np.zeros((len(LABELS), COUNT, 6))
        for action in MOVES:
            data = np.asarray(samples[LABELS[action]], float)
            sign = 1 if action == LIFT_WRIST else -1
            if (data.ndim != 2 or data.shape[1] != 3 or not len(data)
                    or not np.isfinite(data).all() or np.any(data[:, 0]*sign <= .4)
                    or np.any(data[:, 0]*sign > 5)):
                raise ValueError('invalid_descent_sample')
            rng = np.random.default_rng([seed, 51, action])
            draw = data[rng.integers(len(data), size=COUNT)]
            self.steps[action, :, 2 if action == LOWER else 3] = draw[:, 0]
            self.steps[action, :, 4:] = draw[:, 1:]

    def project(self, path):
        sx, sy, _, _, depth = super().project(path[..., :4])
        nx, ny = self.scene.near[:2]
        return sx, sy, nx+path[..., 4], ny+path[..., 5], depth

    def state(self, q):
        obs, bad, miss = observe(self, q)
        return obs, bad | (np.abs(obs[:, 2]) > self.band), miss == 0


def progress(p, before, after, action):
    return np.where(action == LOWER_WRIST, after[:, 1]-before[:, 1] > 2,
                    transition(p, before, after, action))


def accepted(query, start, end, closing=False):
    results = query(0., tuple(start[:4]), tuple(end[:4]), closing)
    return results == ('close_bilateral' if closing else 'optical_hold',)*len(OFFSETS)


def train(p, query):
    """각 모의 반응별 최단 경로를 역산한다. 같은 비용의 행동은 표를 나눠 갖는다."""
    observations, votes = [], []
    states = {}
    for total in reversed(range(HORIZON+1)):
        for elbow in range(total+1):
            for up in range(total-elbow+1):
                counts = (elbow, up, total-elbow-up)
                q = sum(n*p.steps[a] for n, a in zip(counts, MOVES))
                obs, bad, ready = p.state(q)
                valid, down = entry(p.scene, obs)
                bad |= ~valid
                costs = np.full((COUNT, len(LABELS)), np.inf)
                for i in np.flatnonzero(ready & ~bad):
                    if accepted(query, q[i], q[i], True):
                        costs[i, CHECK] = 0.
                if total < HORIZON:
                    for action in MOVES:
                        child = tuple(n+int(a == action) for n, a in zip(counts, MOVES))
                        end, after, value = states[child]
                        use = ~bad & ~ready & np.isfinite(value) & progress(p, obs, after, action)
                        if action in (LOWER, LOWER_WRIST):
                            use &= down
                        for i in np.flatnonzero(use):
                            if accepted(query, q[i], end[i]):
                                costs[i, action] = 1+value[i]
                value = costs.min(1)
                states[counts] = q, obs, value
                best = (costs == value[:, None]) & np.isfinite(costs)
                best[:, HOLD] = ~np.isfinite(value)
                observations.append(obs[~bad])
                votes.append((best*(6//best.sum(1))[:, None])[~bad])
    bins = np.rint(np.concatenate(observations)/BINS).astype(int)
    if not len(bins):
        raise ValueError('no_centered_training_states')
    keys, ids = np.unique(bins, axis=0, return_inverse=True)
    counts = np.zeros((len(keys), len(LABELS)), dtype=int)
    np.add.at(counts, ids.ravel(), np.concatenate(votes))
    return keys, counts


def compare(p, policy, query, first=None, *, stall=False):
    """첫 축만 고정한 비교군도 이후에는 매번 동일 정책으로 관측을 다시 평가한다."""
    if first not in (None, LOWER, LOWER_WRIST):
        raise ValueError('invalid_first_move')
    q = np.zeros((COUNT, 6))
    live = np.ones(COUNT, bool)
    reason = np.full(COUNT, 'hold', dtype='U32')
    trace = []
    for k in range(HORIZON+1):
        obs, bad, ready = p.state(q)
        reason[live & bad] = 'outside'
        live &= ~bad
        action = decide(policy, obs, scene=p.scene)
        if first is not None and k == 0:
            forced = _guard(np.full(COUNT, first, dtype=int), p.scene, obs)
            action[~ready] = forced[~ready]
        # 관측상 종점에서 더 전진하지 않는다. 닫기 검사는 가상에서만 수행한다.
        action[~live | ((action == CHECK) & ~ready) | (ready & (action != CHECK))] = HOLD
        if k == HORIZON:
            action[action != CHECK] = HOLD
        trace.append(action)
        for i in np.flatnonzero(action == CHECK):
            reason[i] = 'bilateral' if accepted(query, q[i], q[i], True) else 'contact_failed'
        live &= np.isin(action, MOVES)
        if not live.any():
            break
        end = q.copy() if stall and k == 0 else q+p.steps[action, np.arange(COUNT)]
        for i in np.flatnonzero(live):
            if not accepted(query, q[i], end[i]):
                reason[i], live[i] = 'approach_rejected', False
        after, lost, _ = p.state(end)
        short = ~progress(p, obs, after, action)
        reason[live & short] = 'short'
        reason[live & lost] = 'outside'
        live &= ~lost & ~short
        q = end
    actions = np.stack(trace, axis=1)
    return dict(counts=dict(Counter(reason.tolist())), actions=actions.tolist(),
                later=int(np.isin(actions[:, 1:], MOVES).any(1).sum()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('scene', 'samples', 'output'):
        parser.add_argument('--'+option, type=Path, required=True)
    parser.add_argument('--band', required=True, type=float)
    parser.add_argument('--seed', default=20270128, type=int)
    args = parser.parse_args()
    raw = [f.read_bytes() for f in (args.scene, args.samples)]
    scene, samples = Scene(**json.loads(raw[0])), json.loads(raw[1])
    query = contact_oracle(scene)
    policy = train(Descent(scene, samples, args.seed, args.band), query)
    test = Descent(scene, samples, args.seed+1, args.band)
    results = {LABELS[a] if a else 'policy': compare(test, policy, query, a)
               for a in (None, LOWER, LOWER_WRIST)}
    results['stall'] = compare(test, policy, query, stall=True)
    args.output.mkdir(parents=True, exist_ok=False)
    path = args.output/'policy.npz'
    np.savez_compressed(path, keys=policy[0], votes=policy[1], bins=BINS, labels=LABELS)
    report = dict(results=results, seed=args.seed, band=args.band, controlEligible=False,
                  entryProfile='observed_deep', depthSource='projection',
                  inputs=[hashlib.sha256(data).hexdigest() for data in raw],
                  model=hashlib.sha256(path.read_bytes()).hexdigest())
    (args.output/'result.json').write_text(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    main()

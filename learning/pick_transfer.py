"""M4 고정, M3 하강·M2 상승의 정지 재관측 정책. 모의 전용이며 장치에는 연결하지 않는다."""
import argparse
from collections import Counter
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from learning.autonomous_output import SERVO_MIN, SERVO_MAX
from learning.pick_contact import OPEN, anchor, inspect, model_for
from learning.pick_feedback import BINS, decide, observe
from learning.pick_progress import expected_rise, rise_mask
from learning.pick_reach import COUNT, Projection, Scene

HOLD, LOWER, LIFT_WRIST, CHECK = range(4)
SHIFTS = (0., 1.5, 1.75, 2., 2.25, 2.5)
OFFSETS = ((0., 0.), (-.25, 0.), (.25, 0.), (0., -.2), (0., .2))
LIMIT = 5


def worlds(scene, samples, shift, seed):
    if not SERVO_MIN <= scene.shoulder <= SERVO_MAX:
        raise ValueError('outside_shoulder_band')
    p = Projection(scene, shift, seed, COUNT)
    rng = np.random.default_rng([seed, 51])
    steps = np.zeros((4, COUNT, 4))
    for axis, label, sign in [(2, 'elbow/down', -1), (3, 'wrist/up', 1)]:
        data = np.asarray(samples[label], float)
        if (data.ndim != 2 or data.shape[1] != 3 or len(data) < 2 or not np.isfinite(data).all()
                or np.any(data[:, 0]*sign <= .4) or np.any(data[:, 0]*sign > 5)):
            raise ValueError('invalid_response')
        angle, dx, dy = data[rng.integers(len(data), size=COUNT)].T
        steps[axis-1, :, axis] = angle
        p.lateral[:, axis-1] = dx/angle
        p.vertical[:, axis-1] = dy/angle
    return p, steps


def contact_oracle(scene):
    angles, size, gap = anchor(scene)
    model = model_for(size)
    data = mj.MjData(model)
    data.qpos[:6] = [*angles, OPEN, -OPEN]
    mj.mj_forward(model, data)
    x = data.body('tool0').xpos[0]+gap

    @lru_cache(maxsize=10000)
    def query(shift, start, end, closing):
        # 모의 물체는 각 접근 구간에서 고정된다. 접촉이 없을 때만 다음 구간으로 간다.
        return tuple(inspect(model, angles, [x+(dr-shift)*size[0], dy*size[1], size[2]/2],
                             np.array([start, end]), closing) for dr, dy in OFFSETS)
    return query


def transition(p, before, after, action):
    # M4와 M5가 고정이므로 외부 영상의 팔꿈치 기준점은 변하지 않는다.
    x, y = p.scene.chain[1]
    bx, by, width, _ = p.scene.box
    jaw = np.column_stack([bx+p.shift+width/2+before[:, 0], by+before[:, 1]])
    # 하강은 세로축을 반사한 좌표에서 상승과 같다.
    expected = expected_rise([x, -y], jaw*[1., -1.])
    change = after[:, 1]-before[:, 1]
    return np.where(action == LOWER, rise_mask(expected, change), -change > 2.)


def votes(scene, samples, seed, query):
    """역순으로 가장 짧은 유효 경로를 찾는다. 도달 불가 상태의 정답은 보류다."""
    inputs, labels = [], []
    for shift in SHIFTS:
        p, steps = worlds(scene, samples, shift, seed)
        states = {}
        for total in reversed(range(LIMIT+1)):
            for down in range(total+1):
                up = total-down
                q = down*steps[LOWER]+up*steps[LIFT_WRIST]
                obs, bad, miss = observe(p, q)
                cost = np.full(COUNT, np.inf)
                action = np.full(COUNT, HOLD)
                for i in np.flatnonzero(~bad & (miss == 0)):
                    if query is None or all(s == 'close_bilateral' for s in
                                            query(shift, tuple(q[i]), tuple(q[i]), True)):
                        cost[i], action[i] = 0., CHECK
                if total < LIMIT:
                    for a, child in [(LOWER, (down+1, up)), (LIFT_WRIST, (down, up+1))]:
                        goal, after, value = states[child]
                        use = ~bad & (1+value < cost) & transition(p, obs, after, a)
                        for i in np.flatnonzero(use):
                            if query is None or all(s == 'optical_hold' for s in
                                                    query(shift, tuple(q[i]), tuple(goal[i]), False)):
                                cost[i], action[i] = 1+value[i], a
                states[down, up] = q, obs, cost
                inputs.append(obs[~bad])
                labels.append(action[~bad])
    bins = np.rint(np.concatenate(inputs)/BINS).astype(int)
    if not len(bins):
        raise ValueError('empty_training_set')
    keys, ids = np.unique(bins, axis=0, return_inverse=True)
    counts = np.zeros((len(keys), 4), dtype=int)
    np.add.at(counts, (ids.ravel(), np.concatenate(labels)), 1)
    return keys, counts


def replay(scene, samples, shift, seed, policy, query, *, stall=False, resample=False):
    """선택기에는 정지 관측만 전달한다. 접촉 정답은 평가 및 충돌 종료에만 사용한다."""
    p, steps = worlds(scene, samples, shift, seed)
    q = np.zeros((COUNT, 4))
    live = np.ones(COUNT, bool)
    trace = []
    outcomes = np.full((COUNT, len(OFFSETS)), 'hold', dtype='U32')
    for k in range(LIMIT+1):
        obs, bad, miss = observe(p, q)
        live &= ~bad
        if policy is None:
            # 단순 비교군은 하강 두 번 후 정지한다. 같은 진전·영상 검사를 적용한다.
            action = np.full(COUNT, LOWER if k < 2 else CHECK)
        else:
            action = decide(policy, obs)
        action[~live | ((action == CHECK) & (miss != 0))] = HOLD
        if k == LIMIT:
            action[action != CHECK] = HOLD
        trace.append(action)
        for i in np.flatnonzero(action == CHECK):
            outcomes[i] = query(shift, tuple(q[i]), tuple(q[i]), True)
        live &= (action == LOWER) | (action == LIFT_WRIST)
        if not live.any():
            break
        other = p
        if resample and k:
            # 외부 영상과 장면은 고정하고, 같은 실측 풀에서 다음 반응만 새로 뽑는다.
            other, steps = worlds(scene, samples, shift, seed+100*k)

        target = q.copy() if stall and k == 0 else q+steps[action, np.arange(COUNT)]
        for i in np.flatnonzero(live):
            status = query(shift, tuple(q[i]), tuple(target[i]), False)
            if any(s != 'optical_hold' for s in status):
                outcomes[i] = status
                live[i] = False
        if resample and k:
            # 회전 방향이 축마다 고정이어서 누적각이 0으로 상쇄되지 않는다.
            for attr in ('lateral', 'vertical'):
                weights = getattr(p, attr)
                sample = getattr(other, attr)
                total = weights*q[:, 1:] + sample*(target-q)[:, 1:]
                np.divide(total, target[:, 1:], out=weights, where=target[:, 1:] != 0)
        after, lost, _ = observe(p, target)
        failed = live & (lost | ~transition(p, obs, after, action))
        outcomes[failed] = 'lost_or_short'
        live &= ~failed
        q = target
    trace = np.stack(trace, axis=1)
    moved = (trace == LOWER) | (trace == LIFT_WRIST)
    return dict(acted=int(moved[:, 0].sum()), later=int(moved[:, 1:].any(1).sum()),
                checked=int((trace == CHECK).any(1).sum()),
                nominal=dict(Counter(outcomes[:, 0].tolist())),
                approachRejected=int(np.char.startswith(outcomes, 'approach_').any(1).sum()),
                robust=int((outcomes == 'close_bilateral').all(1).sum()),
                actions=trace.tolist(), outcomes=outcomes.tolist())


def run(scene, samples, seed, output):
    query = contact_oracle(scene)
    results = {'fixed': {str(s): replay(scene, samples, s, seed+1, None, query) for s in SHIFTS}}
    for name, teacher in [('optical', None), ('contact', query)]:
        policy = votes(scene, samples, seed, teacher)
        np.savez_compressed(output/(name+'.npz'), keys=policy[0], votes=policy[1], bins=BINS)
        results[name] = {str(s): replay(scene, samples, s, seed+1, policy, query) for s in SHIFTS}
        results[name]['resample'] = replay(scene, samples, 2., seed+2, policy, query, resample=True)
        results[name]['stall'] = replay(scene, samples, 2., seed+1, policy, query, stall=True)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('scene', 'samples', 'output'):
        parser.add_argument('--'+option, type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20270115)
    args = parser.parse_args()
    raw = [f.read_bytes() for f in (args.scene, args.samples)]
    scene, samples = Scene(**json.loads(raw[0])), json.loads(raw[1])
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(controlEligible=False, trainingEligible=False, seed=args.seed,
                  inputs=[hashlib.sha256(data).hexdigest() for data in raw],
                  results=run(scene, samples, args.seed, args.output))
    report['models'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                        for p in args.output.glob('*.npz')}
    (args.output/'result.json').write_text(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    main()

"""정지한 두 영상의 요약값으로 다음 한 축을 선택하는 가상 전용 정책."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from learning.autonomous_output import SERVO_MIN, SERVO_MAX
from learning.pick_reach import ANGLE_EPS, COUNT, STEPS, Projection, Scene, mujoco_replay

# 정책의 행동은 정지, M4 하강, M2 상승 순서다. 장치 명령으로 변환하지 않는다.
STILL, DOWN, UP = range(3)
BINS = np.array([6., 8., 3., 5., 8., 1.])
OFFSETS = (0., .5, 1., 1.5)


def fit(samples):
    """동일 관측 계약 내에서만 움직임이 확인된 한 단계의 각도와 영상 변화를 맞춘다."""
    report = {}
    for name, original in [('shoulder/down', [.6, .75]), ('wrist/up', [.275, -1.3])]:
        values = np.asarray(samples[name], float)
        if (values.ndim != 2 or values.shape[1] != 3 or len(values) < 2
                or not np.isfinite(values).all()):
            raise ValueError('bad_calibration')
        angle, changes = values[:, 0], values[:, 1:]
        magnitude = -angle if name == 'shoulder/down' else angle
        if np.any(magnitude <= .4) or np.any(magnitude > 5):
            raise ValueError('bad_response_direction_or_size')
        # 앞의 두 건으로 맞춘 결과와 나머지 표본의 차이는 탐색용이다.
        def slope(n):
            return (angle[:n] @ changes[:n]) / (angle[:n] @ angle[:n])
        def error(beta):
            return np.abs(angle[2:, None]*beta - changes[2:]).mean(0).tolist() if len(angle)>2 else None
        report[name] = dict(count=len(angle), developmentSlope=slope(2).tolist(),
                            originalError=error(original), developmentError=error(slope(2)),
                            allSlope=slope(len(angle)).tolist(), meanDegrees=float(angle.mean()))
    return report


def environment(scene, offset, seed, samples, *, original=False):
    p = Projection(scene, offset, seed, COUNT)
    rng = np.random.default_rng([seed, 37])
    delta = np.zeros((3, COUNT, 4))
    for action, name, axis in [(DOWN, 'shoulder/down', 1), (UP, 'wrist/up', 3)]:
        if original:
            delta[action, :, axis] = p.gain[:, axis] * (-.9 if action == DOWN else 3.)
            continue
        # 같은 표본에서 각도와 영상 반응을 함께 뽑는다. 표본 수가 적어 확률로 해석하지 않는다.
        angle, dx, dy = np.asarray(samples[name])[rng.integers(len(samples[name]), size=COUNT)].T
        delta[action, :, axis] = angle
        p.lateral[:, axis-1] = dx/angle
        p.vertical[:, axis-1] = dy/angle
    return p, delta


def observe(p, q):
    # M5는 고정이므로 한 정지점씩 독립 판정할 수 있다.
    xy, bad, miss = p.score(q[..., None, :, :])
    return np.concatenate([xy, (p.scene.shoulder+q[..., 1])[..., None]], axis=-1), bad, miss


def examples(p, delta):
    """가능한 두 축의 누적 횟수별 최적 정지·다음 행동을 역순으로 계산한다."""
    i, j = np.indices((STEPS+1, STEPS+1))
    q = i[..., None, None]*delta[DOWN] + j[..., None, None]*delta[UP]
    obs, bad, miss = observe(p, q)
    bad |= (i+j > STEPS)[..., None]
    value = np.where(miss == 0, 0., 50.+miss)
    value[bad] = np.inf
    actions = np.zeros_like(value, dtype=int)
    for a in reversed(range(STEPS)):
        for b in reversed(range(STEPS-a)):
            sy = obs[a,b,:,1]
            down = np.where(obs[a+1,b,:,1]-sy > 2, 1+value[a+1,b], np.inf)
            up = np.where(sy-obs[a,b+1,:,1] > 2, 1+value[a,b+1], np.inf)
            cost = np.stack([value[a,b], down, up])
            actions[a,b] = np.argmin(cost, axis=0)
            value[a,b] = np.where(bad[a,b], np.inf, cost.min(0))
    use = ~bad & (miss > 0) & ((i+j < STEPS)[..., None])
    return obs[use], actions[use]


def train(scene, samples, seed):
    """실제 선택기는 정지 영상 특징 다섯 개와 어깨값만 사용한다."""
    x, y = zip(*(examples(*environment(scene, shift, seed, samples)) for shift in OFFSETS))
    bins = np.rint(np.concatenate(x)/BINS).astype(int)
    if not len(bins):
        raise ValueError('no_valid_training_cells')
    keys, ids = np.unique(bins, axis=0, return_inverse=True)
    votes = np.zeros((len(keys), 3), dtype=int)
    np.add.at(votes, (ids.ravel(), np.concatenate(y)), 1)
    return keys, votes


def decide(policy, obs):
    keys, votes = policy
    if not np.isfinite(obs).all():
        raise ValueError('invalid_observation')
    z = np.rint(obs/BINS)
    # 가장 가까운 관측 칸들의 투표. 지지 표본이 없거나 동률이면 정지한다.
    distance = (z*z).sum(1)[:, None] + (keys*keys).sum(1) - 2*z @ keys.T
    nearest = distance.min(axis=1)
    scores = (distance == nearest[:, None]).astype(int) @ votes
    action = scores.argmax(axis=1)
    action[(nearest > 2) | ((scores == scores.max(1)[:, None]).sum(1) != 1)] = STILL
    return action


def episode(policy, p, delta, *, fixed=None, stall=None, servo=False):
    q = np.zeros((COUNT, 4))
    active = np.ones(COUNT, dtype=bool)
    history = [q]
    labels = []
    failed = np.zeros(COUNT, dtype=bool)
    blocked = failed.copy()
    for step in range(STEPS):
        obs, bad, miss = observe(p, q)
        active &= ~bad & (miss > 0)
        action = decide(policy, obs) if fixed is None else np.full(COUNT, fixed[step])
        action[~active] = STILL
        if servo:
            outside = ((obs[:, 5] < SERVO_MIN) | (obs[:, 5] > SERVO_MAX)
                       | ((action == DOWN) & (obs[:, 5]-.9 < SERVO_MIN)))
            blocked |= active & outside
            blocked |= (obs[:, 5] < SERVO_MIN) | (obs[:, 5] > SERVO_MAX)
            action[outside] = STILL
        active &= action != STILL
        movement = delta[action, np.arange(COUNT)].copy()
        if step == stall:
            movement[:] = 0
        q = q + movement
        after, lost, _ = observe(p, q)
        if servo:
            blocked |= (after[:, 5] < SERVO_MIN) | (after[:, 5] > SERVO_MAX)
        # 비교 가능한 정지 관측에서 예상 방향의 이동이 보여야 다음 동작을 허용한다.
        progress = np.where(action == DOWN, after[:, 1]-obs[:, 1], obs[:, 1]-after[:, 1])
        failed |= active & (lost | (progress <= 2))
        active &= ~failed & ~blocked
        history.append(q)
        labels.append(action)
    return np.asarray(history), np.asarray(labels), failed, blocked


def run(scene, samples, policy, seed, prior, output, gazebo):
    cases = {}
    for name, shift, options in [
            ('fixed', 0., dict(fixed=prior)), ('current', 0., {}), ('half', .5, {}),
            ('one', 1., {}), ('one_half', 1.5, {}), ('servo', 0., dict(servo=True)),
            ('stall', 0., dict(stall=0)), ('prior_model', 0., dict(original=True))]:
        p, delta = environment(scene, shift, seed, samples, original=options.pop('original', False))
        cases[name] = p, *episode(policy, p, delta, **options)
    targets = np.stack([row[1] for row in cases.values()])
    actions = np.stack([row[2] for row in cases.values()])
    increments = np.diff(targets, axis=1)
    np.savez_compressed(output/'actions.npz', actions=actions, targets=targets, cases=list(cases))
    results = {}
    for engine in (['mujoco','gazebo'] if gazebo else ['mujoco']):
        if engine == 'gazebo':
            from learning.gazebo_parallel_arm import replay_batches
            measured = np.asarray(replay_batches(output, increments))
        else:
            measured = mujoco_replay(increments)
        if (measured.shape != targets[:, 1:].shape or not np.isfinite(measured).all()
                or np.max(abs(measured-targets[:, 1:])) > .02):
            raise ValueError('engine_readback')
        paths = np.concatenate([targets[:, :1], measured], axis=1)
        np.savez_compressed(output/f'{engine}.npz', paths=paths, cases=list(cases))
        results[engine] = {}
        passed = []
        for path, (name, (p, _, decisions, failed, blocked)) in zip(paths, cases.items()):
            end, invalid, miss = p.score(path)
            angles = scene.shoulder+path[..., 1]
            within = ((angles >= SERVO_MIN-ANGLE_EPS) & (angles <= SERVO_MAX+ANGLE_EPS)).all(axis=0)
            if name == 'servo':
                blocked = blocked | ~within
            success = ~invalid & ~failed & ~blocked & (miss == 0)
            passed.append(success)
            results[engine][name] = dict(lanes=COUNT, preclose=int(success.sum()),
                withinBand=int((success & within).sum()), blocked=int(blocked.sum()),
                lostOrNoProgress=int(failed.sum()), acted=int((decisions != STILL).any(0).sum()),
                later=int((decisions[1:] != STILL).any(0).sum()), distinct=int(len(np.unique(decisions.T,axis=0))),
                medianEnd=np.median(end, axis=0).round(2).tolist())
        np.savez_compressed(output/f'{engine}-passed.npz', passed=passed, cases=list(cases))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--samples', type=Path, required=True)
    parser.add_argument('--prior', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20270105)
    parser.add_argument('--gazebo', action='store_true')
    args = parser.parse_args()
    raw = [p.read_bytes() for p in (args.scene, args.samples, args.prior)]
    scene_dict, samples, prior = map(json.loads, raw)
    hashes = [hashlib.sha256(r).hexdigest() for r in raw]
    from learning.pick_reach import CASES
    route = prior['plans'][[k for k, _, _ in CASES].index('current_robust')]
    if (hashes[0] != prior['sceneSha256'] or len(route) != STEPS
            or any(a not in (0, 4, 6) for a in route)
            or any(route[j] and not route[j-1] for j in range(1, STEPS))):
        raise ValueError('incompatible_fixed_route')
    fixed = [{0: STILL, 4: UP, 6: DOWN}[a] for a in route]
    scene = Scene(**scene_dict)
    report = dict(calibration=fit(samples), sha256=hashes, seed=args.seed,
                  controlEligible=False, trainingEligible=False)
    policy = train(scene, samples, args.seed)
    args.output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(args.output/'policy.npz', keys=policy[0], votes=policy[1], bins=BINS)
    report.update(run(scene, samples, policy, args.seed+1, fixed, args.output, args.gazebo))
    report['artifacts'] = {f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                           for f in args.output.glob('*.npz')}
    (args.output/'result.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()

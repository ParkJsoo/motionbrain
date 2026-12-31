"""M4·M3 순차 목표 자세 학습. 모의 관절 상태만 읽고 실물 입출력을 사용하지 않는다."""

import argparse
import json
from pathlib import Path

import numpy as np

from .shoulder_profile import ShoulderProfile

COUNT = 100
HORIZON = 10
TOL = np.array([1.5, .6])
ORIGIN = np.array([221.4837301087837, 20.197])
SIGN = np.array([1., -1.])
JOINTS = ('Model_Rotation', 'Rotation_Base', 'Base_Elbow', 'Elbow_Wrist')
ACTIONS = ('stop', 'M4+4500', 'M4-700', 'M4-1800', 'M3+350', 'M3-350', 'M3+450', 'M3-450')
AXES = np.array([1, 1, 1, 1, 2, 2, 2, 2])
SHAPE = (17, 13, len(ACTIONS))
SCHEMA = 'motionbrain-sim-m4-m3-v1'

# 11/18 M4 +70/-70 이동 6/8건의 각도별 시간 밀도. 11/21 고각 보정은 제외한다.
UP = ShoulderProfile(1, (187.47, 195.6425, 203.815, 211.9875, 220.16),
                     (.4669594, .4656050, .4078735, .3062178, .3840117),
                     (4.477, 13.381), .775, .35, .30)
DOWN = ShoulderProfile(-1, (187.82, 195.73, 203.64, 211.55, 219.46),
                       (.1531482, .1662990, .1751547, .1536482, .1786637),
                       (.618, 4.75), .575, .275, .30)
# M3는 11/12 이동 표본의 펄스별 평균 각속도 × 시간. 양의 방향은 영상상 아래다.
ELBOW = np.array([2.522768 * .35, -1.444258 * .35, 4.587259 * .45, -2.522069 * .45])
NOMINAL = np.r_[0., 10., -2.4, -9., ELBOW]


def scenarios(seed, episode, training):
    """학습과 평가의 난수 계열을 분리한다. 초기 상태에서 두 축 모두 이동해야 한다."""
    rng = np.random.default_rng([seed, int(training), episode])
    goal = rng.uniform([195., 34.5], [208., 37.5], (COUNT, 2))
    state = rng.uniform([191., 33.], [213., 39.], (COUNT, 2))
    close = np.abs(state - goal) <= TOL
    while close.any():
        state[close] = rng.uniform([191., 33.], [213., 39.], state.shape)[close]
        close = np.abs(state - goal) <= TOL
    return state, goal, rng.uniform(.88, 1.12, state.shape)


def indices(state, goal):
    bins = np.rint((goal - state) / (2 * TOL)).astype(int)
    return np.clip(bins[:, 0], -8, 8) + 8, np.clip(bins[:, 1], -6, 6) + 6


def displacement(state, action, gain):
    """정지 후 변화량만 사용한다. 속도 편차는 관절과 환경마다 한 회 동안 고정한다."""
    delta = NOMINAL[action].copy()
    for key, profile, seconds in ((1, UP, 4.5), (2, DOWN, .7), (3, DOWN, 1.8)):
        use = action == key
        if not use.any():
            continue
        start = state[use, 0]
        # 램프 종료 후의 누적 이동 시간을 사용한다.
        area = np.full_like(start, seconds + profile.tail - profile.delay, dtype=float)
        end = profile._trajectory(start, seconds, area, 0., 0.)[0]
        delta[use] = end - start
    return delta * gain[np.arange(len(action)), AXES[action] - 1]


def choose(q, state, goal, mode, rng, epsilon):
    if mode == 'greedy':
        # 고정 이동량을 가정해 한 번의 명령 후 정규화 오차가 가장 작은 행동을 고른다.
        shifts = np.eye(2)[AXES - 1] * NOMINAL[:, None]
        error = (goal - state)[:, None, :] - shifts
        best = np.argmin(np.abs(error / TOL).sum(axis=2), axis=1)
        best[(np.abs(state - goal) <= TOL).all(axis=1)] = 0
        return best
    action = q[indices(state, goal)].argmax(axis=1)
    if mode in ('train', 'random'):
        explore = rng.random(len(action)) < epsilon
        action[explore] = rng.integers(len(ACTIONS), size=explore.sum())
    return action


def update(q, state, goal, action, reward, after, done, alpha):
    """같은 배치에서 같은 상태·행동을 방문한 표본도 모두 반영한다."""
    key = (*indices(state, goal), action)
    bootstrap = q[indices(after, goal)].max(axis=1)
    target = reward + .93 * np.where(done, 0., bootstrap)
    total = np.zeros_like(q)
    count = np.zeros_like(q)
    np.add.at(total, key, target)
    np.add.at(count, key, 1)
    used = count > 0
    q[used] += alpha * (total[used] / count[used] - q[used])


def read_policy(path):
    obj = json.loads(Path(path).read_text())
    values = np.asarray(obj['values'], dtype=float)
    if (obj['schema'] != SCHEMA or obj['actions'] != list(ACTIONS)
            or values.shape != SHAPE or not np.isfinite(values).all()):
        raise ValueError('incompatible simulation policy')
    return values


def write_json(path, obj):
    temp = path.with_suffix('.tmp')
    with temp.open('x') as stream:
        json.dump(obj, stream, allow_nan=False, indent=2)
    temp.rename(path)


def validate(mode, rounds, seed, policy):
    if mode not in ('train', 'evaluate', 'random', 'greedy') or (mode == 'evaluate') != (policy is not None):
        raise ValueError('provide a frozen policy only for evaluation')
    if type(rounds) is not int or type(seed) is not int or not 1 <= rounds <= 2000 or not 0 <= seed < 2**32:
        raise ValueError('invalid rounds or seed')


def experiment(mode, output, rounds, seed, policy=None, *, engine):
    """두 엔진이 공통으로 사용하는 동기식 학습 루프. 매 결정 후 엔진에서 절대각을 받는다."""
    validate(mode, rounds, seed, policy)
    output = Path(output)
    q = read_policy(policy) if policy is not None else np.zeros(SHAPE)
    output.mkdir(parents=True, exist_ok=False)
    training = mode == 'train'
    rng = np.random.default_rng([seed, 2])
    trace = []
    outcomes = []
    for episode in range(rounds):
        state, goal, gain = scenarios(seed, episode, training)
        active = np.ones(COUNT, dtype=bool)
        status = np.zeros(COUNT, dtype=np.int8)
        epsilon = max(.05, .9 * (1 - episode / rounds)) if training else 1.
        for step in range(HORIZON):
            action = choose(q, state, goal, mode, rng, epsilon)
            action[~active] = 0
            delta = displacement(state, action, gain)
            angles = np.zeros((COUNT, 4))
            angles[:, 1:3] = (state - ORIGIN) * SIGN
            axis = AXES[action]
            change = delta * SIGN[axis - 1]
            measured = np.asarray((yield angles, axis, change))
            if measured.shape != angles.shape or not np.isfinite(measured).all():
                raise ValueError('incomplete simulator readback')
            expected = angles.copy()
            expected[np.arange(COUNT), axis] += change
            if np.max(np.abs(measured - expected)) > .02:
                raise ValueError(f'tracking error {np.max(np.abs(measured - expected)):.6f} deg')
            after = measured[:, 1:3] * SIGN + ORIGIN
            after[~active] = state[~active]
            error = np.abs(goal - after)
            outside = ((after < [187.82, 32.]) | (after > [219.46, 40.])).any(axis=1)
            stopped = action == 0
            success = stopped & (error <= TOL).all(axis=1) & ~outside
            done = stopped | outside | (step == HORIZON - 1)
            progress = ((np.abs(goal - state) - error) / TOL).sum(axis=1)
            reward = np.where(success, 10., np.where(done, -8., progress - .25))
            if training:
                update(q, state[active], goal[active], action[active], reward[active],
                       after[active], done[active], .4 / (1. + 7 * episode / rounds))
            # 대기 행은 active=0으로 표시하고 학습과 전이 수에서 제외한다.
            trace.append(np.column_stack((np.full(COUNT, episode), np.arange(COUNT),
                                          np.full(COUNT, step), state, goal, gain, action,
                                          np.where(active, reward, 0.), after, active, done)))
            status[active & done] = np.select(
                [success, outside, stopped], [1, 2, 3], default=4)[active & done]
            state = after
            active &= ~done
            if not active.any():
                break
        outcomes.append(status)

    results = np.stack(outcomes)
    history = np.stack(trace)
    mask = history[:, :, 13].astype(bool)
    metrics = dict(engine=engine, mode=mode, seed=seed, rounds=rounds, arms=COUNT,
                   episodes=int(results.size), transitions=int(mask.sum()),
                   active_arms=int(mask.any(axis=0).sum()), success=int((results == 1).sum()),
                   out_of_range=int((results == 2).sum()), premature_stop=int((results == 3).sum()),
                   timeout=int((results == 4).sum()), learned_entries=int(np.count_nonzero(q)))
    columns = 'episode lane step m4 m3 goal4 goal3 gain4 gain3 action reward next4 next3 active done'
    np.savez_compressed(output / 'episodes.npz', trace=history, outcomes=results,
                        columns=columns.split())
    if training:
        write_json(output / 'policy.json', dict(schema=SCHEMA, actions=ACTIONS, values=q.tolist()))
    write_json(output / 'result.json', metrics)
    return metrics


def run_mujoco(model, **kwargs):
    from .arm_response import simulate
    if tuple(model.joint(i).name for i in range(model.njnt)) != JOINTS:
        raise ValueError('unexpected joint order')
    loop = experiment(engine='mujoco', **kwargs)
    request = next(loop)
    while True:
        angles, axis, change = request
        delta = simulate(model, angles, axis, np.full(COUNT, .1), change)
        try:
            request = loop.send(angles + delta)
        except StopIteration as finished:
            return finished.value


# 시각 메시가 필요 없는 동등한 4축 체인. 길이 단위는 m다.
OFFSETS = ('0 0 0', '0.000735 0.000829 0.00238',
           '-0.001422 0.089677 -0.000270', '0.001422 -0.000390 -0.113578')
DIRECTIONS = ('0 1 0', '1 0 0', '1 0 0', '1 0 0')


def mujoco_model(path=None):
    import mujoco
    if path is not None:
        return mujoco.MjModel.from_xml_path(str(path))
    chain = ''
    actuators = ''
    for name, pos, axis in zip(JOINTS, OFFSETS, DIRECTIONS):
        chain += (f'<body pos="{pos}"><joint name="{name}" axis="{axis}"/>'
                  '<inertial pos="0 0 0" mass=".1" diaginertia=".0003 .0003 .0003"/>')
        actuators += f'<velocity joint="{name}" kv="2"/>'
    return mujoco.MjModel.from_xml_string(
        '<mujoco><option gravity="0 0 0" timestep=".01" integrator="implicitfast"/>'
        f'<worldbody>{chain}{"</body>" * len(JOINTS)}</worldbody>'
        f'<actuator>{actuators}</actuator></mujoco>')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('train', 'evaluate', 'greedy', 'random'))
    parser.add_argument('--engine', choices=('mujoco', 'gazebo'), default='mujoco')
    parser.add_argument('--model', type=Path, help='MuJoCo XML 또는 Gazebo 100대 SDF')
    parser.add_argument('--policy', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--rounds', type=int, required=True)
    parser.add_argument('--seed', type=int, default=20261231)
    args = vars(parser.parse_args())
    engine = args.pop('engine')
    model = args.pop('model')
    if engine == 'gazebo':
        from .gazebo_parallel_arm import run_gazebo
        result = run_gazebo(model, **args)
    else:
        result = run_mujoco(mujoco_model(model), **args)
    print(json.dumps(result))


if __name__ == '__main__':
    main()

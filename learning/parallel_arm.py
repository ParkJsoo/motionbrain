"""M4·M3 순차 목표 자세 학습. 모의 관절 상태만 읽고 실물 입출력을 사용하지 않는다."""

import argparse
import json
from pathlib import Path

import numpy as np

from . import m3_replay
from .arm_windows import OBSERVERS, Observer, Windows
from .shoulder_profile import ShoulderProfile

COUNT = 100
HORIZON = 10
TOL = np.array([1.5, .6])
# 정책 좌표에서 엔진 관절각으로 변환한다. M3 = 20.197° - q3는 어깨 q4를
# -20°로 놓고 환산한 팔꿈치 좌표다. q4가 변하면 측면 전완 투영각도 변한다.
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
# M3는 11/12 이동 표본의 펄스별 평균 각속도 × 시간. 어깨 고정 시 양수는 영상상 아래다.
ELBOW = np.array([2.522768 * .35, -1.444258 * .35, 4.587259 * .45, -2.522069 * .45])
NOMINAL = np.r_[0., 10., -2.4, -9., ELBOW]


# 명령 시작부터 보정 모델의 정지점까지 걸리는 시간(초). M4는 감속 램프까지 포함한다.
SETTLE = np.array([0., 4.5 + UP.tail + UP.ramp / 2, .7 + DOWN.tail + DOWN.ramp / 2,
                   1.8 + DOWN.tail + DOWN.ramp / 2, .35 + .275, .35 + .225,
                   .45 + .325, .45 + .20])
M3_ONSET = np.array([0., 0., 0., 0., .35, .40, .35, .425])


def capture(timing, offsets, previous_action, previous_delta):
    """직전 동작 종료 이후 더 기다릴 시간과 다섯 장 각각의 M3 종점 대비 차이."""
    span = offsets[:, -1]
    if timing == 'settled':
        return span, None
    # 첫 관측 또는 짧은 동작에서도 이전 결정 전에 찍은 프레임은 사용하지 않는다.
    duration = SETTLE[previous_action]
    wait = np.maximum(span - duration, 0.)
    times = offsets + np.maximum(duration - span, 0.)[:, None]
    onset = M3_ONSET[previous_action]
    remaining = np.clip((duration[:, None] - times)
                        / np.maximum(duration - onset, 1e-9)[:, None], 0., 1.)
    change = np.where(AXES[previous_action] == 2, previous_delta, 0.)
    return wait, -remaining * change[:, None]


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


def read_policy(path, contract=None):
    obj = json.loads(Path(path).read_text())
    values = np.asarray(obj['values'], dtype=float)
    # 기존 정책에도 같은 관측기를 붙여 재학습의 순효과를 비교할 수 있다.
    legacy = obj['schema'] == SCHEMA and 'observer' not in obj
    matched = (contract is not None and obj['schema'] == SCHEMA + '-observed'
               and obj.get('observer') == contract)
    if (not (legacy or matched) or obj['actions'] != list(ACTIONS)
            or values.shape != SHAPE or not np.isfinite(values).all()):
        raise ValueError('incompatible simulation policy')
    return values


def write_json(path, obj):
    temp = path.with_suffix('.tmp')
    with temp.open('x') as stream:
        json.dump(obj, stream, allow_nan=False, indent=2)
    temp.rename(path)


# 11/12 M3 60% 350·450ms 이동 20쌍. 보정한 CRAVES 투영각과 영상 추적값의
# 차이를 0.01° 단위로 반올림한 분포다. 실제 관절각의 오차 분포는 아니다.
M3_ERRORS = np.array([
    -104, -54, -52, -48, -43, -37, -34, -33, -32, -30, -22, -15, -14, -3,
    6, 7, 12, 16, 25, 25, 28, 30, 31, 35, 43, 44, 45, 52, 52, 54, 59, 60,
    61, 72, 72, 73, 78, 78, 87, 119,
]) / 100.
STRESSES = ('vision', 'bias', 'stall', 'reversal', 'combined')
# 각 행동의 반전 비율과 반전 시의 상대 이동 손실(도). M3 하강 450ms는
# 표본이 적어서 기본 모델에 채택하지 않은 민감도 시험용 계수다.
REVERSAL_RATE = np.array([0., .905367, .956124, .956124, 0., 0., .8, 0.])
REVERSAL_LOSS = np.array([0., 1.031163, .367752, .367752, 0., 0., .364738, 0.])


class Stress:
    """관측 오차와 실제 이동량의 교란을 분리한다."""

    def __init__(self, mode, seed, episode, training=False):
        self.mode = mode
        # 조건별 행동과 종료 시점이 달라도 같은 회차·팔·결정에 같은 난수를 쓴다.
        rng = np.random.default_rng([seed, 6 if training else 3, episode])
        # 학습에서는 평가용 단일 프레임 오차 분포를 추출하지 않는다.
        self.errors = None if training else rng.choice(M3_ERRORS, size=(HORIZON, COUNT))
        # 350ms 상승 미확인 사례. 학습 2/12, 기존 평가 시나리오 5/10.
        self.misses = rng.random((HORIZON, COUNT)) < (2 / 12 if training else .5)
        self.previous = np.zeros((COUNT, 2))

    def observe(self, state, step):
        observed = state.copy()
        if self.mode in ('vision', 'combined', 'bias'):
            observed[:, 1] += self.errors[0 if self.mode == 'bias' else step]
        return observed

    def apply(self, action, delta, step):
        stalled = (action == 5) & self.misses[step] & (self.mode in ('stall', 'combined'))
        adjustment = np.zeros(COUNT)
        if self.mode in ('reversal', 'combined'):
            key = np.arange(COUNT), AXES[action] - 1
            previous = self.previous[key]
            direction = np.sign(delta)
            known = (previous != 0) & (direction != 0)
            reverse = direction != previous
            # 평균 이동량에 이미 포함된 반전 효과를 다시 전부 빼지 않는다.
            loss = (reverse - REVERSAL_RATE[action]) * REVERSAL_LOSS[action]
            adjustment[known] = -direction[known] * np.minimum(loss, np.abs(delta))[known]
            self.previous[key] = np.where(direction != 0, direction, previous)
        return np.where(stalled, 0., delta + adjustment), stalled, adjustment


def validate(mode, rounds, seed, policy, stress=None, stress_seed=0, windows=None, observer=None,
             timing=None, motion_replay=None):
    if timing is not None and (timing not in ('settled', 'rolling') or mode not in ('evaluate', 'greedy')
                               or observer not in ('window', 'filtered')):
        raise ValueError('timing requires five-frame evaluation')
    if windows is not None:
        if stress != 'combined' or mode not in ('train', 'evaluate', 'greedy') or observer not in OBSERVERS:
            raise ValueError('choose a combined stress observer for M3 windows')
        if mode == 'train' and observer != 'filtered':
            raise ValueError('window training requires the filtered observer')
    elif observer is not None:
        raise ValueError('observer requires M3 windows')
    elif stress is not None and (stress not in STRESSES or mode not in ('evaluate', 'greedy')):
        raise ValueError('stress requires a frozen policy or greedy baseline')
    if type(stress_seed) is not int or not 0 <= stress_seed < 2**32 or (stress is None and stress_seed):
        raise ValueError('invalid stress seed')
    if mode not in ('train', 'evaluate', 'random', 'greedy') or (mode == 'evaluate') != (policy is not None):
        raise ValueError('provide a frozen policy only for evaluation')
    if type(rounds) is not int or type(seed) is not int or not 1 <= rounds <= 2000 or not 0 <= seed < 2**32:
        raise ValueError('invalid rounds or seed')
    if motion_replay is not None and (mode != 'evaluate' or observer != 'filtered'
                                      or timing != 'settled' or windows is None
                                      or m3_replay.batch_count(rounds, motion_replay) > 2000):
        raise ValueError('M3 replay requires frozen filtered settled evaluation and <=498 rounds')


def experiment(mode, output, rounds, seed, policy=None, *, engine, stress=None, stress_seed=0,
               windows=None, observer=None, timing=None, motion_replay=None):
    """두 엔진이 공통으로 사용하는 동기식 학습 루프. 매 결정 후 엔진에서 절대각을 받는다."""
    validate(mode, rounds, seed, policy, stress, stress_seed, windows, observer, timing, motion_replay)
    replay = m3_replay.Replay.load(motion_replay) if motion_replay is not None else None
    training = mode == 'train'
    bank = Windows.load(windows, training, timed=bool(timing)) if windows is not None else None
    contract = bank.contract() if bank and observer == 'filtered' else None
    output = Path(output)
    q = read_policy(policy, contract) if policy is not None else np.zeros(SHAPE)
    output.mkdir(parents=True, exist_ok=False)
    rng = np.random.default_rng([seed, 2])
    trace = []
    outcomes = []
    for batch in range(m3_replay.batch_count(rounds, replay)):
        episode = batch
        if replay:
            gate, scenario = divmod(batch, rounds + 2)
            episode = min(scenario, rounds)  # 두 소폭 조건은 같은 시작 난수 사용
        state, goal, gain = scenarios(seed, episode, training)
        noise = Stress(stress, stress_seed, episode, training) if stress else None
        camera = Observer(bank, observer, stress_seed, episode, training, HORIZON, COUNT) if bank else None
        if replay:
            noise.misses[:] = False  # 기존 모의 무응답을 중복 주입하지 않는다.
            if scenario >= rounds:
                state[:] = [212., 39.]
                goal[:] = [195., 34.5]
            draws = np.random.default_rng([seed, 99, episode]).random((HORIZON, COUNT))
        if camera:
            observed = camera.observe(state, 0)
        if timing:
            finish = np.zeros(COUNT)
            wait = camera.offsets[0, :, -1]
        active = np.ones(COUNT, dtype=bool)
        status = np.zeros(COUNT, dtype=np.int8)
        epsilon = max(.05, .9 * (1 - episode / rounds)) if training else 1.
        for step in range(HORIZON):
            if not camera:
                observed = noise.observe(state, step) if noise else state
            action = choose(q, observed, goal, mode, rng, epsilon)
            action[~active] = 0
            if timing:
                decision = finish + np.where(active, wait, 0.)
                finish = decision + SETTLE[action]
                clock = (np.where(active, camera.offsets[step, :, -1], 0.),
                         np.where(active, wait, 0.), decision, finish)
            delta = displacement(state, action, gain)
            stalled = np.zeros(COUNT, dtype=bool)
            if replay:
                sample, kind = replay.sample(action, draws[step])
                # 이동이 없으면 직전 이동 방향을 덮어쓰지 않는다.
                delta[kind == 0] = 0.
            if noise:
                delta, stalled, adjustment = noise.apply(action, delta, step)
            if replay:
                # 픽셀을 관절각으로 환산하지 않고 응답 크기만 가정한다.
                small = 1. if scenario == rounds + 1 else .25
                delta[kind == 1] *= small
                adjustment[kind == 1] *= small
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
            if replay:
                # 현재 동작의 엔진 결과를 받은 뒤에만 영상 판정으로 후속 행동을 차단한다.
                verdict = replay.verdict(sample, gate)
                stalled = verdict != 0
            done = stopped | outside | stalled | (step == HORIZON - 1)
            progress = ((np.abs(goal - state) - error) / TOL).sum(axis=1)
            reward = np.where(success, 10., np.where(done, -8., progress - .25))
            # 다음 결정에도 이 관측값을 그대로 쓴다. 보상·종료 판정만 엔진값을 참조한다.
            next_observed = after
            if camera and step + 1 < HORIZON:
                predicted = np.where(axis == 2, NOMINAL[action], 0.)
                shift = None
                if timing:
                    wait, shift = capture(timing, camera.offsets[step + 1], action,
                                          after[:, 1] - state[:, 1])
                next_observed = camera.observe(after, step + 1, observed, predicted, shift)
            if training:
                update(q, observed[active], goal[active], action[active], reward[active],
                       next_observed[active], done[active], .4 / (1. + 7 * episode / rounds))
            # 대기 행은 active=0으로 표시하고 학습과 전이 수에서 제외한다.
            row = (np.full(COUNT, batch), np.arange(COUNT), np.full(COUNT, step),
                   state, goal, gain, action, np.where(active, reward, 0.), after, active, done)
            if noise:
                row += (observed[:, 1], stalled, adjustment)
            if replay:
                row += (sample, kind, verdict)
            if timing:
                row += clock
            trace.append(np.column_stack(row))
            status[active & done] = np.select(
                [stalled, success, outside, stopped], [5, 1, 2, 3], default=4)[active & done]
            state, observed = after, next_observed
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
    if stress:
        columns += ' observed3 stalled reversal_delta'
        metrics.update(stress=stress, stress_seed=stress_seed, stalled=int((results == 5).sum()))
    if bank:
        metrics.update(observer=observer, bias_deg=bank.bias, fit_sha256=bank.fingerprint,
                       windows=len(bank.residuals))
    if replay:
        columns += ' sample kind verdict'
        metrics.update(motion_sha256=replay.fingerprint, batches=len(results),
                       comparison=m3_replay.summarize(history, columns.split(), results, rounds))
    if timing:
        columns += ' window_s wait_s decision_s finish_s'
        final = history[mask & (history[:, :, 14] == 1), -1]
        metrics.update(timing=timing, mean_wait_s=float(history[:, :, -3].sum() / results.size),
                       mean_elapsed_s=float(final.mean()), p90_elapsed_s=float(np.percentile(final, 90)))
    np.savez_compressed(output / 'episodes.npz', trace=history, outcomes=results,
                        columns=columns.split())
    if training:
        saved = dict(schema=SCHEMA, actions=ACTIONS, values=q.tolist())
        if contract:
            saved.update(schema=SCHEMA + '-observed', observer=contract)
        write_json(output / 'policy.json', saved)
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
    parser.add_argument('--stress', choices=STRESSES, help='모의 관측과 이동의 교란 조건')
    parser.add_argument('--stress-seed', type=int, default=0, help='목표와 분리한 교란 난수 시드')
    parser.add_argument('--windows', type=Path, help='연속 구간별 M3 관측 오차 다섯 장 묶음')
    parser.add_argument('--observer', choices=OBSERVERS, help='M3 관측 처리 방식')
    parser.add_argument('--timing', choices=('settled', 'rolling'), help='5장 수집 시점과 대기 시간 반영')
    parser.add_argument('--motion-replay', type=Path, help='M3 명령별 측정값과 응답 가정 JSON')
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

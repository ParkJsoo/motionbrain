"""양안 정지 관측 한 건에서 시작하는 가상 집기 직전 경로 탐색. 장치 출력은 없다."""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

from learning.parallel_arm import COUNT, mujoco_model
from learning.autonomous_output import SERVO_MIN, SERVO_MAX

# M5, M4, M3, M2 순. 영상 시작점에 대한 가상 회전 증분이며 PWM과 무관하다.
STEPS = 30
ANGLE_EPS = 1e-5
MOVES = np.vstack([np.zeros(4), np.diag([.4, .9, 3., 3.]), -np.diag([.4, .9, 3., 3.])])
FIXED = (0, 1, 3, 4, 5, 7, 8)
FULL = tuple(range(9))
CASES = (('elbow_only', 0., (0, 7)), ('fixed_shoulder', 0., FIXED),
         ('four_axis', 0., FULL), ('half_fixed', .5, FIXED), ('half_width', .5, FULL),
         ('one_fixed', 1., FIXED), ('one_width', 1., FULL),
         ('one_and_half_fixed', 1.5, FIXED), ('one_and_half', 1.5, FULL),
         ('current_robust', 0., FULL), ('half_robust', .5, FULL))


@dataclass(frozen=True)
class Scene:
    chain: list  # 외부 영상의 어깨, 팔꿈치, 손목, 보이는 턱 끝
    box: list
    shoulder: float
    depth: float
    near: list  # nx, ny, 턱 간격, 좌우 여백, 영상 하단 여유

    def __post_init__(self):
        points = np.asarray(self.chain, dtype=float)
        box, near = np.asarray(self.box, dtype=float), np.asarray(self.near, dtype=float)
        if (points.shape != (4, 2) or box.shape != (4,) or near.shape != (6,)
                or not np.isfinite([*points.flat, *box, *near, self.shoulder, self.depth]).all()
                or np.any(points < 0) or np.any(points >= [1920, 1080])
                or np.any(np.linalg.norm(np.diff(points, axis=0), axis=1) < 100)
                or np.any(box[:2] < 0) or np.any(box[2:] <= 0)
                or np.any(box[:2]+box[2:] > [1920, 1080])
                or not 195 <= self.shoulder <= 219.46 or not 110 <= near[2] <= 145
                or min(near[3:]) < 0 or not 8 <= self.depth-points[-1, 1]+box[1] <= 35):
            raise ValueError('invalid_pick_scene')


class Projection:
    """정지 영상의 링크를 회전시킨다. 원근과 손목 카메라는 국소 근사다."""

    def __init__(self, scene, offset, seed, count):
        self.scene = scene
        rng = np.random.default_rng(seed)
        points = np.tile(np.asarray(scene.chain, dtype=float), (count, 1, 1))
        points += rng.uniform(-1, 1, points.shape) * np.array([8, 20, 30, 1])[:, None]
        self.links = np.diff(points, axis=1)
        self.shift = offset * scene.box[2]
        self.gain = rng.uniform(.88, 1.12, (count, 4))
        # 영상 간 배율과 축별 세로 반응의 불확실성. 실측 신뢰구간이 아니다.
        self.scale = rng.uniform(.45, .65, count)
        self.vertical = rng.uniform(.75, 1.25, (count, 3)) * [.75, -3.5, -1.3]
        self.lateral = rng.uniform([.4, -.5, .15], [.8, .5, .4], (count, 3))
        self.depth_bias = rng.uniform(-2, 2, count)

    def project(self, q):
        # 마지막 두 차원은 장면과 관절이다. 양의 pitch는 외부 영상에서 턱을 올린다.
        yaw = np.deg2rad(q[..., 0])
        angles = np.deg2rad(np.cumsum(q[..., 1:], axis=-1))
        dx, dy = self.links[..., 0], self.links[..., 1]
        c, s = np.cos(angles), np.sin(angles)
        reach = (dx*c - dy*s).sum(-1)
        change_x = reach*np.cos(yaw) - dx.sum(-1)
        change_y = (dx*s + dy*(c-1)).sum(-1)
        f = self.scene
        x, y = f.chain[-1]
        left, top, width, _ = f.box
        nx, ny = f.near[:2]
        return (x-left-width/2-self.shift+change_x, y-top+change_y,
                nx-self.scale*reach*np.sin(yaw)+(self.lateral*q[..., 1:]).sum(-1),
                ny-self.scale*self.shift+(self.vertical*q[..., 1:]).sum(-1),
                f.depth+change_y+self.depth_bias)

    def score(self, path):
        """전체 경로의 관측 이탈과 종점의 깊은 파지 직전 조건을 별도로 센다."""
        sx, sy, nx, ny, depth = self.project(path)
        f = self.scene
        x0, y0, _, left, right, bottom = f.near
        shoulder = path[..., 1]+f.shoulder
        bx, by, width, _ = f.box
        jaw_x = bx+self.shift+width/2+sx
        lost = ((bx+self.shift < 0) | (bx+self.shift+width > 1920)
                | (jaw_x < 0) | (jaw_x >= 1920) | (by+sy < 0) | (by+sy >= 1080)
                | (ny-y0 > bottom-2) | (ny < -40) | (sy < -60) | (left+nx-x0 < 12)
                | (right-nx+x0 < 12) | (depth+4 >= f.box[3])
                | (shoulder < 195-ANGLE_EPS) | (shoulder > 219.46+ANGLE_EPS)
                | (np.abs(path[..., 2:4]) > 30+ANGLE_EPS).any(-1)
                | (np.abs(path[..., 0]) > 3+ANGLE_EPS))
        # 기둥과 겹치는 높이에서 수평으로 지나가는 후보를 제외한다.
        # 엔진의 비구동 축 잔차와 최소 모의 회전(0.352도)을 구분한다.
        turning = np.abs(np.diff(path[..., 0], axis=-2)) > ANGLE_EPS
        swept = (turning & (np.maximum(depth[..., :-1, :], depth[..., 1:, :]) >= 0)).any(-2)
        invalid = lost.any(-2) | swept
        end = np.stack([v[..., -1, :] for v in (sx, sy, nx, ny, depth)], axis=-1)
        lo, hi = [-6, 22, -8, 8, 70], [35, 82, 8, 44, 97]
        error = np.maximum(np.maximum(lo-end, end-hi), 0)
        thick = end[..., 4]-end[..., 1]
        miss = error.sum(-1) + np.maximum(0, np.maximum(8-thick, thick-35))
        return end, invalid, miss


def integrate(steps, projection):
    delta = MOVES[steps][..., None, :] * projection.gain
    return np.concatenate([np.zeros_like(delta[..., :1, :, :]), np.cumsum(delta, axis=-3)], axis=-3)


def weak_up(delta):
    weak = delta.copy()
    weak[..., 2] = np.where(weak[..., 2] > 0, weak[..., 2]/7, weak[..., 2])
    return weak


def cost_per_scene(projection, paths):
    _, invalid, miss = projection.score(paths)
    return miss + 100*invalid + 20*(miss > 0)


def pitch_seeds(projection, menu, robust):
    """회전 없는 종점 격자를 먼저 훑는다. 실제 순서는 중간 상태까지 다시 평가한다."""
    ranges = [np.arange(-limit if axis+5 in menu else 0, (limit if axis+1 in menu else 0)+1)
              for axis, limit in enumerate([0, 22, 10, 10])]
    grid = np.stack(np.meshgrid(*ranges, indexing='ij'), axis=-1).reshape(-1, 4)
    grid = grid[np.abs(grid).sum(-1) <= STEPS]
    final = (grid * MOVES[1:5].diagonal())[:, None, None, :] * projection.gain
    costs = cost_per_scene(projection, final)
    if robust:
        # 격자의 각 축은 한 방향만 쓴다. 반전이 있는 경로는 개별 증분에 적용한다.
        costs = np.maximum(costs, cost_per_scene(projection, weak_up(final)))
    costs = costs.mean(-1)
    for index in np.argsort(costs)[:16]:
        # 여러 관절에서 순차적으로 조금씩 움직이는 초기 경로
        slots = [((i+.5)/abs(n), k+1 if n > 0 else k+5)
                 for k, n in enumerate(grid[index]) for i in range(abs(n))]
        yield [j for _, j in sorted(slots)] + [0]*(STEPS-len(slots))


def search(projection, menu, seed, *, robust=False):
    """교차 엔트로피로 한 장면 묶음에 공통으로 쓸 순서를 고른다."""
    rng = np.random.default_rng(seed)
    choices = np.asarray(menu)
    prob = np.full((STEPS, len(menu)), 1./len(menu))
    best, plan = np.inf, np.zeros(STEPS, dtype=int)
    starters = list(pitch_seeds(projection, menu, robust))
    for iteration in range(16):
        draws = rng.random((COUNT, STEPS, 1))
        index = (draws > prob.cumsum(-1)[None, :, :-1]).sum(-1)
        actions = choices[index]
        keep = [plan] if iteration else [plan, *starters]
        actions[:len(keep)] = keep
        index[:len(keep)] = (choices == actions[:len(keep), :, None]).argmax(-1)
        paths = integrate(actions, projection)
        losses = cost_per_scene(projection, paths)
        if robust:
            increments = np.diff(paths, axis=1, prepend=0.)
            weak = np.cumsum(weak_up(increments), axis=1)
            losses = np.maximum(losses, cost_per_scene(projection, weak))
        cost = losses.mean(-1) + .02*(actions != 0).sum(-1)
        elite = np.argsort(cost)[:12]
        if cost[elite[0]] < best:
            best, plan = cost[elite[0]], actions[elite[0]].copy()
        counts = (index[elite, :, None] == np.arange(len(menu))).sum(0)
        prob = .25*prob + .75*(counts+.05)/(len(elite)+.05*len(menu))
    return plan


def mujoco_replay(deltas):
    from learning.arm_response import _rollout
    model = mujoco_model()
    current = np.zeros((len(deltas), COUNT, 4))
    frames = []
    for step in deltas.swapaxes(0, 1):
        speed = np.zeros((current.size//4, 20, 4))
        speed[:, :10] = np.deg2rad(step.reshape(-1, 1, 4))/(10*model.opt.timestep)
        displacement = _rollout(model, np.deg2rad(current.reshape(-1, 4)), speed, 4)
        current = current + displacement[:, -1].reshape(current.shape)
        frames.append(current)
    return np.stack(frames, axis=1)


def evaluate(engine, output, scene, plans, seed):
    projection = [Projection(scene, offset, seed, COUNT) for _, offset, _ in CASES]
    targets = np.stack([integrate(plan, p) for p, plan in zip(projection, plans)])
    # 동일 경로를 M3 상승만 작게 반응하는 가정으로 다시 시험한다. 재탐색은 하지 않는다.
    delta = np.diff(targets, axis=1)
    delta = np.concatenate([delta, weak_up(delta)])
    targets = np.concatenate([np.zeros_like(delta[:, :1]), np.cumsum(delta, axis=1)], axis=1)
    if engine == 'gazebo':
        from learning.gazebo_parallel_arm import replay_batches
        measured = np.asarray(replay_batches(output, delta))
    elif engine == 'mujoco':
        measured = mujoco_replay(delta)
    else:
        raise ValueError('unknown_engine')
    if measured.shape != targets[:, 1:].shape or not np.isfinite(measured).all():
        raise ValueError('incomplete_engine_readback')
    error = float(np.max(np.abs(measured-targets[:, 1:])))
    if error > .02:
        raise ValueError(f'engine_tracking_error: {error}')
    paths = np.concatenate([targets[:, :1], measured], axis=1)
    cases = {}
    for i, ((name, _, _), p) in enumerate(zip(CASES, projection)):
        end, invalid, miss = p.score(paths[i])
        _, weak_invalid, weak_miss = p.score(paths[i+len(CASES)])
        both = ~invalid & (miss == 0) & ~weak_invalid & (weak_miss == 0)
        angle = scene.shoulder + paths[i, ..., 1]
        in_band = ((angle >= SERVO_MIN-ANGLE_EPS) & (angle <= SERVO_MAX+ANGLE_EPS)).all(axis=0)
        cases[name] = dict(lanes=COUNT, outsidePath=int(invalid.sum()),
                           endpointOnly=int((miss == 0).sum()),
                           bothResponses=int(both.sum()),
                           precloseInServoBand=int((~invalid & (miss == 0) & in_band).sum()),
                           weakElbowUp=int((~weak_invalid & (weak_miss == 0)).sum()),
                           preclose=int((~invalid & (miss == 0)).sum()),
                           medianEnd=np.median(end, axis=0).round(2).tolist())
    np.savez_compressed(output/f'{engine}.npz', paths=paths, targets=targets)
    return dict(maxJointTrackingDeg=error, cases=cases)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--engine', choices=('mujoco', 'gazebo', 'both'), default='both')
    parser.add_argument('--seed', type=int, default=20270101)
    args = parser.parse_args()
    raw = args.scene.read_bytes()
    scene = Scene(**json.loads(raw))
    plans = [search(Projection(scene, offset, args.seed, 20), menu, args.seed,
                    robust=name.endswith('_robust')) for name, offset, menu in CASES]
    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    report = dict(sceneSha256=hashlib.sha256(raw).hexdigest(), seed=args.seed,
                  controlEligible=False, trainingEligible=False, plans=np.asarray(plans).tolist())
    engines = ('mujoco', 'gazebo') if args.engine == 'both' else (args.engine,)
    for engine in engines:
        report[engine] = evaluate(engine, output, scene, plans, args.seed+1)
    result = json.dumps(report, allow_nan=False, indent=2)
    (output/'result.json').write_text(result+'\n')
    print(result)


if __name__ == '__main__':
    main()

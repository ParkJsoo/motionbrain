"""측면 M3 각도와 M4 센서 변화의 명령별 유효 속도 모델 및 병렬 실험.

프로필은 모터별 방향·출력과 필요시 펄스 길이를 구분한다. 입력 각도와
변화량은 도, 시간은 초다. 실제로 움직인 표본만을 대상으로 하므로
무응답 확률, 접촉, 복합 구동, 모터 전류와 제어 안전성을 추정하지 않는다.
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Response:
    origin: float
    rate: float
    slope: float

    def change(self, start, seconds):
        if not (math.isfinite(start) and math.isfinite(seconds) and seconds > 0):
            raise ValueError("invalid start or duration")
        return seconds * (self.rate + self.slope * (start - self.origin))


def calibrate(start, seconds, delta, *, prior=1.0):
    """시간 비례 기준선에서 시작해 자세별 속도 기울기를 축소 추정한다.

    prior=1이면 각도 분산이 있을 때 최소제곱 기울기의 절반을 쓴다.
    학습 세트의 동일 모터·프로필 자료만 전달한다.
    """
    x, t, y = np.asarray([start, seconds, delta], dtype=float)
    if (x.ndim != 1 or len(x) < 2 or not np.isfinite([x, t, y]).all()
            or (t <= 0).any() or not math.isfinite(prior) or prior < 0):
        raise ValueError("invalid calibration samples")
    origin = np.average(x, weights=t*t)
    rate = (t @ y) / (t @ t)
    z = t * (x - origin)
    slope = 0 if z @ z < 1e-10 else z @ (y - t * rate) / ((1 + prior) * (z @ z))
    return Response(float(origin), float(rate), float(slope))


def profiles(records):
    """fit=True인 기록만 보정에 사용한다. 평가용 정답은 읽지 않는다."""
    groups = {}
    for row in records:
        if row["fit"] is True:
            groups.setdefault((row["motor"], row["profile"]), []).append(row)
    return {
        key: calibrate(*([r[k] for r in group] for k in ("start", "seconds", "change")))
        for key, group in groups.items()
    }


def trajectories(initial_deg, axis, seconds, delta_deg, dt):
    """비접촉 단일축 속도 명령을 만든다. 이동은 구간 평균 속도로 근사한다."""
    initial = np.asarray(initial_deg, dtype=float)
    axes = np.asarray(axis)
    durations = np.asarray(seconds, dtype=float)
    delta = np.asarray(delta_deg, dtype=float)
    n = len(initial)
    if (not n or initial.shape != (n, 4) or not np.isfinite(initial).all()
            or any(a.shape != (n,) for a in (axes, durations, delta))
            or axes.dtype.kind not in "iu" or not np.isin(axes, [1, 2]).all()
            or not np.isfinite([durations, delta]).all()
            or not math.isfinite(dt) or dt <= 0 or (durations <= 0).any()
            or (durations / dt > 10000).any()):
        raise ValueError("invalid batch")
    steps = np.maximum(1, np.rint(durations / dt).astype(int))
    speed = np.zeros_like(initial)
    speed[np.arange(n), axes] = np.radians(delta) / (steps * dt)
    return np.radians(initial), speed, steps


def simulate(model, initial_deg, axis, seconds, delta_deg, *, workers=4):
    """독립 초기 상태들을 MuJoCo CPU 작업 스레드에 배분해 종료 각도를 읽는다.

    고정 베이스, 회전 관절 네 개와 같은 순서의 단위 기어 속도 구동기,
    무중력·무접촉 모델을 사용한다. 추정한 변화량은 명령의 적분 목표다.
    """
    start, speed, steps = trajectories(
        initial_deg, axis, seconds, delta_deg, model.opt.timestep
    )
    active = np.arange(steps.max() + 10) < steps[:, None]
    control = active[:, :, None] * speed[:, None, :]
    changes = _rollout(model, start, control, workers)
    # 각 행의 구동 종료 후 10스텝으로 맞춰 다른 행의 길이에 의존하지 않는다.
    return changes[np.arange(len(start)), steps + 9]


def simulate_paths(model, initial_deg, axis, paths_deg, *, workers=4):
    """단일축 누적 변화량을 속도로 바꾸고 각 스텝 종료 시 4축 변화량을 읽는다.

    각 행은 같은 길이이며 첫 열은 시작 후 한 스텝 시점이다. 정지 구간이
    필요하면 마지막 값을 반복한다. 경과 시간의 단위는 모델의 timestep이다.
    """
    paths = np.asarray(paths_deg, dtype=float)
    if (paths.ndim != 2 or not 1 <= paths.shape[1] <= 10000
            or not np.isfinite(paths).all()):
        raise ValueError("invalid paths")
    n, steps = paths.shape
    dt = model.opt.timestep
    start, _, _ = trajectories(initial_deg, axis, np.full(n, dt), np.zeros(n), dt)
    control = np.zeros((n, steps, 4))
    control[np.arange(n), :, axis] = np.radians(np.diff(paths, prepend=0., axis=1)) / dt
    return _rollout(model, start, control, workers)


def _rollout(model, start, control, workers):
    import mujoco as mj
    from mujoco import rollout

    if (model.nq != 4 or model.nv != 4 or model.na or model.nu != 4
            or np.any(model.jnt_type != mj.mjtJoint.mjJNT_HINGE)
            or np.any(model.actuator_trntype != mj.mjtTrn.mjTRN_JOINT)
            or not np.array_equal(model.actuator_trnid[:, 0], np.arange(4))
            or not np.allclose(model.actuator_gear[:, 0], 1)
            or np.any(model.actuator_gaintype != mj.mjtGain.mjGAIN_FIXED)
            or np.any(model.actuator_biastype != mj.mjtBias.mjBIAS_AFFINE)
            or np.any(model.actuator_gainprm[:, 0] <= 0)
            or not np.allclose(model.actuator_biasprm[:, 2], -model.actuator_gainprm[:, 0])
            or np.any(model.actuator_biasprm[:, :2]) or np.any(model.opt.gravity)
            or type(workers) is not int or workers < 1):
        raise ValueError("expected four velocity-controlled hinges")
    n = len(start)
    count = min(n, workers)
    data = [mj.MjData(model) for _ in range(count)]
    state = np.zeros((n, mj.mj_stateSize(model, mj.mjtState.mjSTATE_FULLPHYSICS)))
    state[:, 1:5] = start
    with rollout.Rollout(nthread=count) as runner:
        history, _ = runner.rollout(model, data, state, control)
    if not np.isfinite(history).all() or not (np.diff(history[:, :, 0], axis=1) > 0).all():
        raise RuntimeError("invalid rollout")
    return np.degrees(history[:, :, 1:5] - start[:, None, :])

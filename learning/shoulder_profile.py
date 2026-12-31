"""M4 단일 방향 센서 궤적의 오프라인 재현. 단위는 도와 초다.

각도별 1도 이동 시간을 선형 보간하고 적분해 이동 시간을 구한다.
시작과 종료의 속도 변화는 유한한 램프로 근사한다. 접촉과 토크를
식별하지 않으며 측정 범위 밖에서는 경계 속도를 유지하고 표시한다.
"""

from dataclasses import dataclass, replace

import numpy as np

from .delayed_response import fit_response


def _clock(times, duration, delay, tail, ramp):
    """최대 속도 기준 누적 시간과 그 1차·2차 미분."""
    if not np.isfinite(duration) or duration <= 0:
        raise ValueError("invalid duration")
    edges = np.array([delay, duration + tail]) - ramp / 2
    if edges[0] < 0 or edges[1] <= edges[0]:
        raise ValueError("pulse too short or ramp incompatible with delay")
    phase = times[..., None] - edges
    speed = np.clip(phase / ramp, 0., 1.)
    area = speed * (phase - .5 * ramp * speed)
    accel = ((phase >= 0) & (phase < ramp)) / ramp
    return tuple(v[..., 0] - v[..., 1] for v in (area, speed, accel))


def _integrals(knots, angles):
    """각 보간 기저의 첫 기준점부터의 적분. 양 끝은 상수 연장한다."""
    a = np.asarray(angles, dtype=float)
    w = np.diff(knots)
    length = np.clip(a[..., None] - knots[:-1], 0, w)
    right = .5 * length**2 / w
    result = np.zeros(a.shape + (len(knots),))
    result[..., :-1] = length - right
    result[..., 1:] += right
    result[..., 0] += np.minimum(0, a - knots[0])
    result[..., -1] += np.maximum(0, a - knots[-1])
    return result


@dataclass(frozen=True)
class ShoulderProfile:
    direction: int
    degrees: tuple[float, ...]
    seconds_per_degree: tuple[float, ...]
    duration_range: tuple[float, float]
    delay: float
    tail: float
    ramp: float

    def __post_init__(self):
        if (self.direction not in (-1, 1) or len(self.degrees) < 2
                or len(self.degrees) != len(self.seconds_per_degree)
                or not np.isfinite([*self.degrees, *self.seconds_per_degree,
                                    *self.duration_range, self.delay, self.tail, self.ramp]).all()
                or np.any(np.diff(self.degrees) <= 0)
                or min(self.seconds_per_degree) <= 0
                or len(self.duration_range) != 2 or not 0 < self.duration_range[0] <= self.duration_range[1]
                or self.ramp <= 0 or self.delay < self.ramp / 2):
            raise ValueError("invalid profile")

    def with_sweep(self, times, angles):
        """같은 방향·출력으로 연속 구동한 한 구간에서 속도 곡선을 다시 구한다.

        입력은 출력이 일정한 동안의 센서 시각(초)과 각도(도)다. 호출자가
        단일축 출력 이력과 센서 상태를 확인하고 가감속·정지 표본을 뺀다.
        각 구간의 1도 이동 시간을 각도 중점에 배치하고 양 끝은 가장 가까운
        구간값을 쓴다. 여러 날의 속도를 이어 붙이지 않고 전 구간을 교체한다.
        기존 명령 지연·가감속과 명령 길이의 검증 범위는 그대로 둔다.
        """
        t = np.asarray(times, dtype=float)
        a = np.asarray(angles, dtype=float)
        if (t.ndim != 1 or a.shape != t.shape or len(t) < 3
                or not np.isfinite(t).all() or not np.isfinite(a).all()):
            raise ValueError("invalid sweep samples")
        dt = np.diff(t)
        travel = self.direction * np.diff(a)
        if np.any(dt <= 0) or np.any(travel <= 0):
            raise ValueError("sweep must advance in time and direction")
        density = dt / travel
        knots = np.r_[a[0], (a[1:] + a[:-1]) / 2, a[-1]]
        values = np.r_[density[0], density, density[-1]]
        return replace(self, degrees=tuple(knots[::self.direction]),
                       seconds_per_degree=tuple(values[::self.direction]))

    def predict(self, start, duration, times):
        """각도·속도·가속도 배열과 추정 범위 표시를 반환한다.

        시간은 명령 시작 기준이다. 가속도는 구간 내부의 모델 미분값이며
        구간 경계에서 불연속일 수 있다. 실제 센서로 측정한 가속도가 아니다.
        """
        times = np.asarray(times, dtype=float)
        if not np.isfinite(start) or not np.isfinite(times).all():
            raise ValueError("invalid observation")
        area, gain, acceleration = _clock(times, duration, self.delay, self.tail, self.ramp)
        return self._trajectory(start, duration, area, gain, acceleration)

    def _trajectory(self, start, duration, area, gain, acceleration):
        """유효 구동 시간과 그 미분값을 각도·속도·가속도로 변환한다."""
        x = np.asarray(self.degrees)
        s = np.asarray(self.seconds_per_degree)
        clock = _integrals(x, x) @ s
        target = _integrals(x, start) @ s + self.direction * area
        idx = np.searchsorted(clock, target, side="right") - 1
        base = np.clip(idx, 0, len(x) - 1)
        slope = np.diff(s) / np.diff(x)
        gradient = np.where((idx < 0) | (idx >= len(slope)), 0,
                            slope[np.clip(idx, 0, len(slope) - 1)])
        dt = target - clock[base]
        # 구간별 이차식의 양의 시간 밀도 해. 기울기 0에서도 같은 식을 쓴다.
        density = np.sqrt(s[base]**2 + 2 * gradient * dt)
        angle = x[base] + 2 * dt / (s[base] + density)
        velocity = self.direction * gain / density
        accel = (self.direction * acceleration - gradient * velocity**2) / density
        outside = ((angle < x[0]) | (angle > x[-1]) | (start < x[0]) | (start > x[-1])
                   | (duration < self.duration_range[0]) | (duration > self.duration_range[1]))
        return angle, velocity, accel, outside


def fit_shoulder(records, *, bands=4, shrinkage=.25, ramp=.30):
    """같은 출력·방향의 (시작 센서각, Trace) 학습 쌍만 받는다.

    각 동작의 경로와 최종 변화에 절반씩 가중한다. 시간 밀도는 전체 평균
    쪽으로 정규화하고 희박한 구간에서 평균의 0.5~2배로 제한한다.
    """
    records = list(records)
    if (type(bands) is not int or not 1 <= bands <= 64
            or not np.isfinite(shrinkage) or shrinkage <= 0
            or not np.isfinite(ramp) or ramp <= 0):
        raise ValueError("invalid fit parameters")
    starts = np.asarray([a for a, _ in records], dtype=float)
    traces = [tr for _, tr in records]
    if starts.ndim != 1 or not np.isfinite(starts).all():
        raise ValueError("invalid start angles")
    timing = fit_response(traces, load=False, reversal=False)
    direction = int(np.sign(timing.rate))
    ends = starts + np.array([v.final for v in traces])
    knots = np.linspace(min(starts.min(), ends.min()), max(starts.max(), ends.max()), bands + 1)
    durations = [v.motion.duration for v in traces]
    lhs, rhs = [], []
    for start, v in zip(starts, traces):
        duration = v.motion.duration
        times = np.r_[v.times, duration + timing.tail + ramp]
        target, _, _ = _clock(times, duration, timing.delay, timing.tail, ramp)
        dx = _integrals(knots, start + np.r_[v.changes, v.final]) - _integrals(knots, start)
        weight = np.r_[np.full(len(v.times), 1 / np.sqrt(len(v.times))), 1.]
        lhs.append(direction * dx * weight[:, None])
        rhs.append(target * weight)
    design, observed = np.vstack(lhs), np.concatenate(rhs)
    travel = design.sum(axis=1)
    mean = travel @ observed / (travel @ travel)
    strength = shrinkage * np.sum(design**2) / len(knots)
    s = np.linalg.solve(design.T @ design + strength * np.eye(len(knots)),
                        design.T @ observed + strength * mean)
    s = np.clip(s, mean / 2, mean * 2)
    return ShoulderProfile(direction, tuple(knots), tuple(s), (min(durations), max(durations)),
                           timing.delay, timing.tail, ramp)

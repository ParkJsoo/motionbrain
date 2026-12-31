"""단일축의 관측 지연·종료 지연과 방향 전환·자세에 따른 이동량을 추정한다.

같은 축, 방향, 출력, 관측 구도별로 따로 적합한다. 이동이 확인된
동작만 대상으로 하며 유격이나 토크를 직접 측정하지 않는다.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Motion:
    """시간 단위는 초, 각도는 도. moment는 시작 자세의 무차원 모멘트 암."""

    duration: float
    moment: float
    reversed: bool | None

    def __post_init__(self):
        if (not np.isfinite(self.duration) or self.duration <= 0
                or not -1 <= self.moment <= 1
                or (self.reversed is not None and type(self.reversed) is not bool)):
            raise ValueError("invalid motion")


@dataclass(frozen=True)
class Trace:
    """명령 시점 기준 경과 시간과 시작점 대비 각도 변화, 정지 후 변화량."""

    motion: Motion
    times: tuple[float, ...]
    changes: tuple[float, ...]
    final: float

    def __post_init__(self):
        if (len(self.times) < 2 or len(self.changes) != len(self.times)
                or not np.isfinite([self.times, self.changes]).all()
                or np.any(np.diff(self.times) <= 0)
                or not np.isfinite(self.final) or self.final == 0):
            raise ValueError("invalid trace")


@dataclass(frozen=True)
class DelayedResponse:
    delay: float
    tail: float
    rate: float
    mean_moment: float
    load_slope: float
    reversal_rate: float
    lost_degrees: float

    def endpoint(self, motion):
        deviation = motion.moment - self.mean_moment
        reversal = 0 if motion.reversed is None else motion.reversed - self.reversal_rate
        speed = abs(self.rate) + self.load_slope * deviation
        distance = speed * motion.duration - reversal * self.lost_degrees
        return np.sign(self.rate) * max(0.0, distance)

    def curve(self, motion, times):
        """분수 스텝 경계에서도 이동량이 보존되는 구간 평균 속도 근사."""
        span = motion.duration + self.tail - self.delay
        if span <= 0:
            raise ValueError("duration outside fitted response")
        phase = np.clip((np.asarray(times) - self.delay) / span, 0, 1)
        return self.endpoint(motion) * phase


def _timing(traces):
    # 동작마다 같은 가중치를 주고, 영상 또는 센서가 확인한 위치로 적합한다.
    grid = np.arange(0, 1.001, 0.025)
    onset, tail = np.meshgrid(grid, grid)
    loss = np.zeros_like(onset)
    for trace in traces:
        span = trace.motion.duration + tail - onset
        elapsed = np.asarray(trace.times)[:, None, None] - onset
        fraction = np.clip(elapsed / np.maximum(span, 1e-6), 0, 1)
        observed = np.asarray(trace.changes)[:, None, None] / trace.final
        loss += np.abs(fraction - observed).mean(axis=0)
        loss[span <= 0] = np.inf
    valid = loss[np.isfinite(loss)]
    if not valid.size or np.ptp(valid) <= 1e-10:
        raise ValueError("no timing evidence")
    best = np.unravel_index(np.argmin(loss), loss.shape)
    return float(onset[best]), float(tail[best])


def fit_response(traces, *, load=True, reversal=True):
    """명령별 속도 기준에서 자세·반전 잔차를 추정한다.

    방향 전환 여부가 불명확하면 평균 효과를 사용한다. 같은 방향과
    반대 방향이 모두 관측된 경우만 이동 손실을 허용한다. 각 설명 변수의
    제곱합만큼 정규화 페널티를 주어 작은 표본에서의 기울기를 줄인다.
    """
    if len(traces) < 2:
        raise ValueError("need two or more traces")
    y = np.array([v.final for v in traces], dtype=float)
    if not (np.sign(y) == np.sign(y[0])).all():
        raise ValueError("split directions before fitting")
    delay, tail = _timing(traces)
    t = np.array([v.motion.duration for v in traces])
    moment = np.array([v.motion.moment for v in traces])
    mean = np.average(moment, weights=t ** 2)
    rate = (t @ y) / (t @ t)
    residual = abs(y) - t * abs(rate)
    reverse = np.array([v.motion.reversed for v in traces], dtype=float)
    known = np.isfinite(reverse)
    frequency = np.average(reverse[known], weights=t[known]) if known.any() else 0.0
    features = np.column_stack((
        t * (moment - mean) * load,
        np.where(known, frequency - reverse, 0.0) * reversal,
    ))
    gram = features.T @ features
    penalty = np.diag(np.maximum(gram.diagonal(), 1e-10))
    slope, loss = np.linalg.solve(gram + penalty, features.T @ residual)
    if loss < 0:
        loss = 0.0
        slope = features[:, 0] @ residual / (gram[0, 0] + penalty[0, 0])
    return DelayedResponse(delay, tail, float(rate), float(mean), float(slope),
                           float(frequency), float(loss))

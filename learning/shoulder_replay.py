"""기록된 AS5600 초기 속도로 M4의 남은 경로만 보정하는 오프라인 재생."""

from dataclasses import dataclass

import numpy as np

from .shoulder_profile import ShoulderProfile, _clock, _integrals


@dataclass(frozen=True)
class Reading:
    """한 명령에서 얻은 센서 표본. 시간 단위는 초다.

    measured는 센서의 단조 시각, received는 명령 이후 호스트 수신 시각,
    age_bound는 수신 당시 센서 나이의 상한이다. valid는 수집 단계에서
    부팅·단일축·동일 출력 구간과 AS5600 상태를 확인한 결과다.
    """
    measured: float
    received: float
    age_bound: float
    angle: float
    valid: bool


@dataclass(frozen=True)
class Replay:
    angle: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    outside: np.ndarray
    rate_ratio: float
    reason: str


def _early_rate(profile, readings, cutoff):
    # 이 기록의 약 1초 간격 상태 조회에 맞춘 분석 기준. 장비 제어에는 쓰지 않는다.
    samples = []
    last = None
    for r in readings:
        if not np.isfinite(r.received):
            return 1., "invalid"
        if r.received > cutoff:
            continue
        if (r.valid is not True or not np.isfinite([r.measured, r.angle, r.age_bound]).all()
                or not 0 <= r.age_bound <= .25 or r.received < r.age_bound):
            return 1., "invalid"
        if last is not None and (r.measured <= last.measured or r.received <= last.received):
            return 1., "order"
        last = r
        if r.received - r.age_bound >= profile.delay + profile.ramp / 2:
            samples.append(r)
    if len(samples) < 3:
        return 1., "insufficient"
    t = np.array([r.measured for r in samples])
    a = np.array([r.angle for r in samples])
    span = t[-1] - t[0]
    if (cutoff - samples[-1].received + samples[-1].age_bound > 1.25
            or np.any(np.diff(t) > 1.25) or span < 1.):
        return 1., "timing"
    # 센서→호스트 시계 오프셋이 모든 수신 구간에 동시에 들어가야 한다.
    earliest = max(r.received - r.age_bound - r.measured for r in samples)
    latest = min(r.received - r.measured for r in samples)
    if earliest > latest + 1e-9:
        return 1., "timing"
    if (np.any(profile.direction * np.diff(a) <= 0) or abs(a[-1] - a[0]) < .5
            or a.min() < profile.degrees[0] or a.max() > profile.degrees[-1]):
        return 1., "unsupported"
    # 관측 구간을 기준 모델로 통과하는 데 필요한 시간 / 센서 경과 시간.
    clock = _integrals(np.asarray(profile.degrees), a) @ profile.seconds_per_degree
    t = t - t[0]
    centered = t - t.mean()
    ratio = profile.direction * (centered @ (clock - clock.mean())) / (centered @ centered)
    return float(np.clip(ratio, .75, 4 / 3)), "applied"


def replay_early(profile: ShoulderProfile, start, duration, times, readings, *, cutoff=4.25):
    """초기 관측으로 한 번 보정한다. 수신 기한 전의 재생 궤적은 그대로 둔다.

    duration은 재생할 명령 길이다. cutoff 시점까지 수신된 같은 명령의
    표본만 사용한다. 정보가 부족하거나 이미 감속 중이면 기존 곡선을 쓴다.
    """
    times = np.asarray(times, dtype=float)
    if (not np.isfinite([start, cutoff]).all() or cutoff <= 0
            or not np.isfinite(times).all()):
        raise ValueError("invalid replay")
    area, gain, acc = _clock(times, duration, profile.delay, profile.tail, profile.ramp)
    if (cutoff < profile.delay + profile.ramp / 2
            or cutoff >= min(duration, duration + profile.tail - profile.ramp / 2)):
        return Replay(*profile.predict(start, duration, times), 1., "short")
    ratio, reason = _early_rate(profile, readings, cutoff)
    if reason != "applied":
        return Replay(*profile.predict(start, duration, times), ratio, reason)

    # 유효 시간 위에서 속도 배율을 선형으로 바꾼다. 감속 램프와 정지 시각은 보존한다.
    elapsed = np.where(times <= cutoff, 0., np.maximum(area - (cutoff - profile.delay), 0.))
    fraction = np.clip(elapsed / profile.ramp, 0., 1.)
    factor = 1 + (ratio - 1) * fraction
    corrected = area + (ratio - 1) * fraction * (elapsed - profile.ramp * fraction / 2)
    slope = np.where((elapsed > 0) & (elapsed < profile.ramp), (ratio - 1) / profile.ramp, 0.)
    curve = profile._trajectory(start, duration, corrected, gain * factor,
                                acc * factor + slope * gain**2)
    return Replay(*curve, ratio, reason)

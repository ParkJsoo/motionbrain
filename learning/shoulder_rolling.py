"""M4 오프라인 재생 중 수신된 AS5600 표본으로 이후 속도를 갱신한다."""

from dataclasses import dataclass

import numpy as np

from .shoulder_profile import ShoulderProfile, _clock, _integrals
from .shoulder_replay import Reading


@dataclass(frozen=True)
class RateChange:
    received: float
    reason: str
    position: float  # 기준 속도로 환산한 누적 구동 시간
    initial: float
    target: float
    extrapolated: bool = False
    forecast_span: float = 0.


@dataclass(frozen=True)
class RollingReplay:
    angle: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    outside: np.ndarray
    changes: tuple[RateChange, ...]


def _advance(dt, initial, target, ramp):
    """직전 램프가 끝나기 전에 다음 표본이 들어와도 위치와 속도를 연결한다."""
    f = np.clip(dt / ramp, 0., 1.)
    delta = target - initial
    distance = initial * dt + delta * f * (dt - .5 * ramp * f)
    speed = initial + delta * f
    slope = np.where((dt > 0) & (dt < ramp), delta / ramp, 0.)
    return distance, speed, slope


def _rate(profile, start, samples, position, offset):
    angles = np.array([r.angle for r in samples])
    t = np.array([r.measured for r in samples])
    if np.any(profile.direction * np.diff(angles) <= 0):
        return None
    if t[-1] - t[0] < 1. or abs(angles[-1] - angles[0]) < .5:
        return None
    knots = np.asarray(profile.degrees)
    delta = _integrals(knots, angles) - _integrals(knots, start)
    progress = profile.direction * (delta @ profile.seconds_per_degree)
    if progress[0] < 0:
        return None
    rate = (progress[-1] - progress[0]) / (t[-1] - t[0])
    # 공통 오프셋 구간의 중점으로 마지막 측정에서 수신까지의 이동을 근사한다.
    lag = samples[-1].received - t[-1] - offset
    residual = progress[-1] + rate * lag - position
    # 누적 위치 오차의 회복은 관측 속도의 절반 이내로 제한한다.
    target = rate + np.clip(residual / 1.25, -.5 * rate, .5 * rate)
    outside = bool(angles.min() < knots[0] or angles.max() > knots[-1])
    return float(np.clip(target, .5, 4.)), outside


def _forecast(profile, start, samples, position, initial, mode):
    """보정 범위를 벗어나 경계 속도만 남은 구간에서만 새 추세를 사용한다."""
    if mode == "profile" or len(samples) < 6:
        return None
    direction = profile.direction
    knots = np.asarray(profile.degrees)
    edge = knots[-1] if direction > 0 else knots[0]
    boundary = direction * ((_integrals(knots, edge) - _integrals(knots, start))
                            @ profile.seconds_per_degree)
    if position < boundary or direction * (samples[-1].angle - edge) <= 0:
        return None

    angles = direction * np.array([r.angle for r in samples])
    times = np.array([r.measured for r in samples])
    distance = np.diff(angles)
    if np.any(distance < .5):
        return None
    speed = distance / np.diff(times)
    mid = (angles[1:] + angles[:-1]) / 2
    i, j = np.triu_indices(len(mid), 1)
    # 속도-각도 기울기의 중앙값. 한 구간의 센서 잡음에 덜 민감하다.
    gradient = np.median((speed[j] - speed[i]) / (mid[j] - mid[i]))
    span = float(times[-1] - times[0])
    # dv/d각도 = k 이면 dv/d시간 = k*v 이다. 경계 밖에서는 기준 속도가
    # 일정하므로 배율에도 같은 관계가 성립한다. 한 관측 구간만큼만 가감속한다.
    change = 0. if mode == "coast" else np.clip(gradient * span, -np.log(2.), np.log(2.))
    target = float(np.clip(initial * np.exp(change), .5, 4.))
    return target, span


def _project(dt, initial, target, span):
    """속도 추세를 적분한 뒤 같은 길이의 구간에서 마지막 속도를 유지한다."""
    k = np.log(target / initial) / span
    elapsed = np.minimum(dt, span)
    distance = initial * np.divide(np.expm1(k * elapsed), k,
                                  out=np.array(elapsed, dtype=float), where=k != 0)
    speed = initial * np.exp(k * elapsed)
    return distance + target * (dt - elapsed), speed, np.where(dt < span, k * speed, 0.)


def _changes(profile, start, readings, horizon, stop, gap_mode):
    changes = []
    window = []
    expiry = None
    forecast_end = None
    prior = None
    last_angle = None
    last_measured = -np.inf
    low, high = -np.inf, np.inf

    def state(at):
        if not changes:
            return at - profile.delay, 1.
        last = changes[-1]
        dt = at - last.received
        if last.forecast_span:
            dx, speed, _ = _project(dt, last.initial, last.target, last.forecast_span)
        else:
            dx, speed, _ = _advance(dt, last.initial, last.target, profile.ramp)
        return float(last.position + dx), float(speed)

    def reset(at, reason):
        nonlocal expiry, forecast_end
        if expiry is not None or forecast_end is not None:
            changes.append(RateChange(at, reason, *state(at), 1.))
        expiry = forecast_end = None
        window.clear()

    def advance_deadlines(until):
        nonlocal expiry, forecast_end
        if expiry is not None and expiry <= until and expiry < stop:
            position, initial = state(expiry)
            forecast = _forecast(profile, start, window, position, initial, gap_mode)
            if forecast is None:
                reset(expiry, "stale")
            else:
                target, span = forecast
                changes.append(RateChange(expiry, gap_mode, position, initial, target, True, span))
                forecast_end = expiry + 2 * span
                expiry = None
                window.clear()
        if forecast_end is not None and forecast_end <= until and forecast_end < stop:
            reset(forecast_end, "limit")

    for r in readings:
        if not isinstance(r, Reading) or not np.isfinite(r.received) or r.received < 0:
            raise ValueError("invalid receipt time")
        if r.received > horizon or r.received >= stop:
            continue
        if prior is not None and r.received < prior:
            raise ValueError("readings must be in receipt order")
        duplicate = prior == r.received
        prior = r.received
        advance_deadlines(r.received)
        if (duplicate or r.valid is not True
                or not np.isfinite([r.measured, r.angle, r.age_bound]).all()
                or not 0 <= r.age_bound <= .25 or not 0 <= r.angle < 360
                or r.received - r.age_bound < profile.delay + profile.ramp / 2):
            reset(r.received, "invalid")
            continue
        # 신선한 표본을 다시 모을 때도 같은 부팅의 시각 순서와 시계 차는 유지한다.
        earliest = max(low, r.received - r.age_bound - r.measured)
        latest = min(high, r.received - r.measured)
        if r.measured <= last_measured or earliest > latest + 1e-9:
            reset(r.received, "clock")
            continue
        last_measured, low, high = r.measured, earliest, latest
        if forecast_end is not None and profile.direction * (r.angle - last_angle) <= 0:
            reset(r.received, "order_or_stop")
            continue
        last_angle = r.angle
        if window:
            dt = r.measured - window[-1].measured
            if profile.direction * (r.angle - window[-1].angle) <= 0:
                reset(r.received, "order_or_stop")
                continue
            if dt > 1.25 or r.received - window[-1].received > 1.25:
                reset(r.received, "gap")
        window.append(r)
        if len(window) < 3:
            continue
        # 속도 보정에는 최근 3점, 수신 중단 시 가속 추정에는 6점을 쓴다.
        window = window[-6:]
        position, initial = state(r.received)
        result = _rate(profile, start, window[-3:], position, (low + high) / 2)
        if result is None:
            reset(r.received, "inconsistent")
            continue
        target, outside = result
        changes.append(RateChange(r.received, "update", position, initial, target, outside))
        expiry = r.received + 1.25 - r.age_bound
        forecast_end = None
    advance_deadlines(horizon)
    return tuple(changes)


def replay_rolling(profile: ShoulderProfile, start, duration, times, readings, *, gap_mode="profile"):
    """수신 순서로 주어진 한 명령의 잔여 궤적을 보정한다. 단위는 초·도다.

    Reading.valid는 호출자가 동일 부팅, 단일축, 일정한 PWM과 센서 상태를
    확인한 결과다. 명령 해제 및 감속 개시 이후 표본은 쓰지 않는다.
    기본 profile은 수신 중단 시 기준 속도로 복귀한다. 보정 각도 밖에서
    trend는 최근 6점의 각도별 속도 변화를, coast는 직전 재생 속도를
    사용한다. 관측 시간 폭의 두 배가 지나면 기준 속도로 복귀한다.
    보정 배율과 시간 한도는 저장 기록 분석용이며 실물 출력에 쓰지 않는다.
    """
    if gap_mode not in ("profile", "coast", "trend"):
        raise ValueError("invalid gap mode")
    times = np.asarray(times, dtype=float)
    if not np.isfinite(start) or not np.isfinite(times).all():
        raise ValueError("invalid observation")
    area, gain, accel = _clock(times, duration, profile.delay, profile.tail, profile.ramp)
    stop = min(duration, duration + profile.tail - profile.ramp / 2)
    changes = _changes(profile, start, readings, times.max(initial=0.), stop, gap_mode)
    if not changes:
        return RollingReplay(*profile._trajectory(start, duration, area, gain, accel), changes)

    # 수신 순간까지는 직전 곡선이다. 각 구간을 독립적으로 계산해 재생 간격에
    # 따라 누적 이동량이 달라지지 않게 한다.
    knots = np.array([c.received for c in changes])
    idx = np.searchsorted(knots, times, side="left") - 1
    pos, v0, v1 = np.array([(c.position, c.initial, c.target) for c in changes]).T
    dt = np.maximum(area - (knots[idx] - profile.delay), 0.)
    dx, speed, slope = _advance(dt, v0[idx], v1[idx], profile.ramp)
    spans = np.array([c.forecast_span for c in changes])[idx]
    forecast = (idx >= 0) & (spans > 0)
    if forecast.any():
        projected = _project(dt, v0[idx], v1[idx], np.where(forecast, spans, 1.))
        dx, speed, slope = (np.where(forecast, u, v)
                            for u, v in zip(projected, (dx, speed, slope)))
    corrected = np.where(idx < 0, area, pos[idx] + dx)
    velocity = np.where(idx < 0, gain, gain * speed)
    acceleration = np.where(idx < 0, accel, accel * speed + slope * gain**2)
    a, v, g, outside = profile._trajectory(start, duration, corrected, velocity, acceleration)
    extrapolated = np.logical_or.accumulate([c.extrapolated for c in changes])
    return RollingReplay(a, v, g, outside | ((idx >= 0) & extrapolated[idx]), changes)

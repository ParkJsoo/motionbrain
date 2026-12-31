"""M4 구동 전 정지각 예측. 실물 명령을 보내지 않는 오프라인 모델이다.

지정 시간 펄스의 백분율과 수동 버튼의 속도 설정은 출력 계약이 다르다.
펄스의 관측 종점과 버튼을 일정 시간 누른다는 가정의 예측을 분리한다.
"""

from dataclasses import dataclass, replace

import numpy as np

from .shoulder_context import ContextModel, PoseRateModel, ShoulderContext
from .shoulder_profile import _clock, _integrals
from .shoulder_rolling import _project


@dataclass(frozen=True)
class Pulse:
    direction: int
    percent: int
    duration_ms: int

    def __post_init__(self):
        if (type(self.direction) is not int or self.direction not in (-1, 1)
                or type(self.percent) is not int or not 1 <= self.percent <= 100
                or type(self.duration_ms) is not int or self.duration_ms <= 0):
            raise ValueError("invalid planned pulse")


@dataclass(frozen=True)
class StopEstimate:
    degrees: float
    command_only_degrees: float
    outside: bool


@dataclass(frozen=True)
class PulseModel:
    """한 장착·출력 계약의 한 방향만 적합한다. 입력은 시작 센서각과 예정 펄스다."""
    direction: int
    # 명령, 시작각 하한·상한·중앙값, 방향 기준 이동량 중앙값
    groups: tuple
    slope: float

    def predict(self, start_deg, command: Pulse):
        if not np.isfinite(start_deg) or not 0 <= start_deg < 360:
            raise ValueError("invalid start")
        for key, low, high, center, travel in self.groups:
            if key != command:
                continue
            # 명령별로 관측한 시작각 범위 밖은 경계값으로 제한하고 표시한다.
            correction = self.slope * (np.clip(start_deg, low, high) - center)
            adjusted = travel + np.clip(correction, -.5 * travel, .5 * travel)
            return StopEstimate(float(start_deg + self.direction * adjusted),
                                float(start_deg + self.direction * travel),
                                not low <= start_deg <= high)
        raise ValueError("pulse not calibrated")


def fit_pulses(records):
    """같은 조건의 (예정 펄스, 시작각, 정지각) 중 움직임이 확인된 자료만 받는다."""
    groups = {}
    direction = None
    for command, start, end in records:
        if (not isinstance(command, Pulse) or direction not in (None, command.direction)
                or not 0 <= start < 360 or not 0 <= end < 360
                or command.direction * (end - start) < .5):
            raise ValueError("invalid pulse calibration")
        direction = command.direction
        groups.setdefault(command, []).append((start, direction * (end - start)))
    if not groups:
        raise ValueError("no pulse calibration")
    params = []
    numerator = denominator = 0.
    for command, points in groups.items():
        x, y = np.asarray(points).T
        center, travel = np.median(x), np.median(y)
        params.append((command, x.min(), x.max(), center, travel))
        # 명령 사이의 이동량 차이를 빼고 같은 명령 안의 시작각 효과만 합친다.
        if len(points) >= 3:
            numerator += (x - center) @ (y - travel)
            denominator += (x - center) @ (x - center)
    return PulseModel(direction, tuple(params), float(numerator / denominator) if denominator else 0.)


@dataclass(frozen=True)
class HoldEstimate:
    trajectory: np.ndarray
    stop_deg: float
    outside: bool
    context_used: tuple[bool, bool, bool]
    nearby_samples: int = 0


@dataclass(frozen=True)
class EdgeTrend:
    """같은 장착·출력에서 얻은 경계 밖 속도 변화율. 방향 기준 각도당 속도 변화다."""
    direction: int
    edge: float
    slope: float

    def __post_init__(self):
        if (self.direction not in (-1, 1) or not 0 <= self.edge < 360
                or not np.isfinite(self.slope)):
            raise ValueError("invalid edge trend")

    @classmethod
    def from_sweep(cls, profile, times, angles):
        """기존 측정 범위를 지난 단일축 정속 출력 구간만 쓴다.

        호출자가 센서와 출력 이력, 표본 연속성을 확인하고 가감속·정지와
        평가 구간을 제외한다. 시간은 센서 측정 시각(초), 각도는 도 단위다.
        """
        sign = profile.direction
        edge = profile.degrees[-1 if sign > 0 else 0]
        t, a = np.asarray(times, dtype=float), np.asarray(angles, dtype=float)
        if (t.ndim != 1 or a.shape != t.shape or len(t) < 6
                or not np.isfinite([t, a]).all() or np.any(np.diff(t) <= 0)
                or np.any((a < 0) | (a >= 360)) or sign * (a[0] - edge) <= 0
                or np.any(sign * np.diff(a) < .5)):
            raise ValueError("invalid out-of-range sweep")
        # 시간별 속도의 절대값은 옮기지 않는다. 구간 중점 사이 기울기의
        # 중앙값으로 같은 출력에서도 자세에 따라 달라지는 속도를 근사한다.
        speed = sign * np.diff(a) / np.diff(t)
        mid = sign * (a[1:] + a[:-1]) / 2
        i, j = np.triu_indices(len(mid), 1)
        slope = np.median((speed[j] - speed[i]) / (mid[j] - mid[i]))
        return cls(sign, edge, float(slope))

    def distance(self, elapsed, speed, offset, span):
        # dv/d각도 = slope. 처음 한계 배율에 도달한 뒤에는 그 속도를 유지한다.
        # 경계 밖에서 시작할 때도 같은 각도에서 같은 속도로 이어진다.
        k = self.slope
        if k == 0:
            return speed * elapsed
        target = speed * np.exp(np.clip(k * span, -np.log(2.), np.log(2.)))
        initial = speed + k * offset
        if (initial - target) * np.sign(k) >= -1e-12 * speed:
            return target * elapsed
        remaining = np.log(target / initial) / k
        return _project(elapsed, initial, target, remaining)[0]


def fit_hold_band(model: ContextModel, scene: ShoulderContext, entry_deg, times, angles):
    """일정 출력으로 경계를 통과한 한 기록에서 별도 모델과 경계 밖 추세를 구한다.

    시간은 센서 측정 시각(초), 각도는 도 단위다. 호출자가 장착·출력·사전 자세,
    표본 연속성, 가감속과 정지 표본 제외를 확인한다. 같은 기록을 독립 평가에
    쓰지 않는다. 반환한 모델과 추세를 함께 plan_hold에 전달한다.
    """
    base = model.base
    sign = base.direction
    knots = sign * np.asarray(base.degrees)[::sign]
    density = np.asarray(base.seconds_per_degree)[::sign]
    t = np.asarray(times, dtype=float)
    a = sign * np.asarray(angles, dtype=float)
    entry = sign * entry_deg
    edge = knots[-1]
    if (t.ndim != 1 or a.shape != t.shape or len(t) == 0
            or not np.isfinite([t, a]).all() or np.any(np.diff(t) <= 0)
            or np.any((sign * a < 0) | (sign * a >= 360)) or np.any(np.diff(a) < .5)
            or not knots[0] < entry < edge or a[0] > entry):
        raise ValueError("invalid band sweep")
    after = a > edge
    trend = EdgeTrend.from_sweep(base, t[after], sign * a[after])
    inside = (a >= entry) & (a <= edge)
    if inside.sum() < 3:
        raise ValueError("insufficient band samples")

    # 진입 속도는 원래 곡선에서, 출구 속도는 경계를 완전히 지난 첫 구간에서 얻는다.
    # 영상 조건에 따른 배율은 예측 시 한 번만 적용하도록 기준 밀도로 환산한다.
    conditioned, _ = model.condition(scene)
    gain = base.seconds_per_degree[0] / conditioned.seconds_per_degree[0]
    elapsed = np.interp(edge, a, t) - np.interp(entry, a, t)
    exit_density = np.diff(t[after][:2])[0] / np.diff(a[after][:2])[0]
    mid = (a[inside][1:] + a[inside][:-1]) / 2
    x = np.r_[entry, mid, edge]
    s = np.r_[np.interp(entry, knots, density),
              gain * np.diff(t[inside]) / np.diff(a[inside]), gain * exit_density]
    # 양 끝의 속도를 유지하면서 시간 밀도의 적분을 실측 통과 시간에 맞춘다.
    weights = _integrals(x, edge)
    available = gain * elapsed - weights[0] * s[0] - weights[-1] * s[-1]
    if available <= 0:
        raise ValueError("incompatible boundary speeds")
    s[1:-1] *= available / (weights[1:-1] @ s[1:-1])
    keep = knots < entry
    calibrated = replace(base, degrees=tuple(sign * np.r_[knots[keep], x][::sign]),
                         seconds_per_degree=tuple(np.r_[density[keep], s][::sign]))
    return replace(model, base=calibrated), trend


def plan_hold(model: ContextModel | PoseRateModel, start_deg, scene: ShoulderContext, planned_seconds, times,
              *, trend: EdgeTrend | None = None):
    """모델을 적합한 수동 속도 설정에서 가정한 누름 시간으로 궤적과 종점을 예측한다.

    구동 후 수신값을 사용하지 않는다. 보정 범위를 지나면 훈련된 각도별 속도의
    전체 기울기 또는 미리 지정한 경계 밖 추세를 적용한다. 추세를 사용해도 경계 밖은
    외삽으로 표시한다. 가감속은 훈련 명령의 최대 길이까지, 속도 변화는
    경계 속도의 0.5~2배로 제한한다. 실제 관절 한계나 정지 보장은 제공하지 않는다.
    """
    if (not np.isfinite(start_deg) or not 0 <= start_deg < 360
            or not np.isfinite(planned_seconds) or planned_seconds <= 0):
        raise ValueError("invalid hold plan")
    if isinstance(model, PoseRateModel):
        profile, used, nearby = model.condition_at(start_deg, scene)
    else:
        profile, used = model.condition(scene)
        nearby = 0
    t = np.asarray(times, dtype=float)
    if not np.isfinite(t).all():
        raise ValueError("invalid sample times")
    # 표본 배열의 길이와 무관하게 정지 램프가 끝난 지점도 계산한다.
    stop = planned_seconds + profile.tail + profile.ramp
    grid = np.append(t.ravel(), stop)
    area, velocity, acc = _clock(grid, planned_seconds, profile.delay, profile.tail, profile.ramp)
    angle, _, _, outside = profile._trajectory(start_deg, planned_seconds, area, velocity, acc)
    direction = profile.direction
    knots = np.asarray(profile.degrees)
    density = np.asarray(profile.seconds_per_degree)
    edge = -1 if direction > 0 else 0
    # 진행 방향의 경계를 이미 지났다면 현재 시작각에서부터 추세를 연장한다.
    origin = start_deg if direction * (start_deg - knots[edge]) > 0 else knots[edge]
    crossing = direction * ((_integrals(knots, origin) - _integrals(knots, start_deg))
                            @ density)
    speed = 1. / density
    span = profile.duration_range[1]
    beyond = area > crossing
    elapsed = area[beyond] - crossing
    if trend is None:
        x = direction * (knots - knots.mean())
        slope = (x @ (speed - speed.mean())) / (x @ x)
        ratio = np.exp(np.clip(slope * span, -np.log(2.), np.log(2.)))
        distance, _, _ = _project(elapsed, speed[edge], speed[edge] * ratio, span)
    else:
        if trend.direction != direction or trend.edge != knots[edge]:
            raise ValueError("trend does not match profile")
        offset = direction * (origin - knots[edge])
        distance = trend.distance(elapsed, speed[edge], offset, span)
    angle[beyond] = origin + direction * distance
    return HoldEstimate(angle[:-1].reshape(t.shape), float(angle[-1]), bool(outside[-1]), used, nearby)

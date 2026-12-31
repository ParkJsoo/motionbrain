"""M4 구동 전 정지각 예측. 실물 명령을 보내지 않는 오프라인 모델이다.

지정 시간 펄스의 백분율과 수동 버튼의 속도 설정은 출력 계약이 다르다.
펄스의 관측 종점과 버튼을 일정 시간 누른다는 가정의 예측을 분리한다.
"""

from dataclasses import dataclass

import numpy as np

from .shoulder_context import ContextModel, ShoulderContext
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


def plan_hold(model: ContextModel, start_deg, scene: ShoulderContext, planned_seconds, times):
    """모델을 적합한 수동 속도 설정에서 가정한 누름 시간으로 궤적과 종점을 예측한다.

    구동 후 수신값을 사용하지 않는다. 보정 범위를 지나면 훈련된 각도별 속도의
    전체 기울기를 적용한다. 외삽 시간은 훈련 명령의 최대 길이까지, 속도 변화는
    경계 속도의 0.5~2배로 제한한다. 실제 관절 한계나 정지 보장은 제공하지 않는다.
    """
    if (not np.isfinite(start_deg) or not 0 <= start_deg < 360
            or not np.isfinite(planned_seconds) or planned_seconds <= 0):
        raise ValueError("invalid hold plan")
    profile, used = model.condition(scene)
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
    x = direction * (knots - knots.mean())
    speed = 1. / density
    slope = (x @ (speed - speed.mean())) / (x @ x)
    span = profile.duration_range[1]
    ratio = np.exp(np.clip(slope * span, -np.log(2.), np.log(2.)))
    beyond = area > crossing
    distance, _, _ = _project(area[beyond] - crossing, speed[edge], speed[edge] * ratio, span)
    angle[beyond] = origin + direction * distance
    return HoldEstimate(angle[:-1].reshape(t.shape), float(angle[-1]), bool(outside[-1]), used)

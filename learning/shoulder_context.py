"""M4 단일 방향 오프라인 모델의 구동 전 영상 조건 보정."""

from dataclasses import dataclass, replace

import numpy as np

from .shoulder_profile import ShoulderProfile, _clock, _integrals


@dataclass(frozen=True)
class ShoulderContext:
    """명령 전 두 영상의 판독값. 집게 사이 물체 관측은 파지 성공과 구분한다.

    측면 영상에서 각 링크 길이에 대한 수평 투영 길이의 비율을 쓴다.
    같은 구도에서 팔꿈치·손목 자세에 따른 부하 차이를 근사하는 값으로,
    질량, 접촉, 3차원 관절각이나 토크를 직접 측정하지 않는다.
    """
    object_between_jaws: bool | None = None
    forearm: float | None = None
    wrist: float | None = None

    def __post_init__(self):
        if self.object_between_jaws is not None and type(self.object_between_jaws) is not bool:
            raise ValueError("expected a visual observation or None")
        for value in (self.forearm, self.wrist):
            if value is not None and not 0 <= value <= 1:
                raise ValueError("invalid horizontal fraction")

    @classmethod
    def from_side(cls, object_between_jaws, elbow, wrist, tip):
        """수평을 맞춘 외부 영상의 팔꿈치·손목·집게 끝 중심 좌표를 사용한다."""
        points = np.asarray([elbow, wrist, tip], dtype=float)
        if points.shape != (3, 2) or not np.isfinite(points).all():
            raise ValueError("invalid side points")
        links = np.diff(points, axis=0)
        lengths = np.linalg.norm(links, axis=1)
        if not np.isfinite(lengths).all() or np.any(lengths <= 0):
            raise ValueError("degenerate link")
        return cls(object_between_jaws, *(abs(links[:, 0]) / lengths))

    def features(self):
        return np.array([self.object_between_jaws, self.forearm, self.wrist], dtype=float)


@dataclass(frozen=True)
class ContextModel:
    """기준 프로필에 붙이는 상대 속도 보정. 미관측 항목의 기여는 0이다."""
    base: ShoulderProfile
    center: tuple
    minimum: tuple
    maximum: tuple
    weights: tuple

    def __post_init__(self):
        params = np.asarray([self.center, self.minimum, self.maximum, self.weights])
        if (params.shape != (4, 3) or not np.isfinite(params).all()
                or np.any(params[1] > params[0]) or np.any(params[0] > params[2])
                or np.any(params[1] < 0) or np.any(params[2] > 1)):
            raise ValueError("invalid context model")

    def condition(self, scene: ShoulderContext):
        """보정 프로필과 항목별 적용 여부를 반환한다. 영상 범위 밖은 적용하지 않는다."""
        x = scene.features()
        low, high = np.asarray(self.minimum), np.asarray(self.maximum)
        valid = (low < high) & (x >= low) & (x <= high)
        offset = np.divide(x - self.center, high - low, out=np.zeros(3), where=valid)
        log_gain = np.clip(offset @ self.weights, -np.log(1.25), np.log(1.25))
        density = np.asarray(self.base.seconds_per_degree) / np.exp(log_gain)
        return replace(self.base, seconds_per_degree=tuple(density)), tuple(map(bool, valid))


def fit_context(base: ShoulderProfile, records):
    """동일 축·출력·방향의 (사전 영상 조건, 시작각, 명령 초, 정지각)으로 적합한다.

    각 동작의 실측 각도 구간에 기준 모델이 필요로 하는 시간과 명령의
    유효 시간 비율을 사용한다. 기준 모델의 평균 속도와 지연은 따로
    재적합하지 않는다. 영상 항목은 관측 범위로 정규화하고 릿지 회귀한다.
    """
    features, targets = [], []
    knots = np.asarray(base.degrees)
    for scene, start, duration, final in records:
        if (not np.isfinite([start, final]).all()
                or base.direction * (final - start) < .5
                or not knots[0] <= min(start, final) <= max(start, final) <= knots[-1]
                or not base.duration_range[0] <= duration <= base.duration_range[1]):
            raise ValueError("unsupported calibration movement")
        effective = _clock(np.asarray(duration + base.tail + base.ramp),
                           duration, base.delay, base.tail, base.ramp)[0]
        delta = _integrals(knots, final) - _integrals(knots, start)
        travel = base.direction * (delta @ base.seconds_per_degree)
        features.append(scene.features())
        targets.append(np.log(travel / effective))
    if len(targets) < 4 or not np.isfinite(features).all():
        raise ValueError("need at least four complete calibration movements")
    x = np.stack(features)
    low, high = x.min(axis=0), x.max(axis=0)
    center = np.clip(x.mean(axis=0), low, high)
    design = np.divide(x - center, high - low, out=np.zeros_like(x), where=high > low)
    weights = np.linalg.solve(design.T @ design + np.eye(3), design.T @ targets)
    return ContextModel(base, tuple(center), tuple(low), tuple(high), tuple(weights))

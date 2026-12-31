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


def _calibration(base, records, *, use_projection=True):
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
        values = scene.features()
        if not use_projection:
            # 상수 열은 전역 보정에서도 비활성화된다.
            values[1:] = 0.
        features.append(values)
        targets.append(np.log(travel / effective))
    if len(targets) < 4 or not np.isfinite(features).all():
        raise ValueError("need at least four complete calibration movements")
    return np.stack(features), np.asarray(targets)


def _fit_global(base, x, targets):
    low, high = x.min(axis=0), x.max(axis=0)
    center = np.clip(x.mean(axis=0), low, high)
    design = np.divide(x - center, high - low, out=np.zeros_like(x), where=high > low)
    weights = np.linalg.solve(design.T @ design + np.eye(3), design.T @ targets)
    return ContextModel(base, tuple(center), tuple(low), tuple(high), tuple(weights))


def fit_context(base: ShoulderProfile, records):
    """동일 축·출력·방향의 (사전 영상 조건, 시작각, 명령 초, 정지각)으로 적합한다.

    각 동작의 실측 각도 구간에 기준 모델이 필요로 하는 시간과 명령의
    유효 시간 비율을 사용한다. 기준 모델의 평균 속도와 지연은 따로
    재적합하지 않는다. 영상 항목은 관측 범위로 정규화하고 릿지 회귀한다.
    """
    return _fit_global(base, *_calibration(base, records))


def _pose(start, features, use_projection):
    if not use_projection:
        return np.array([start])
    # 영상의 수평 투영 비율을 0~90도 기울기로 환산한다. 실제 관절각은 아니다.
    return np.r_[start, np.degrees(np.arccos(features[1:]))]


@dataclass(frozen=True)
class PoseRateModel:
    """같은 촬영 구도에서만 사용하는 구동 전 자세별 속도 보정."""
    context: ContextModel
    radius_deg: float
    # 집게 사이 물체 관측, 시작각과 두 영상 기울기, 기준 속도 대비 로그 배율
    samples: tuple
    use_projection: bool

    def condition_at(self, start_deg, scene: ShoulderContext):
        """기존 영상 조건 모델에 가까운 표본을 가중해 프로필, 기존 적용 마스크, 표본 수를 반환한다."""
        if not np.isfinite(start_deg) or not 0 <= start_deg < 360:
            raise ValueError("invalid start angle")
        prior, mask = self.context.condition(scene)
        features = scene.features()
        if (scene.object_between_jaws is None
                or (self.use_projection and not np.isfinite(features).all())):
            return prior, mask, 0
        pose = _pose(start_deg, features, self.use_projection)
        base = self.context.base
        # 기존 예측에 표본 한 개의 가중치를 두고, 반경 경계까지 부드럽게 줄인다.
        total = 1.
        log_gain = np.log(base.seconds_per_degree[0] / prior.seconds_per_degree[0])
        count = 0
        for held, reference, gain in self.samples:
            if held != scene.object_between_jaws:
                continue
            distance = np.linalg.norm(pose - reference)
            if distance >= self.radius_deg:
                continue
            weight = (1. - (distance / self.radius_deg) ** 2) ** 2
            log_gain += weight * gain
            total += weight
            count += 1
        if not count:
            return prior, mask, 0
        scale = np.exp(np.clip(log_gain / total, -np.log(1.25), np.log(1.25)))
        density = np.asarray(base.seconds_per_degree) / scale
        return replace(base, seconds_per_degree=tuple(density)), mask, count


def fit_pose_rates(base: ShoulderProfile, records, *, radius_deg, use_projection=True):
    """fit_context와 같은 입력을 사용한다. 구도·장착·출력이 다른 기록은 분리한다.

    집게 상태가 같은 표본 중 시작각과 두 영상 기울기의 유클리드 거리가
    radius_deg 미만인 표본을 쓴다. use_projection=False이면 전역·근접 보정
    모두 영상 기울기를 제외하고, 시작각만으로 거리를 구한다.
    """
    if type(use_projection) is not bool:
        raise ValueError("invalid projection mode")
    if not np.isfinite(radius_deg) or radius_deg <= 0:
        raise ValueError("invalid pose radius")
    records = list(records)
    features, targets = _calibration(base, records, use_projection=use_projection)
    samples = tuple((scene.object_between_jaws, tuple(_pose(start, x, use_projection)), float(target))
                    for (scene, start, _, _), x, target in zip(records, features, targets))
    return PoseRateModel(_fit_global(base, features, targets), radius_deg, samples, use_projection)

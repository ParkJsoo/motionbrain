"""정지 양안 관측의 영상상 정렬을 학습하고 첫 닫기 전 제안을 오프라인 비교한다.

호출자가 동일 구도·시계·정지 조건을 검증한 원본에서 기존 정책을 한 번
재생한다. 학습에는 그 관측의 기하만 쓴다. 접근은 정렬이 더 필요하다는
분류일 뿐이며 이 모듈에는 방향 선택, 구동 허가, 명령 생성 경로가 없다.
"""

from collections import Counter
from dataclasses import dataclass
from math import isfinite
from numbers import Real

import numpy as np

from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.preclose_timing import _classification
from learning.relative_response_policy import normalized, optical_profile
from learning.stationary_pick_policy import CLOSE


TRUTHS = ('aligned', 'misaligned', 'boundary', 'unreadable')
CHOICES = ('approach', 'close', 'hold')
MENU = ('wrist/down', 'wrist/up', 'elbow/up', CLOSE, 'shoulder/up', 'base/left', 'base/right')
BANDWIDTH = 0.5
RIDGE = 0.05
CUTOFF = 0.35


def _checked(values, size):
    if (not isinstance(values, (tuple, list, np.ndarray)) or np.ndim(values) != 1
            or len(values) != size or any(isinstance(v, bool) or not isinstance(v, Real)
                                          or not isfinite(v) for v in values)):
        raise ValueError('invalid_transition_vector')
    return tuple(map(float, values))


def _profile_measured(features):
    # 정규화 벡터가 있어도 턱끝의 세 밝기별 깊이 측정은 실패할 수 있다.
    depths = features.get('distalDepth')
    if not isinstance(depths, (list, tuple)) or len(depths) != 3:
        return False
    values = [*depths, features.get('nearTop'), features.get('objectWidth'), features.get('objectHeight')]
    if 'shallowColorCoreHeight' in features:
        values.append(features['shallowColorCoreHeight'])
    return all(isinstance(v, Real) and not isinstance(v, bool) and isfinite(v) for v in values)


def observe(policy, side, near, *, eligible):
    """고정한 기존 정책과 후보가 같은 사전 영상·행동 목록·관측을 공유한다."""
    if tuple(eligible) != MENU or not set(MENU).issubset(policy.labels):
        raise ValueError('comparison_menu_changed')
    vote = policy.predict(side, near, eligible=list(MENU))
    if vote['action'] not in (*MENU, 'hold'):
        raise ValueError('unexpected_baseline_action')
    features = vote['features']
    vector = geometry(features)
    # 같은 관측의 원시 픽셀값으로만 확인한다. 프로필 일치와 시연 목표 거리,
    # 후보 제한 등의 후속 정책 조건은 별개다.
    match = None
    if (features is not None and policy.view_id == policy.calibrated_view == LEGACY_SIDE_VIEW
            and _profile_measured(features)):
        profile = optical_profile(features, use_shallow_color_core=policy.check_shallow_color_core)
        match = any(goal['profile'] == profile for goal in policy.goals)
    return dict(baseline=_classification(vote['action']), baselineAction=vote['action'],
                baselineReason=vote['reason'], vector=vector, baselineProfileMatch=match)


def geometry(features):
    """기존 관측의 물체 폭·높이와 턱 간격을 단위로 쓴다."""
    if features is None:
        return None
    scales = [features[k] for k in ('width', 'height', 'gap')]
    if not all(np.isfinite(s) and s > 0 for s in scales):
        raise ValueError('invalid_scale')
    sx, sy, nx, ny = normalized(features)
    margins = [features[k] / features['gap'] for k in ('leftMargin', 'rightMargin')]
    if not np.isfinite([sx, sy, nx, ny, *margins]).all():
        raise ValueError('invalid_geometry')
    return (abs(sx), sy, abs(nx), ny, min(margins))


def connected_groups(origins):
    """배치·시연·세션·부팅·양쪽 원본 ID/해시 중 하나라도 공유하면 함께 뺀다.

    각 행은 호출자가 출처 종류를 붙인 키들의 모음이다. 같은 원본의 키는
    어느 쪽 카메라로 전달돼도 같은 이름을 쓴다. 간접 연결도 합친다.
    """
    parents = []
    owners = {}

    def root(i):
        while parents[i] != i:
            parents[i] = parents[parents[i]]
            i = parents[i]
        return i

    for i, keys in enumerate(origins):
        if not isinstance(keys, (list, tuple, set, frozenset)) or not keys:
            raise ValueError('missing_provenance')
        parents.append(i)
        for key in keys:
            if not isinstance(key, str) or not key.strip():
                raise ValueError('invalid_provenance')
            a, b = root(i), root(owners.setdefault(key, i))
            parents[max(a, b)] = min(a, b)
    return [root(i) for i in range(len(parents))]


@dataclass(frozen=True)
class Example:
    group: int
    truth: str
    vector: tuple | None
    baseline: str
    baseline_profile_match: bool | None = None

    @classmethod
    def from_observation(cls, group, truth, observation):
        """원시 특징 판정이 없는 과거 벡터는 프로필 미확인으로 보존한다."""
        return cls(group, truth, observation['vector'], observation['baseline'],
                   observation.get('baselineProfileMatch'))

    def __post_init__(self):
        if self.truth not in TRUTHS or self.baseline not in CHOICES:
            raise ValueError('unknown_label')
        if self.vector is None and self.baseline != 'hold':
            raise ValueError('missing_observation')
        if self.baseline_profile_match is not None and (
                type(self.baseline_profile_match) is not bool or self.vector is None
                or (not self.baseline_profile_match and self.baseline == 'close')):
            raise ValueError('invalid_baseline_profile_match')
        if self.vector is not None:
            object.__setattr__(self, 'vector', _checked(self.vector, 5))


def _kernel(left, right):
    # 개발 예시와 멀어지면 점수가 0으로 돌아가 제안을 보류한다.
    distance = np.asarray(left)[:, None, :] - np.asarray(right)[None, :, :]
    return np.exp(-np.sum(distance ** 2, axis=2) / (2 * BANDWIDTH ** 2))


@dataclass(frozen=True)
class Transition:
    centers: tuple
    coefficients: tuple

    def __post_init__(self):
        centers = tuple(_checked(x, 5) for x in self.centers)
        object.__setattr__(self, 'centers', centers)
        object.__setattr__(self, 'coefficients', _checked(self.coefficients, len(centers)))

    def score(self, vector):
        """부호가 있는 회귀 점수다. 확률이나 실물 성공률이 아니다."""
        if vector is None:
            return None
        vector = _checked(vector, 5)
        if not self.centers:
            return None
        return float((_kernel([vector], self.centers) @ self.coefficients)[0])

    def evaluate(self, vector, *, eligible):
        """한 번 계산한 점수와 그 점수로 정한 제안을 함께 보존한다."""
        if tuple(eligible) != MENU:
            raise ValueError('comparison_menu_changed')
        score = self.score(vector)
        if score is None:
            return None, 'hold'
        if score >= CUTOFF:
            return score, 'close'
        return score, 'approach' if score <= -CUTOFF else 'hold'

    def propose(self, vector, *, eligible):
        return self.evaluate(vector, eligible=eligible)[1]


def fit(rows):
    """명확한 두 범주에 같은 가중치, 각 범주 안에서는 묶음마다 같은 총가중치."""
    train = [r for r in rows if r.vector is not None and r.truth in ('aligned', 'misaligned')]
    counts = Counter((r.truth, r.group) for r in train)
    groups = Counter(label for label, group in counts)
    if len(groups) != 2:
        return Transition((), ())
    centers = tuple(r.vector for r in train)
    y = [1. if r.truth == 'aligned' else -1. for r in train]
    inverse_weights = [2 * groups[r.truth] * counts[r.truth, r.group] for r in train]
    matrix = _kernel(centers, centers) + RIDGE * np.diag(inverse_weights)
    return Transition(centers, tuple(np.linalg.solve(matrix, y).tolist()))


def leave_one_group_out(rows, *, eligible):
    """검증 묶음의 라벨·관측은 해당 모델 학습과 상수 기준 선택에 쓰지 않는다."""
    groups = sorted({r.group for r in rows})
    if len(groups) < 2:
        raise ValueError('insufficient_independent_groups')
    for group in groups:
        train = [r for r in rows if r.group != group]
        model = fit(train)
        counts = Counter(r.truth for r in train if r.vector is not None)
        constant = 'close' if counts['aligned'] > counts['misaligned'] else 'hold'
        indices = [i for i, r in enumerate(rows) if r.group == group]
        yield group, indices, model, [model.propose(rows[i].vector, eligible=eligible)
                                     for i in indices], constant


def _profile_breakdown(rows):
    """전체 라벨별 분모에서 기존 정책의 광학 프로필과 행동을 분리한다."""
    table = {t: dict(total=0, observationFailure=0, unverified=0, outsideProfile=0,
                     matched=dict.fromkeys(CHOICES, 0)) for t in TRUTHS}
    for row in rows:
        counts = table[row.truth]
        counts['total'] += 1
        if row.vector is None:
            counts['observationFailure'] += 1
        elif row.baseline_profile_match is None:
            counts['unverified'] += 1
        elif not row.baseline_profile_match:
            counts['outsideProfile'] += 1
        else:
            counts['matched'][row.baseline] += 1
    return table


def compare(rows, proposals):
    """결측·미시작은 호출자가 별도로 보존한다. 분모 0은 계산하지 않는다."""
    if len(rows) != len(proposals) or any(p not in CHOICES for p in proposals):
        raise ValueError('invalid_proposals')

    def rate(n, d):
        return dict(count=n, total=d, rate=n/d if d else None)

    def tally(actions):
        counts = Counter((r.truth, a) for r, a in zip(rows, actions))
        table = {t: {a: counts[t, a] for a in CHOICES} for t in TRUTHS}
        aligned, misaligned = table['aligned'], table['misaligned']
        return dict(byTruth=table,
                    falseClose=rate(misaligned['close'], sum(misaligned.values())),
                    missedClose=rate(aligned['approach'] + aligned['hold'], sum(aligned.values())),
                    hold=rate(actions.count('hold'), len(rows)),
                    unreadableHold=sum(r.vector is None and a == 'hold'
                                       for r, a in zip(rows, actions)))

    baseline = [r.baseline for r in rows]
    changes = Counter(zip(baseline, proposals))
    baseline_metrics = tally(baseline)
    baseline_metrics['opticalProfileByTruth'] = _profile_breakdown(rows)
    return dict(baseline=baseline_metrics, candidate=tally(proposals),
                readable=rate(sum(r.vector is not None for r in rows), len(rows)),
                changed=rate(sum(n for (a, b), n in changes.items() if a != b), len(rows)),
                transitions={a: {b: changes[a, b] for b in CHOICES} for a in CHOICES})

"""첫 닫기 전 영상에서 정렬·비정렬·경계를 학습하는 오프라인 비교.

정지 자료만 학습에 전달한다. 수동 시연 등 시점 계약이 다른 자료에는
완성된 모델을 별도로 평가한다. 제안은 모터 명령이나 동작 허가가 아니다.
"""

from collections import Counter
from dataclasses import dataclass

import numpy as np

from learning import preclose_transition as tr


CLASSES = ('aligned', 'misaligned', 'boundary')


@dataclass(frozen=True)
class BoundaryTransition:
    centers: tuple
    coefficients: tuple

    def __post_init__(self):
        centers = tuple(tr._checked(x, 5) for x in self.centers)
        weights = tuple(tr._checked(w, len(CLASSES)) for w in self.coefficients)
        if len(centers) != len(weights):
            raise ValueError('coefficient_count_mismatch')
        object.__setattr__(self, 'centers', centers)
        object.__setattr__(self, 'coefficients', weights)

    def evaluate(self, vector, *, eligible):
        """세 점수는 확률이 아니다. 두 대안보다 충분히 앞설 때만 제안한다."""
        if tuple(eligible) != tr.MENU:
            raise ValueError('comparison_menu_changed')
        if vector is None:
            return None, 'hold'
        vector = tr._checked(vector, 5)
        if not self.centers:
            return None, 'hold'
        scores = tr._checked((tr._kernel([vector], self.centers) @ self.coefficients)[0], 3)
        aligned, misaligned, boundary = scores
        if aligned - max(misaligned, boundary) >= tr.CUTOFF:
            return scores, 'close'
        if misaligned - max(aligned, boundary) >= tr.CUTOFF:
            return scores, 'approach'
        return scores, 'hold'


def fit(rows):
    """각 범주, 범주 안의 출처 묶음, 묶음 안의 표본 순서로 가중치를 나눈다."""
    train = [r for r in rows if r.vector is not None and r.truth in CLASSES]
    counts = Counter((r.truth, r.group) for r in train)
    groups = Counter(label for label, _ in counts)
    if len(groups) != len(CLASSES):
        return BoundaryTransition((), ())
    centers = tuple(r.vector for r in train)
    inverse = [len(CLASSES) * groups[r.truth] * counts[r.truth, r.group] for r in train]
    targets = np.eye(len(CLASSES))[[CLASSES.index(r.truth) for r in train]]
    matrix = tr._kernel(centers, centers) + tr.RIDGE * np.diag(inverse)
    return BoundaryTransition(centers, np.linalg.solve(matrix, targets))


def leave_one_group_out(rows, *, eligible):
    """이전 이진 학습과 같은 행·묶음에서 비교하고 검증 행의 원래 순서를 유지한다."""
    for group, indices, binary, previous, constant in tr.leave_one_group_out(rows, eligible=eligible):
        model = fit(r for r in rows if r.group != group)
        decisions = [model.evaluate(rows[i].vector, eligible=eligible) for i in indices]
        yield dict(group=group, indices=indices, previous=previous, constant=constant,
                   binarySize=len(binary.centers), candidateSize=len(model.centers),
                   scores=[s for s, _ in decisions], candidate=[p for _, p in decisions])


def compare(rows, previous, candidate):
    """경계와 판독 실패를 분리한다. 분모 0의 비율은 비워 둔다."""
    def rate(n, d):
        return dict(count=n, total=d, rate=n/d if d else None)

    old = tr.compare(rows, previous)
    new = tr.compare(rows, candidate)
    missing = sum(r.vector is None for r in rows)
    result = dict(baseline=new['baseline'], previous=old['candidate'], candidate=new['candidate'],
                  observationFailure=rate(missing, len(rows)), readable=new['readable'],
                  previousChanges=old['changed'], candidateChanges=new['changed'],
                  previousTransitions=old['transitions'], candidateTransitions=new['transitions'])
    for name in ('baseline', 'previous', 'candidate'):
        metrics = result[name]
        if metrics['unreadableHold'] != missing:
            raise ValueError('proposal_without_observation')
        boundary = metrics['byTruth']['boundary']
        metrics['boundaryClose'] = rate(boundary['close'], sum(boundary.values()))
        metrics['boundaryHold'] = rate(boundary['hold'], sum(boundary.values()))
    return result

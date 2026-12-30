"""저장한 양안 특징의 3상태 선형 분리 실험. 로봇 제어 경로와 독립적이다."""
from dataclasses import dataclass

import numpy as np


CLASSES = ('near_space', 'near_flush', 'above_flush')
UNCLEAR = 'near_unclear'
REGULARIZATION = 0.1
MIN_MARGIN = 0.5


def _unit_rows(features):
    x = np.asarray(features, dtype=np.float64)
    if x.ndim != 2 or not x.size or not np.isfinite(x).all():
        raise ValueError('expected a finite, nonempty feature matrix')
    lengths = np.linalg.norm(x, axis=1, keepdims=True)
    if not np.isfinite(lengths).all() or (lengths == 0).any():
        raise ValueError('invalid feature length')
    return x / lengths


@dataclass(frozen=True)
class LinearProbe:
    weights: np.ndarray
    bias: np.ndarray

    def scores(self, features):
        """CLASSES 순서의 회귀 점수다. 확률로 해석하지 않는다."""
        return _unit_rows(features) @ self.weights + self.bias


def fit_probe(features, labels):
    """각 상태의 가중치 합이 1/3인 릿지 회귀. 학습 입력만 전달한다."""
    x = _unit_rows(features)
    labels = np.asarray(labels)
    if labels.shape != (len(x),) or set(labels) != set(CLASSES):
        raise ValueError('training requires all three classes and no unknown labels')
    y = (labels[:, None] == np.asarray(CLASSES)).astype(np.float64)
    mass = (y / y.sum(axis=0)).sum(axis=1) / len(CLASSES)
    mean_x, mean_y = mass @ x, mass @ y
    # 절편을 규제하지 않도록 학습 집합의 가중 평균을 뺀다.
    a = (x - mean_x) * np.sqrt(mass[:, None])
    b = (y - mean_y) * np.sqrt(mass[:, None])
    # 특징 수보다 표본 수가 작은 경우를 위한 쌍대 형식.
    gram = a @ a.T
    scale = np.trace(gram)
    if scale <= np.finfo(float).eps:
        raise ValueError('training features have no usable variation')
    weights = a.T @ np.linalg.solve(gram + REGULARIZATION * scale * np.eye(len(x)), b)
    return LinearProbe(weights, mean_y - mean_x @ weights)


def decisions(scores):
    """최고점과 차점 차이가 작으면 보류한다. 동점도 보류다."""
    scores = np.asarray(scores, dtype=np.float64)
    if scores.ndim != 2 or scores.shape[1] != len(CLASSES) or not np.isfinite(scores).all():
        raise ValueError('expected finite three-class scores')
    ordered = np.sort(scores, axis=1)
    gap = ordered[:, -1] - ordered[:, -2]
    return np.where(gap >= MIN_MARGIN, np.asarray(CLASSES)[scores.argmax(axis=1)], 'hold')


def session_folds(sessions, labels, eligible):
    """(학습 행, 평가 행)을 반환한다. 학습 후보가 아닌 행도 한 번 평가한다.

    eligible은 실험에서 정한 학습 후보의 불리언 마스크다. 모호한 주석은
    항상 제외한다. 어느 회차라도 세 상태를 학습할 수 없으면 평가를 중단한다.
    """
    if isinstance(sessions, (str, bytes)):
        raise ValueError('expected a sequence of session identifiers')
    sessions = list(sessions)
    y = np.asarray(labels)
    mask = np.asarray(eligible)
    if not sessions or any(not isinstance(s, str) or not s or '\0' in s or s != s.strip()
                           for s in sessions):
        raise ValueError('expected nonempty session identifiers')
    if y.shape != (len(sessions),) or not set(y) <= {*CLASSES, UNCLEAR}:
        raise ValueError('invalid labels')
    if mask.shape != y.shape or mask.dtype.kind != 'b':
        raise ValueError('expected one boolean per row')
    pool = mask & (y != UNCLEAR)
    groups = np.asarray(sessions)
    folds = []
    for session in dict.fromkeys(sessions):
        test = groups == session
        train = pool & ~test
        if set(y[train]) != set(CLASSES):
            raise ValueError('missing training class after session exclusion')
        folds.append((np.flatnonzero(train), np.flatnonzero(test)))
    return folds

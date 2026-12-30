"""저장한 ROI 판독의 회차별 온도 보정과 보류 비교. 제어에는 사용하지 않는다."""
import numpy as np

from learning.vlm_linear_probe import CLASSES, decisions, fit_probe, session_folds


SMOOTHING = 0.05
MAX_INVERSE_TEMPERATURE = 100.0
MIN_CONFIDENCE = 0.90


def _real_matrix(values):
    array = np.asarray(values)
    if array.ndim != 2 or array.dtype.kind not in 'fiu':
        raise ValueError('expected a real numeric matrix')
    return array.astype(np.float64, copy=False)


def _real_scalar(value):
    return np.isscalar(value) and np.asarray(value).dtype.kind in 'fiu'


def _centered(scores):
    z = _real_matrix(scores)
    if not len(z) or z.shape[1] != len(CLASSES) or not np.isfinite(z).all():
        raise ValueError('expected finite three-class scores')
    with np.errstate(over='ignore'):
        z = z - z.max(axis=1, keepdims=True)
    if not np.isfinite(z).all() or z.min() < -np.finfo(float).max / MAX_INVERSE_TEMPERATURE:
        raise ValueError('score range too large')
    return z


def _softmax(centered, scale):
    weights = np.exp(centered * scale)
    return weights / weights.sum(axis=1, keepdims=True)


def probabilities(scores, inverse_temperature):
    """학습한 역온도를 적용한다. 보정 전 대조군에는 1을 쓴다."""
    if not _real_scalar(inverse_temperature) or not 0 <= inverse_temperature <= MAX_INVERSE_TEMPERATURE:
        raise ValueError('invalid inverse temperature')
    return _softmax(_centered(scores), inverse_temperature)


def _fit_scale(held_out_scores, labels):
    z = _centered(held_out_scores)
    truth = labels[:, None] == np.asarray(CLASSES)
    # 모두 맞힌 소표본에서 역온도가 계속 커지지 않도록 정답에 균등분포를 섞는다.
    target = (1 - SMOOTHING) * truth + SMOOTHING / len(CLASSES)

    def slope(scale):
        return np.mean(np.sum((_softmax(z, scale) - target) * z, axis=1))

    # 교차 엔트로피의 역온도에 대한 기울기는 단조 증가한다.
    low, high = 0.0, MAX_INVERSE_TEMPERATURE
    if slope(low) >= 0:
        return low
    if slope(high) <= 0:
        return high
    for _ in range(50):
        mid = (low + high) / 2
        if slope(mid) < 0:
            low = mid
        else:
            high = mid
    return (low + high) / 2


def session_scale(features, labels, sessions):
    """외부 평가 회차를 뺀 학습 집합만 받는다. 내부 회차별 예측으로 역온도를 구한다."""
    x = _real_matrix(features)
    y = np.asarray(labels)
    if y.shape != (len(x),) or set(y) != set(CLASSES):
        raise ValueError('calibration requires aligned rows of all three clear classes')
    held_out = np.empty((len(x), len(CLASSES)))
    for train, test in session_folds(sessions, y, np.ones(len(x), dtype=bool)):
        held_out[test] = fit_probe(x[train], y[train]).scores(x[test])
    return _fit_scale(held_out, y)


def calibrated_decisions(scores, inverse_temperature, *, min_confidence=MIN_CONFIDENCE):
    """보정한 확률의 최댓값이 기준을 넘거나 같을 때만 판정한다."""
    if not _real_scalar(min_confidence) or not 0.5 < min_confidence <= 1:
        raise ValueError('expected a strict majority threshold')
    prob = probabilities(scores, inverse_temperature)
    return np.where(prob.max(axis=1) >= min_confidence,
                    np.asarray(CLASSES)[prob.argmax(axis=1)], 'hold')


def paired_decisions(roi_scores, context_scores, roi_scale, context_scale, *,
                     min_confidence=MIN_CONFIDENCE):
    """동일 장면 순서의 두 입력을 대조한다. 기존 보류만 추가 판정할 수 있다."""
    roi = calibrated_decisions(roi_scores, roi_scale, min_confidence=min_confidence)
    context = calibrated_decisions(context_scores, context_scale, min_confidence=min_confidence)
    if roi.shape != context.shape:
        raise ValueError('unpaired scores')
    prior = decisions(roi_scores)
    return np.where((prior == 'hold') & (roi == context), roi, prior)

"""M3 정지 영상 다섯 장의 투영각 잔차를 묶어서 모의 관측을 만든다."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import numpy as np

OBSERVERS = ('raw', 'corrected', 'window', 'filtered')


def _groups(data):
    if not isinstance(data, dict) or not data:
        raise ValueError('expected non-empty groups of M3 residuals')
    rows = []
    for name, group in sorted(data.items()):
        values = np.asarray(group, dtype=float)
        if (not name.strip() or values.ndim != 2 or values.shape[1] != 5 or not len(values)
                or not np.isfinite(values).all() or np.any(np.abs(values) > 180)):
            raise ValueError('expected five finite signed errors in degrees per observation')
        rows.append(values)
    return np.concatenate(rows)


@dataclass(frozen=True)
class Windows:
    residuals: np.ndarray
    bias: float
    fingerprint: str
    offsets: np.ndarray | None = None

    @classmethod
    def load(cls, path, training, *, timed=False):
        data = json.loads(Path(path).read_bytes())
        if not isinstance(data, dict) or 'fit' not in data:
            raise ValueError('missing calibration groups')
        fit = data['fit']
        train_errors = _groups(fit)
        # 같은 정지 구간에서 나온 다섯 장을 한 표본으로 취급한다.
        bias = float(np.median(train_errors.mean(axis=1)))
        canonical = json.dumps(fit, sort_keys=True, allow_nan=False).encode()
        fingerprint = hashlib.sha256(canonical).hexdigest()
        if training:
            return cls(train_errors, bias, fingerprint)
        held = data.get('evaluation')
        if not isinstance(held, dict):
            raise ValueError('missing evaluation groups')
        if set(held).intersection(fit):
            raise ValueError('M3 calibration and evaluation groups overlap')
        residuals = _groups(held)
        offsets = None
        if timed:
            times = data.get('offsets_s')
            if not isinstance(times, dict) or times.keys() != held.keys():
                raise ValueError('missing capture offsets for evaluation groups')
            blocks = []
            for name in sorted(held):
                block = np.asarray(times[name], dtype=float)
                if (block.shape != (len(held[name]), 5) or not np.isfinite(block).all()
                        or np.any(block[:, 0] != 0) or np.any(np.diff(block, axis=1) <= 0)):
                    raise ValueError('expected five increasing capture offsets from zero')
                blocks.append(block)
            offsets = np.concatenate(blocks)
        return cls(residuals, bias, fingerprint, offsets)

    def contract(self):
        return dict(method='m3-five-filtered-v1', bias_deg=self.bias, fit_sha256=self.fingerprint)


def estimate(frames, method, bias, prior=None, moved=None):
    """마지막 영상까지의 관측과 명령 기반 사전 추정만 사용한다."""
    frames = np.asarray(frames, dtype=float)
    if (method not in OBSERVERS or frames.ndim != 2 or frames.shape[1] != 5
            or not np.isfinite(frames).all() or not np.isfinite(bias)):
        raise ValueError('invalid M3 observations')
    if method == 'raw':
        return frames[:, -1]
    if method == 'corrected':
        return frames[:, -1] - bias
    current = frames.mean(axis=1) - bias
    if method == 'filtered' and prior is not None:
        if (np.shape(prior) != (len(current),) or np.shape(moved) != (len(current),)
                or not np.isfinite(prior).all()):
            raise ValueError('invalid M3 prior')
        # M3를 구동했을 때는 명령에 따른 이동량의 불확실성이 더 크다.
        weight = np.where(moved, .4, .25)
        return prior + weight * (current - prior)
    return current


class Observer:
    def __init__(self, bank, method, seed, episode, training, steps, count):
        rng = np.random.default_rng([seed, 5 if training else 4, episode])
        indices = rng.integers(len(bank.residuals), size=(steps, count))
        self.errors = bank.residuals[indices]
        self.offsets = None if bank.offsets is None else bank.offsets[indices]
        self.bias = bank.bias
        self.method = method

    def observe(self, state, step, previous=None, predicted_change=None, frame_shift=None):
        frames = state[:, 1, None] + self.errors[step]
        if frame_shift is not None:
            frames += frame_shift
        prior = None if previous is None else previous[:, 1] + predicted_change
        observed = np.array(state, dtype=float, copy=True)
        observed[:, 1] = estimate(frames, self.method, self.bias, prior, predicted_change != 0)
        return observed

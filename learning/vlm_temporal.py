"""저장 양안 영상에서 ROI가 보완한 판정에만 시간축 검사를 적용한다."""
from dataclasses import dataclass
from math import isfinite

import numpy as np

from learning import vlm_hybrid as hybrid
from learning import vlm_panel_measurements as panel


@dataclass(frozen=True)
class GripperFrame:
    """검증된 한 회차의 320×240 RGB 화면과 시각. 호스트 초와 카메라 µs를 구분한다."""

    session: str
    boot: str
    index: int
    earliest: float
    latest: float
    requested_us: int
    captured_us: int
    rgb: np.ndarray


def _validate(frame):
    if (not isinstance(frame.session, str) or not frame.session
            or not isinstance(frame.boot, str) or not frame.boot
            or type(frame.index) is not int or frame.index < 0
            or type(frame.requested_us) is not int or type(frame.captured_us) is not int
            or not 0 < frame.requested_us < frame.captured_us
            or not all(type(v) in (int, float) and isfinite(v) and v > 0
                       for v in (frame.earliest, frame.latest))
            or frame.earliest > frame.latest
            or frame.rgb.shape != (240, 320, 3) or frame.rgb.dtype != np.uint8):
        raise ValueError('invalid gripper frame')


def _bounds(top):
    obj = panel.component(top, top=True, profile=True)
    if obj is None or obj[1] < panel._BELOW_MOUNT or panel._profile_band(top, *obj) is None:
        return None
    pink, y, h = obj
    xs = np.flatnonzero(pink.any(axis=0))
    return np.array([xs[0], xs[-1] + 1, y, y + h])


def _shrunk(baseline, samples):
    # 모든 기준 화면에 비해 같은 쪽 변이 유지되면서 폭이나 높이가 줄었는지 검사한다.
    for axis in (0, 2):
        old = np.stack(baseline)[:, axis:axis+2]
        new = np.stack(samples)[:, axis:axis+2]
        sizes = old[:, 1] - old[:, 0]
        loss = sizes - np.max(new[:, 1] - new[:, 0])
        if np.all(loss >= 5) and np.all(loss * 100 >= sizes * 15):
            delta = np.abs(new[:, None, :] - old)
            if np.any(np.max(delta, axis=(0, 1)) <= 3):
                return True
    return False


def _recent(first, last):
    return last.latest - first.earliest <= 0.75 and last.captured_us - first.captured_us <= 750_000


def _check_window(previous, current):
    if len(previous) < 2:
        return 'history_missing'
    frames = (*previous, current)
    for a, b in zip(frames, frames[1:]):
        if (a.session != b.session or a.boot != b.boot or a.index + 1 != b.index
                or a.captured_us >= b.requested_us or a.latest >= b.earliest):
            return 'history_order'
    if not _recent(frames[-3], current):
        return 'history_stale'

    a, b, now = (_bounds(f.rgb) for f in frames[-3:])
    if a is None or b is None or now is None:
        return 'history_visibility'
    if np.max(np.abs(a - b)) > 3:
        return 'history_motion'
    if _shrunk([a, b], [now]):
        return 'partial_occlusion'
    if max(np.max(np.abs(now - a)), np.max(np.abs(now - b))) > 3:
        return 'outline_change'

    # 최근 세 화면이 안정적으로 보이더라도 그 직전에 축소가 시작됐는지 확인한다.
    if len(frames) >= 4 and _recent(frames[-4], frames[-3]):
        y = _bounds(frames[-4].rgb)
        if y is not None and _shrunk([y], [a, b, now]):
            if len(frames) == 5 and _recent(frames[0], frames[2]):
                x = _bounds(frames[0].rgb)
                if (x is not None and np.max(np.abs(x - y)) <= 3
                        and _shrunk([x, y], [a, b, now])):
                    return 'occlusion_persists'
            return 'outline_change'
        if len(frames) == 5 and _recent(frames[0], frames[2]) and y is not None:
            x = _bounds(frames[0].rgb)
            if x is not None and _shrunk([x], [y, a, b, now]):
                return 'outline_change'
    return None


def read_window(previous: tuple[GripperFrame, ...], current: GripperFrame,
                side: np.ndarray, reference: np.ndarray, roi_scores, *,
                inverse_temperature: float) -> hybrid.Reading:
    """직전 최대 네 화면을 오래된 순서로 전달한다. 현재 시점의 두 영상만 분류에 쓴다.

    외부 RGB 화면은 기존 320×540 고정 영역이다. 회차·시각·원본의 연결은
    호출자가 확인한다. 이력 부족이나 윤곽 변화는 ROI 보완 판정을 보류로만
    바꿀 수 있다. 기존 OpenCV 판정, 입력 실패와 단일 시점 보류는 유지한다.
    """
    if side.shape != (540, 320, 3) or side.dtype != np.uint8 or len(previous) > 4:
        raise ValueError('expected a 320x540 RGB side view and at most four past frames')
    for frame in (*previous, current):
        _validate(frame)
    image = np.vstack((current.rgb, np.zeros((15, 320, 3), np.uint8), side))
    reading = hybrid.read_panel(image, reference, roi_scores, inverse_temperature=inverse_temperature)
    if reading.source == 'roi' and reading.pose == 'near_space':
        reason = _check_window(previous, current)
        if reason is not None:
            return hybrid.Reading('unknown', 'temporal', reason, reading.confidence)
    return reading

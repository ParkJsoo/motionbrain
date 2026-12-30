"""저장한 양안 패널에서 OpenCV 보류를 ROI 선형 분류로 보완하는 오프라인 실험."""
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from learning import vlm_panel_measurements as panel
from learning.pink_prism_height import _pink_mask
from learning.vlm_linear_probe import CLASSES
from learning.vlm_probe_calibration import MIN_CONFIDENCE, probabilities


@dataclass(frozen=True)
class Reading:
    pose: str
    source: str
    reason: str
    confidence: float | None = None


def _visible_opening(top, obj, fingers):
    """같은 행에서 간격을 재기 어려운 경우에만 위에서 본 두 윤곽을 대조한다."""
    pink, y, height = obj
    columns = np.flatnonzero(pink.any(axis=0))
    # 이 구도에서 정사각형 윗면의 높이가 폭보다 짧으면 양 끝 1px씩만 허용한다.
    width = columns[-1] - columns[0] + 1
    offset = panel._solid_edge(pink[y:y+8], 20)
    if offset is None or height - offset < width - 2:
        return False
    ends = []
    edges = []
    for side in (1, 2):
        rows, xs = np.nonzero(fingers == side)
        end = int(rows.max()) + 1
        terminal = fingers[end-8:end] == side
        taper = panel._solid_edge(terminal[::-1], 8)
        if taper is None:
            return False
        for row in terminal:
            cols = np.flatnonzero(row)
            if not 1 <= len(cols) <= 40 or cols[-1] - cols[0] + 1 != len(cols):
                return False
        ends.append(end - taper)
        edges.append(int(xs.max()) + 1 if side == 1 else int(xs.min()))

    # 턱 끝이 물체 윗변에 인접한 경우에 한정한다. 투영 간격은 실물 거리가 아니다.
    if abs(ends[0] - ends[1]) > 3 or any(y - end < -3 or y + offset - end > 40 for end in ends):
        return False
    left, right = edges
    gaps = (columns[0] - left, right - columns[-1] - 1)
    if min(gaps) < 8 or max(gaps) > 60:
        return False

    # 두 턱과 기둥 사이에 다른 어두운 윤곽이나 분홍 조각이 있으면 보류한다.
    region = np.s_[min(ends) - 8:y + height + 8, left:right]
    mask = _pink_mask(top)
    if mask[y + height:, left:right].any():
        return False
    occupied = (top[region].max(axis=2) < 100) | (mask[region] != 0)
    return not np.any(occupied & ~pink[region])


def read_panel(image: np.ndarray, reference: np.ndarray,
               roi_scores: Callable[[], np.ndarray | None], *,
               inverse_temperature: float) -> Reading:
    """첫 두 인수는 기존 OpenCV용 RGB 패널과 별도 탁상 기준 사진이다.

    roi_scores는 같은 시점의 YOLO ROI를 사용해 CLASSES 순서의 원점수 한 행을
    (3,)으로 반환한다. ROI가 없으면 None이다. 보완 후보에서만 한 번 호출한다.
    입력 형식 오류는 예외로 전달하며, 판독 보류와 기준 사진 실패를 구분한다.
    """
    if image.shape != (795, 320, 3) or image.dtype != np.uint8:
        raise ValueError('expected a 320x795 RGB panel')
    try:
        values, pose = panel.measure_cycle_panel(image, reference)
    except ValueError as exc:
        if str(exc) != 'ambiguous or missing table reference':
            raise
        return Reading('invalid', 'none', 'table_reference')

    if pose in CLASSES:
        return Reading(pose, 'opencv', 'measured')
    if pose != 'unknown':
        raise ValueError('unexpected OpenCV pose')

    top = image[:240]
    obj = panel.component(top, top=True, profile=True)
    if obj is None or obj[1] < panel._BELOW_MOUNT:
        return Reading('unknown', 'none', 'pillar_visibility')
    band = panel._profile_band(top, *obj)
    if band is None:
        return Reading('unknown', 'none', 'jaw_visibility')
    rise = values['risePx']
    if rise is None or not abs(rise) <= 3:
        return Reading('unknown', 'none', 'height_uncertain')
    if values['leftPx'] is not None or values['rightPx'] is not None:
        return Reading('unknown', 'none', 'ambiguous_clearance')
    if not _visible_opening(top, obj, band[1]):
        return Reading('unknown', 'none', 'opening_uncertain')

    scores = roi_scores()
    if scores is None:
        return Reading('unknown', 'none', 'roi_missing')
    if np.shape(scores) != (len(CLASSES),):
        raise ValueError('expected scores for one ROI')
    prob = probabilities(np.asarray(scores)[None, :], inverse_temperature)[0]
    confidence = float(prob.max())
    if CLASSES[int(prob.argmax())] != 'near_space':
        return Reading('unknown', 'roi', 'disagreement', confidence)
    if confidence < MIN_CONFIDENCE:
        return Reading('unknown', 'roi', 'low_confidence', confidence)
    return Reading('near_space', 'roi', 'confirmed_opening', confidence)

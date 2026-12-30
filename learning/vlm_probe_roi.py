"""저장한 외부 YOLO 검출 영역과 집게 위 영상을 비교하는 선형 분류 실험용 입력."""
from dataclasses import dataclass
import math

import numpy as np

from learning.robot_yolo import CLASSES, SIZE
from learning.robot_yolo_tracking import CUTOFF


@dataclass(frozen=True)
class ProbePanels:
    context: np.ndarray
    roi: np.ndarray
    mask: np.ndarray


def probe_panels(external_bgr, gripper_rgb, boxes):
    """640×640 검출 입력과 같은 좌표계의 Box들을 받아 RGB 패널 두 장을 만든다.

    단일 물체나 복수 후보도 모두 포함한다. 검출이 없거나 상자 전체가 고정
    창에 들어가지 않으면 None을 반환한다. 다른 회차나 추적 결과로 채우지 않는다.
    """
    if (external_bgr.shape != (SIZE, SIZE, 3) or gripper_rgb.shape != (240, 320, 3)
            or external_bgr.dtype != np.uint8 or gripper_rgb.dtype != np.uint8):
        raise ValueError('invalid camera arrays')
    selected = []
    for box in boxes:
        if (box.label not in CLASSES or box.score is None or min(box.x, box.y) < 0
                or box.x + box.w > SIZE or box.y + box.h > SIZE):
            raise ValueError('expected scored boxes in detector coordinates')
        if box.score >= CUTOFF:
            selected.append(box)
    if not selected:
        return None

    x0 = math.floor(min(b.x for b in selected))
    x1 = math.ceil(max(b.x + b.w for b in selected))
    y0 = math.floor(min(b.y for b in selected))
    y1 = math.ceil(max(b.y + b.h for b in selected))
    # 가로만 따라간다. 세로축을 옮기거나 크기를 바꾸면 들림 단서도 변한다.
    left = min(max((x0 + x1) // 2 - 160, 0), SIZE - 320)
    top = (SIZE - 540) // 2
    if x0 < left or x1 > left + 320 or y0 < top or y1 > top + 540:
        return None

    context = np.zeros((795, 320, 3), dtype=np.uint8)
    context[:240] = gripper_rgb
    context[255:] = external_bgr[top:top + 540, left:left + 320, ::-1]
    mask = np.zeros((540, 320), dtype=bool)
    pad = 32
    mask[max(0, y0 - top - pad):y1 - top + pad,
         max(0, x0 - left - pad):x1 - left + pad] = True
    roi = context.copy()
    roi[255:][~mask] = 0
    return ProbePanels(context, roi, mask)

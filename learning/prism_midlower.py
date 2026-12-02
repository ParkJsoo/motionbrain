"""등록된 측면 구도에서 분홍 기둥 중·하단의 가시 축과 하단을 측정한다."""
from itertools import combinations
import math
from numbers import Integral, Real
from statistics import median

import cv2
import numpy as np

from learning.pink_prism_height import _pink_mask


# 관측된 하단에서 위쪽으로 잰 거리. 각 밴드는 원본 해상도의 12행이다.
_BAND_OFFSETS = (120, 96, 72, 48, 24, 12)
_MIN_SEPARATION = 54


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def _base_edge(rgb, box, mask):
    x, y, _, height = box
    _, labels = cv2.connectedComponents(mask)
    area = np.bincount(labels[-28:-8].ravel())[1:]
    _require(area.size and area.max() > 0, 'base_body_missing')
    body = labels == (area.argmax() + 1)
    visible_rows = np.flatnonzero(body.sum(axis=1) >= 16)
    _require(visible_rows.size and height - 1 - visible_rows[-1] <= 2, 'base_edge_unresolved')
    bottom = int(visible_rows[-1])
    _require(sum(body[i].sum() >= 44 for i in range(bottom - 8, bottom)) >= 7,
             'base_full_width_missing')
    edge = np.flatnonzero(body[bottom])
    center = int(np.median(np.flatnonzero(body[bottom - 4])))
    _require(edge[0] <= center + 3 and edge[-1] >= center - 3, 'base_edge_off_axis')
    below = rgb[y+bottom+3:y+bottom+10, x+center-15:x+center+16]
    _require(below.shape == (7, 31, 3) and np.mean(np.max(below, axis=2) >= 95) >= .95,
             'foreground_at_base_edge')
    return bottom


def _full_width_rows(mask, start):
    """같은 분홍 실루엣의 양쪽 경계가 드러난 행만 고른다."""
    rows = []
    for y in range(start, start + 12):
        xs = np.flatnonzero(mask[y])
        if xs.size:
            width = int(xs[-1] - xs[0] + 1)
            if 44 <= width <= 54 and xs.size >= .97 * width and np.all(np.diff(xs) <= 2):
                rows.append((y, float(xs[0] + xs[-1]) / 2, width))
    return rows


def measure_midlower_upright(rgb, side_box, *, table_y):
    """같은 RGB 원본의 검증된 [x,y,w,h] 후보와 탁상 기준 y로 영상 기울기를 구한다.

    호출자가 1920×1080 측면 카메라 등록, 배경, 기둥 후보의 유일성과 원본 대응을
    확인한다. 이 판독기는 기준 높이 172px인 구도 전용이다. 양수 기울기는 위쪽이
    오른쪽으로 보임을 가리킨다. 관측이 부족하거나 윤곽이 휘면 ValueError를 낸다.
    atTableHeight는 하단의 영상 위치만 판정한다.
    """
    rgb = np.asarray(rgb)
    _require(rgb.shape == (1080, 1920, 3) and rgb.dtype == np.uint8, 'registered_native_rgb_required')
    _require(isinstance(side_box, (list, tuple, np.ndarray))
             and np.shape(side_box) == (4,)
             and all(isinstance(v, Integral) and not isinstance(v, (bool, np.bool_)) for v in side_box),
             'invalid_native_side_box')
    box = tuple(map(int, side_box))
    x, y, width, height = box
    _require(0 < x < x + width < 1920 and 0 < y < y + height < 1080
             and .94 * 172 <= height <= 1.08 * 172 and .18 * 172 <= width <= .85 * 172,
             'invalid_native_side_box')
    _require(isinstance(table_y, Real) and not isinstance(table_y, (bool, np.bool_))
             and 0 <= table_y < 1080, 'invalid_table_reference')
    table_y = float(table_y)

    mask = _pink_mask(rgb[y:y+height, x:x+width])
    bottom = _base_edge(rgb, box, mask)
    bands = []
    samples = []
    for offset in _BAND_OFFSETS:
        rows = _full_width_rows(mask, bottom - offset - 5)
        if len(rows) >= 10:
            ys, centers, widths = zip(*rows)
            bands.append(dict(y=y+median(ys), centerX=x+median(centers),
                              widthPx=median(widths), rowCount=len(rows)))
            samples.extend(rows)
    slopes = [(b['centerX'] - a['centerX']) / (b['y'] - a['y'])
              for a, b in combinations(bands, 2) if b['y'] - a['y'] >= _MIN_SEPARATION]
    _require(slopes, 'insufficient_separated_full_width_bands')
    slope = median(slopes)
    intercept = median(cx - slope * yy for yy, cx, _ in samples)
    widths = [w for _, _, w in samples]
    _require(max(abs(cx - (slope * yy + intercept)) for yy, cx, _ in samples) <= 2.2
             and max(widths) - min(widths) <= 5, 'nonrigid_visible_silhouette')

    # 밴드 밖에서도 예상 양쪽 모서리 바깥으로 드러나는 분홍 돌출/굽힘은 보류한다.
    ys, xs = np.nonzero(mask[:bottom+1])
    outside = np.abs(xs - (slope * ys + intercept)) > median(widths) / 2 + 3
    _require(int(outside.sum()) <= 10, 'pink_pixels_outside_rigid_edges')
    tilt = math.degrees(math.atan(-slope))
    return dict(sideBox=list(box), bottomY=y+bottom, centerXAtBase=x+slope*bottom+intercept,
                tiltDeg=tilt, upright=abs(tilt)<=5, atTableHeight=abs(y+bottom-table_y)<=2,
                bands=bands, unit='native_image_pixels', topFaceVerified=False)

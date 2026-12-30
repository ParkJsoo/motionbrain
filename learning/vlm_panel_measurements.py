"""Pixel observations for fixed two-camera development panels, offline only."""
from io import BytesIO
from statistics import median

import cv2
import numpy as np
from PIL import Image

from learning.pink_prism_height import _pink_mask, open_scene_prism_candidate, pink_prism_in_crop


def rgb(raw, size):
    with Image.open(BytesIO(raw), formats=['PNG']) as image:
        if image.size != size or image.is_animated or image.mode != 'RGB':
            raise ValueError(f'expected a single RGB PNG of size {size}')
        return np.asarray(image)


def _reference_box(reference):
    """A separate, unobstructed upright prism in the same side crop."""
    if reference.shape != (300, 320, 3) or reference.dtype != np.uint8:
        raise ValueError('expected a 320x300 RGB table reference')
    box = open_scene_prism_candidate(reference)
    if (box is None or not (90 <= box[3] <= 150 and 24 <= box[2] <= 60)
            or component(reference, top=False) is None):
        raise ValueError('ambiguous or missing table reference')
    return box


def reference_bottom(reference):
    _, y, _, h = _reference_box(reference)
    return y + h - 1


def component(image, *, top):
    mask = _pink_mask(image)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i, (x, y, w, h, area) in enumerate(stats[1:].tolist(), 1):
        # The side view can be split by a dark jaw. Use only the long lower patch.
        if not (24 <= w <= 65 and area >= 0.55 * w * h):
            continue
        if (top and 24 <= h <= 60) or (not top and 70 <= h <= 150):
            candidates.append((i, x, y, w, h))
    if len(candidates) != 1:
        return None
    i, x, y, w, h = candidates[0]
    if x == 0 or y == 0 or x + w == image.shape[1] or y + h == image.shape[0]:
        return None
    # A dark occluder can leave a long upper patch and a short lower one.
    # In that case the end of the long patch is not the base.
    if not top and np.any(np.count_nonzero(mask[y+h:, x:x+w], axis=1) >= 8):
        return None
    return labels == i, y, h


def jaw_clearances(top):
    """Median distances from pink edges to the inner dark edges, in image pixels."""
    obj = component(top, top=True)
    if obj is None:
        return None, None
    pink, y, height = obj
    # Shaded pink edge pixels can also pass the dark threshold. Count each once.
    dark = (top.max(axis=2) < 100) & ~pink
    distances = []
    for row in range(y + height // 4, y + 3 * height // 4):
        xs = np.flatnonzero(pink[row])
        if len(xs) < 20 or np.diff(xs).max() > 2:
            continue
        edges = np.flatnonzero(np.diff(np.r_[0, dark[row], 0])).reshape(-1, 2)
        jaws = [(a, b) for a, b in edges if 8 <= b - a <= 40 and 0 < a and b < top.shape[1]]
        if len(jaws) != 2:
            continue
        left = int(xs[0] - jaws[0][1])
        right = int(jaws[1][0] - xs[-1] - 1)
        if 0 <= min(left, right) and max(left, right) <= 60:
            distances.append((left, right))
    if len(distances) < height // 3:
        return None, None
    return tuple(median(values) for values in zip(*distances))


def measure(detail, reference, *, extended=False, group_patches=False):
    """Optionally prepend 240 rows to the side view, keeping the bottom and scale fixed.

    The reference always covers the original bottom 300 rows. Grouping and
    field of view can be varied independently on the same saved frame.
    """
    extra = 240 if extended else 0
    image = rgb(detail, (320, 555 + extra))
    side = image[255:]
    if np.array_equal(reference, side[extra:]):
        raise ValueError('table reference repeated as evaluation input')
    left, right = jaw_clearances(image[:240])
    if group_patches:
        _, y, _, h = _reference_box(reference)
        box = pink_prism_in_crop(side, h)
        rise = None
        if box is not None:
            x, top, width, height = box
            end = top + height
            # Retain the legacy lower-fragment veto even for patches too
            # small to enter the full-height grouping.
            if not np.any(np.count_nonzero(_pink_mask(side)[end:, x:x+width], axis=1) >= 8):
                rise = extra + y + h - end
    else:
        obj = component(side, top=False)
        rise = None if obj is None else extra + reference_bottom(reference) - (obj[1] + obj[2] - 1)
    return {'leftPx': left, 'rightPx': right, 'risePx': rise}


def landmark_panel(detail, table_bottom):
    """Magnify fixed ROIs with two external ticks at the reference height.

    No object detector, current-frame measurement or state label positions the
    markers. Both camera views retain the same scale. Only for this rig.
    """
    image = rgb(detail, (320, 555))
    if not 120 <= table_bottom <= 268:
        raise ValueError('table reference outside landmark layout')
    top = image[44:172, 64:256]
    y = 255 + table_bottom
    side = image[y-120:y+32, 64:256]
    canvas = np.zeros((288, 240, 3), dtype=np.uint8)
    canvas[:128, 24:216] = top
    canvas[136:, 24:216] = side
    canvas[254:259, :24] = canvas[254:259, 216:] = (0, 160, 255)
    out = BytesIO()
    Image.fromarray(canvas).resize((480, 576), Image.Resampling.NEAREST).save(out, format='PNG')
    return out.getvalue()


def pixel_baseline(values):
    """Development comparator only. A near-table closed pose can still be in air."""
    left, right, rise = (values[k] for k in ('leftPx', 'rightPx', 'risePx'))
    if None not in (left, right, rise):
        if max(left, right) <= 3 and rise >= 8:
            return 'air_held'
        if min(left, right) >= 8 and abs(rise) <= 3:
            return 'released_standing'
    return 'unknown'

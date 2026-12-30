"""Pixel observations for fixed two-camera development panels, offline only."""
from dataclasses import dataclass
from io import BytesIO
from math import isfinite
from statistics import median

import cv2
import numpy as np
from PIL import Image

from learning.near_gripper_tip_observer import _tip, observer_policy
from learning.pink_prism_height import _pink_mask, open_scene_prism_candidate, pink_prism_in_crop

# QVGA panel calibration. Exclude the mount but retain large fingers below row 204.
_BELOW_MOUNT, _TIP_LIMIT = 65, 216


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


def component(image, *, top, profile=False):
    mask = _pink_mask(image)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i, (x, y, w, h, area) in enumerate(stats[1:].tolist(), 1):
        # The side view can be split by a dark jaw. Use only the long lower patch.
        if not (24 <= w <= 65 and area >= 0.55 * w * h):
            continue
        if (top and 24 <= h <= (110 if profile else 60)) or (not top and 70 <= h <= 150):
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


def _gap_class(left, right):
    if max(left, right) <= 3:
        return 'flush'
    if min(left, right) >= 8:
        return 'space'
    return 'unclear'


def _profile_band(top, pink, y, height, *, threshold=100):
    """Require root continuity, but only measure the distal halves below the mount."""
    policy = observer_policy(version=5)
    policy['blackMaximumValue'] = threshold
    hsv = cv2.cvtColor(top, cv2.COLOR_RGB2HSV)
    hsv[pink, 2] = 255
    dark = np.uint8(hsv[:, :, 2] < policy['blackMaximumValue'])
    roots = np.zeros(pink.shape, np.uint8)
    start, end = y, y + height
    tip_rows = []
    for side, key in enumerate(('leftRoi', 'rightRoi'), start=1):
        left, root, right, _ = policy[key]
        try:
            tip = _tip(hsv, [left, _BELOW_MOUNT, right, _TIP_LIMIT], policy)
        except ValueError:
            return None
        tip_rows.append(tip['point'][1])
        x, top_y, w, h = tip['bbox']
        start, end = max(start, top_y + h // 2), min(end, top_y + h)
        # A loose spot can sit inside the box without belonging to the jaw.
        roi = np.s_[top_y:top_y+h, x:x+w]
        _, labels, stats, _ = cv2.connectedComponentsWithStats(dark[roi])
        matches = [i for i, row in enumerate(stats.tolist()) if i and row == [0, 0, w, h, tip['area']]]
        if len(matches) != 1:
            return None
        finger = labels == matches[0]
        # Cropping out the mount must not turn a floating strip into a finger.
        _, full = cv2.connectedComponents(dark[root:_TIP_LIMIT, left:right])
        connected = full[top_y-root:top_y-root+h, x-left:x-left+w][finger]
        if connected[0] not in full[:policy['maximumRootOffsetPx'] + 1]:
            return None
        roots[roi][finger] = side
    if abs(tip_rows[0] - tip_rows[1]) > policy['maximumTipYDifferencePx']:
        return None
    return range(start, end), roots


def _paired_rows(top, pink, rows, roots, *, threshold=100):
    """Yield the two gaps and object span from the same visible row."""
    # Shaded pink edge pixels can also pass the dark threshold. Count each once.
    dark = (top.max(axis=2) < threshold) & ~pink
    for row in rows:
        xs = np.flatnonzero(pink[row])
        if len(xs) < 20 or np.diff(xs).max() > 2:
            continue
        edges = np.flatnonzero(np.diff(np.r_[0, dark[row], 0])).reshape(-1, 2)
        jaws = [(a, b) for a, b in edges if 8 <= b - a <= 40 and 0 < a and b < top.shape[1]]
        if len(jaws) != 2:
            continue
        if roots is not None and any(not np.all(roots[row, a:b] == side)
                                     for side, (a, b) in enumerate(jaws, start=1)):
            continue
        # A specular stripe can leave a thin, still attached inner edge.
        # A discarded dark run must never be counted as empty space.
        if roots is not None and (dark[row, jaws[0][1]:xs[0]].any()
                                  or dark[row, xs[-1]+1:jaws[1][0]].any()):
            continue
        left = int(xs[0] - jaws[0][1])
        right = int(jaws[1][0] - xs[-1] - 1)
        if min(left, right) >= 0:
            yield row, left, right, int(xs[-1] - xs[0] + 1)


def _supported(rows, support):
    return len(support) * 2 > len(rows) and any(
        all(i in support for i in range(row, row+4)) for row in support)


def jaw_clearances(top, *, profile=False):
    """Median distances from pink edges to the inner dark edges, in image pixels."""
    obj = component(top, top=True, profile=profile)
    if obj is None:
        return None, None
    pink, y, height = obj
    rows = range(y + height // 4, y + 3 * height // 4)
    roots = None
    if profile:
        band = _profile_band(top, pink, y, height)
        if band is None:
            return None, None
        rows, roots = band
    distances = {row: (left, right) for row, left, right, _ in _paired_rows(top, pink, rows, roots)
                 if max(left, right) <= 60}
    if len(distances) < (4 if profile else height // 3):
        return None, None
    result = tuple(median(values) for values in zip(*distances.values()))
    if profile:
        # Do not combine left and right evidence from different rows into a
        # confident pair. Require a majority and four consecutive joint votes.
        vote = _gap_class(*result)
        support = {row for row, pair in distances.items() if _gap_class(*pair) == vote}
        if not _supported(rows, support):
            return None, None
    return result


def measure(detail, reference, *, extended=False, group_patches=False, jaw_profile=False):
    """Optionally prepend 240 rows to the side view, keeping the bottom and scale fixed.

    The reference always covers the original bottom 300 rows. Grouping and
    field of view can be varied independently on the same saved frame.
    jaw_profile selects the shared visible finger/object band in the top view.
    """
    image = rgb(detail, (320, 795 if extended else 555))
    return measure_rgb(image, reference, extended=extended, group_patches=group_patches,
                       jaw_profile=jaw_profile)


def measure_rgb(image, reference, *, extended=False, group_patches=False, jaw_profile=False):
    """Measure an already decoded RGB panel, excluding PNG decode time."""
    extra = 240 if extended else 0
    if image.shape != (555 + extra, 320, 3) or image.dtype != np.uint8:
        raise ValueError('unexpected RGB panel dimensions or dtype')
    side = image[255:]
    if np.array_equal(reference, side[extra:]):
        raise ValueError('table reference repeated as evaluation input')
    left, right = jaw_clearances(image[:240], profile=jaw_profile)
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


def panel_pose(values):
    """Describe visible geometry only, including the ambiguous closed low pose."""
    left, right, rise = (values[k] for k in ('leftPx', 'rightPx', 'risePx'))
    if None not in (left, right, rise):
        gap = _gap_class(left, right)
        if gap == 'flush' and rise >= 8:
            return 'above_flush'
        if abs(rise) <= 3 and gap in ('flush', 'space'):
            return 'near_' + gap
    return 'unknown'


def pixel_baseline(values):
    """Development comparator only. A near-table closed pose can still be in air."""
    return {'above_flush': 'air_held', 'near_space': 'released_standing'}.get(
        panel_pose(values), 'unknown')


def _solid_edge(rows, min_width):
    """First of four consecutive rows with a single wide run, scanning inward."""
    count = 0
    for i, row in enumerate(rows):
        cols = np.flatnonzero(row)
        if len(cols) >= min_width and cols[-1] - cols[0] + 1 == len(cols):
            count += 1
            if count == 4:
                return i - 3
        else:
            count = 0
    return None


def _tips_separated(top):
    """Check visible separation without reporting out-of-range pixel distances."""
    obj = component(top, top=True, profile=True)
    if obj is None:
        return False
    pink, y, height = obj
    band = _profile_band(top, pink, y, height)
    if band is None:
        return False
    rows, roots = band
    offset = _solid_edge(pink[y:y+8], 20)
    if offset is None:
        return False
    block_start = y + offset
    # Compare the exclusive ends with the first pink row. A remote block
    # centered below open fingers is not evidence of a release.
    ends = []
    edges = []
    overlap = 0
    for side in (1, 2):
        ys, xs = np.nonzero(roots == side)
        end = int(ys.max()) + 1
        terminal = roots[end-8:end] == side
        taper = _solid_edge(terminal[::-1], 8)
        if taper is None or end - taper < block_start - 3:
            return False
        overlap = max(overlap, end - y)
        ends.append(end - taper)
        edges.append(int(xs.max()) + 1 if side == 1 else int(xs.min()))
        for row in terminal:
            cols = np.flatnonzero(row)
            if not 1 <= len(cols) <= 40 or cols[-1] - cols[0] + 1 != len(cols):
                return False
    if abs(ends[0] - ends[1]) > 3:
        return False
    # Use the full silhouettes, not just the narrow, rounded endpoints.
    left, right = edges
    columns = np.flatnonzero(pink.any(axis=0))
    gaps = (columns[0] - left, right - columns[-1] - 1)
    if min(gaps) < 8 or sum(gaps) > 120:
        return False
    roi = np.s_[min(ends)-8:y+height, left:right]
    if max(gaps) > 60:
        # For an off-center block require direct evidence on common rows.
        # Retain the combined 2*60 budget and keep the block center within
        # the middle half of the visible opening on every supporting row.
        support = {row for row, a, b, width in _paired_rows(top, pink, rows, roots)
                   if min(a, b) >= 8 and a + b <= 120
                   and 2 * abs(a - b) <= a + width + b}
        if not _supported(rows, support):
            return False
        # A crossbar can split off the top of the detected patch or lie
        # below it but still between the extended fingers.
        roi = np.s_[max(0, y-8):y+max(height, overlap), left:right]
    elif overlap > 8:
        return False
    # A thin detached edge, reflection or extra pink patch must not be
    # counted as empty space between either jaw and the block.
    occupied = (top[roi].max(axis=2) < 100) | (_pink_mask(top[roi]) != 0)
    return not np.any(occupied & ~pink[roi])


def _merged_jaws_flush(top):
    """Check both jaws when a dark background widens both silhouettes."""
    obj = component(top, top=True, profile=True)
    if obj is None:
        return False
    pink, y, height = obj
    policy = observer_policy(version=5)
    left = policy['leftRoi'][0]
    roi = np.s_[_BELOW_MOUNT:_TIP_LIMIT, left:policy['rightRoi'][2]]
    dark = (top[roi].max(axis=2) < 100) & ~pink[roi]
    _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(dark))
    components = [i for i, box in enumerate(stats[1:], 1)
                  if box[4] >= policy['componentArea'][0]]
    if len(components) != 2:
        return False
    # Reject bridges and additional components. Each darker core must be
    # contained in the original over-wide component on its own side.
    roots = np.zeros_like(pink, dtype=np.uint8)
    components.sort(key=lambda i: stats[i, 0])
    for side, (label, key) in enumerate(zip(components, ('leftRoi', 'rightRoi')), 1):
        x, _, width, _, _ = stats[label]
        lo, _, hi, _ = policy[key]
        if width <= policy['componentWidth'][1] or x + left < lo or x + left + width > hi:
            return False
        roots[roi][labels == label] = side
    # Stricter thresholds can erase the distal ends of open fingers.
    # Preserve the original denominator and veto any clear one-sided gap.
    visible = {i: max(l, r) for i, l, r, _ in _paired_rows(top, pink, range(y, y+height), roots)}
    if any(gap >= 8 for gap in visible.values()):
        return False
    original = {i for i, gap in visible.items() if gap <= 3}
    if len(original) < 4:
        return False
    # Require common evidence at two consecutive darker thresholds and at
    # the original one. Do not choose a single best threshold per image.
    previous = set()
    previous_rows = ()
    for threshold in range(84, 59, -2):
        band = _profile_band(top, pink, y, height, threshold=threshold)
        if band is None:
            previous = set()
            continue
        rows, cores = band
        if np.any((cores != 0) & (cores != roots)):
            return False
        support = {i for i, l, r, _ in _paired_rows(top, pink, rows, cores, threshold=threshold)
                   if i in original and _gap_class(l, r) == 'flush'}
        common = previous & support
        if (_supported(visible, common) and _supported(rows, common)
                and _supported(previous_rows, common)):
            return True
        previous, previous_rows = support, rows
    return False


def measure_cycle_panel(image, reference):
    """Return measurements and a pose for one decoded 320x795 offline panel.

    Supplemental checks only change the pose. Missing clearances stay missing.
    """
    values = measure_rgb(image, reference, extended=True, group_patches=True, jaw_profile=True)
    pose = panel_pose(values)
    rise = values['risePx']
    if rise is not None and values['leftPx'] is None and values['rightPx'] is None:
        if abs(rise) <= 3 and _tips_separated(image[:240]):
            pose = 'near_space'
        elif rise >= 8 and _merged_jaws_flush(image[:240]):
            pose = 'above_flush'
    return values, pose


@dataclass(frozen=True)
class PanelSample:
    """One selected pose and the two source time intervals in host seconds."""
    episode: str
    top: tuple[float, float]
    side: tuple[float, float]
    pose: str


def cycle_candidates(samples):
    """Read one saved episode, one sample per consecutive observation window.

    Preserve missing windows as None. Only adjacent high/low/open observations
    count. This is neither a continuous tracker nor evidence of physical support.
    """
    result = []
    episode = None
    last_end = None
    previous = 'unknown'
    for sample in samples:
        candidate = 'unknown'
        if sample is not None:
            if not sample.episode or episode not in (None, sample.episode):
                raise ValueError('expected one episode')
            episode = sample.episode
            a, b = sample.top
            c, d = sample.side
            if (not all(map(isfinite, (a, b, c, d))) or a > b or c > d
                    or (last_end is not None and min(a, c) <= last_end)):
                raise ValueError('expected ordered, non-overlapping source intervals')
            last_end = max(b, d)
            # Compare deadlines directly. Subtracting large host timestamps
            # can push a pair at the inclusive limit just over 150 ms.
            if b <= c + 0.150 and d <= a + 0.150:
                if sample.pose == 'above_flush':
                    candidate = 'air_held'
                elif sample.pose == 'near_flush' and previous == 'air_held':
                    candidate = 'lowered_closed'
                elif sample.pose == 'near_space' and previous == 'lowered_closed':
                    candidate = 'opened_after_lowering'
        result.append(candidate)
        previous = candidate
    return result

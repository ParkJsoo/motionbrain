"""Recheck missing objects on a second view of the current frame, offline only."""
from dataclasses import replace

import cv2

from learning.robot_yolo import CLASSES, SIZE, iou
from learning.robot_yolo_tracking import CUTOFF, RECOVERY_CUTOFF, localize

PROPOSAL_MIN = .50
SCALE = .90
PAD = (SIZE - round(SIZE * SCALE)) // 2


def scaled_view(image):
    transform = cv2.getRotationMatrix2D((SIZE / 2, SIZE / 2), 0, SCALE)
    return cv2.warpAffine(image, transform, (SIZE, SIZE), borderValue=(114, 114, 114))


def unpad(box):
    if (min(box.x, box.y) < PAD or
            max(box.x + box.w, box.y + box.h) > SIZE - PAD):
        return None
    return replace(box, x=(box.x - PAD) / SCALE, y=(box.y - PAD) / SCALE,
                   w=box.w / SCALE, h=box.h / SCALE)


def supported_boxes(image, boxes, verifier):
    """Keep raw geometry for comparing the two scales before any color correction."""
    for box in verifier.filter(image, boxes):
        measured = localize(image, box) if box.label == CLASSES[0] else box
        if measured is not None and iou(box, measured) >= .5:
            yield box, measured


def recheck(image, proposals, verified, verifier, detect):
    """Only add a unique, corroborated pair per missing class. Never update tracker state."""
    present = {b.label for b in verified}
    missing = [b for b in proposals if b.label not in present and b.score >= PROPOSAL_MIN]
    initial = list(supported_boxes(image, missing, verifier))
    if not initial:
        return list(verified), None
    wanted = {b.label for b, _ in initial}
    extra = detect(scaled_view(image))
    restored = [raw for b in extra if b.label in wanted and b.score >= RECOVERY_CUTOFF
                and (raw := unpad(b)) is not None]
    pairs = {label: [] for label in CLASSES if label in wanted}
    for second, measured in supported_boxes(image, restored, verifier):
        # Require tighter agreement when the second detection is itself weak.
        minimum = .6 if second.score >= CUTOFF else .8
        for first, original in initial:
            if (first.label == second.label and iou(first, second) >= minimum
                    and iou(original, measured) >= minimum):
                pairs[first.label].append(measured)
    added = [matches[0] for matches in pairs.values() if len(matches) == 1]
    return [*verified, *added], extra

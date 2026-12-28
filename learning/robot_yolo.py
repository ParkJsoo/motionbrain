"""Session-separated observations of the pink pillar and the gripper assembly."""
from collections import Counter
import hashlib
import json
import re

import cv2
import numpy as np

from learning.yolo_tracking import Box, iou, match

CLASSES = ('pink_pillar', 'gripper')
SPLITS = ('train', 'val', 'test', 'wide', 'december')
TEST_SPLITS = SPLITS[2:]
SIZE = 640
CROP = (420, 90, 1380, 1050)
SCORE, NMS = .25, .45
THRESHOLDS = (SCORE, .35, .45, .55, .65, .75)
_UNCHECKED = object()


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path, expected=_UNCHECKED):
    if expected is not _UNCHECKED and (
            not isinstance(expected, str) or not re.fullmatch('[0-9a-f]{64}', expected)):
        raise ValueError('invalid SHA-256')
    if not path.is_file():
        raise ValueError('regular file required')
    data = path.read_bytes()
    if expected is not _UNCHECKED and sha(data) != expected:
        raise ValueError(f'input changed: {path.name}')
    return data


def write(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, allow_nan=False, indent=2)


def parse_boxes(data):
    """Each source frame in this study has exactly one visible instance of each class."""
    labels = {}
    for line in data.decode().splitlines():
        idx, *values = line.split()
        idx = int(idx)
        if idx not in range(2) or idx in labels:
            raise ValueError('invalid or duplicate class')
        cx, cy, w, h = [float(v) * SIZE for v in values]
        box = Box(CLASSES[idx], cx - w / 2, cy - h / 2, w, h)
        if min(box.x, box.y) < 0 or max(box.x + w, box.y + h) > SIZE:
            raise ValueError('out of bounds')
        labels[idx] = box
    if len(labels) != 2:
        raise ValueError('missing annotation')
    return [labels[i] for i in range(2)]


def camera_region(coords, targets):
    """Training-only background box, in absolute xyxy crop pixels."""
    if (not isinstance(coords, list) or len(coords) != 4
            or any(type(v) not in (int, float) or not 0 <= v <= SIZE for v in coords)):
        raise ValueError('invalid camera region')
    x, y, right, bottom = coords
    box = Box('camera_background', x, y, right - x, bottom - y)
    if any(iou(box, target) > 0 for target in targets):
        raise ValueError('camera overlaps target')
    return box


def dataset(root, *, backgrounds=None, identities=None):
    raw = read(root / 'manifest.json')
    doc = json.loads(raw)
    if tuple(doc['labels']) != CLASSES or doc['size'] != SIZE or tuple(doc['crop']) != CROP:
        raise ValueError('unexpected image or class contract')
    groups = {k: [] for k in SPLITS}
    sessions, seen, views = {}, set(), set()
    for row in doc['rows']:
        name, split, session = row['name'], row['split'], row['session']
        if (not re.fullmatch('[a-zA-Z0-9_-]+', name) or split not in groups or
                not isinstance(session, str) or not session or session.strip() != session):
            raise ValueError('invalid sample identity')
        if sessions.setdefault(session, split) != split:
            raise ValueError('capture session crosses splits')
        if not isinstance(row['view'], str) or not row['view'].strip() or row['view'].strip() != row['view']:
            raise ValueError('missing camera view')
        if split == 'train':
            views.add(row['view'])
        for key in ('sourceSha256', 'sha256'):
            digest = row[key]
            if not re.fullmatch('[0-9a-f]{64}', digest) or digest in seen:
                raise ValueError('invalid or duplicate image hash')
            seen.add(digest)
        png = read(root / 'raw' / (name + '.png'), row['sha256'])
        image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape != (SIZE, SIZE, 3):
            raise ValueError('invalid image size')
        decoded = sha(image.tobytes())
        if decoded in seen:
            raise ValueError('duplicate decoded image')
        seen.add(decoded)
        if identities is not None:
            identities.setdefault(split, set()).update({
                ('session', session), ('hash', row['sourceSha256']),
                ('hash', row['sha256']), ('hash', decoded)})
        boxes = parse_boxes(read(root / 'labels' / (name + '.txt'), row['labelSha256']))
        if 'cameraBackground' in row:
            if split != 'train':
                raise ValueError('camera regions are training only')
            camera = camera_region(row['cameraBackground'], boxes)
            if backgrounds is not None:
                backgrounds[name] = camera
        groups[split].append((name, image, boxes))
    if 'trainingViews' in doc:
        if doc['trainingViews'] != sorted(views):
            raise ValueError('training views differ from declared list')
    elif len(views) != 1:
        raise ValueError('multiple training views require explicit declaration')
    if not all(groups.values()):
        raise ValueError('missing dataset split')
    return groups, dict(manifestSha256=sha(raw), frames={k: len(v) for k, v in groups.items()},
                        sessions=dict(Counter(sessions.values())))


def fresh_tests(root, previous_ids):
    """Reject any prior session, encoded image or pixel array in the new test pool."""
    identities = {}
    groups, source = dataset(root, identities=identities)
    seen = set().union(*previous_ids.values())
    if any(identities[k] & seen for k in TEST_SPLITS):
        raise ValueError('external test overlaps previous sessions or images')
    return {k: groups[k] for k in TEST_SPLITS}, source


def blob(bgr):
    return cv2.dnn.blobFromImage(bgr, 1 / 255, (SIZE, SIZE), swapRB=True)


def decode(output):
    if output.shape != (1, 25200, 7) or output.dtype != np.float32 or not np.isfinite(output).all():
        raise ValueError('invalid two-class output')
    rows = output[0]
    # Scan three contiguous channels. Validate even rows discarded by objectness.
    probabilities = np.ascontiguousarray(rows[:, 4:].T)
    if probabilities.min() < 0 or probabilities.max() > 1:
        raise ValueError('invalid probability')
    rows = rows[probabilities[0] >= SCORE]
    labels = rows[:, 5:].argmax(1)
    scores = rows[:, 4] * rows[:, 5:].max(1)
    detections = []
    for c, label in enumerate(CLASSES):
        mask = (labels == c) & (scores >= SCORE)
        xywh = rows[mask, :4].copy()
        xywh[:, :2] -= xywh[:, 2:] / 2
        prob = scores[mask]
        if not len(prob):
            continue
        # OpenCV uses a strict score cut. The inclusive threshold was applied above.
        keep = cv2.dnn.NMSBoxes(xywh.tolist(), prob.tolist(), 0., NMS)
        for i in keep:
            x, y, w, h = map(float, xywh[int(i)])
            x0, y0 = max(0., x), max(0., y)
            w, h = min(SIZE, x + w) - x0, min(SIZE, y + h) - y0
            if w > 0 and h > 0:
                detections.append(Box(label, x0, y0, w, h, float(prob[int(i)])))
    return detections


def baseline(training):
    return [Box(label, *np.median([[b.x, b.y, b.w, b.h] for _, _, boxes in training
                                   for b in boxes if b.label == label], axis=0).tolist())
            for label in CLASSES]


def score(truth, predictions):
    if not truth or len(truth) != len(predictions):
        raise ValueError('incomplete evaluation')
    result = {k: dict(hits=0, missed=0, extra=0, bestIoU=[]) for k in CLASSES}
    paired = clean = 0
    for targets, boxes in zip(truth, predictions):
        assigned = match(dict(enumerate(targets)), dict(enumerate(boxes)), .5)
        paired += len(assigned) == 2
        clean += len(assigned) == len(boxes) == 2
        for i, target in enumerate(targets):
            same = [b for b in boxes if b.label == target.label]
            row = result[target.label]
            row['hits'] += i in assigned
            row['missed'] += i not in assigned
            row['extra'] += len(same) - int(i in assigned)
            row['bestIoU'].append(max((iou(b, target) for b in same), default=0.))
    for row in result.values():
        row['medianBestIoU'] = float(np.median(row.pop('bestIoU')))
    return dict(frames=len(truth), both=paired, bothWithoutExtras=clean, classes=result)


def filter_boxes(boxes, threshold):
    return [b for b in boxes if b.score >= threshold]


def calibrate(truth, predictions):
    """Use only the validation split. Keep the lower threshold in a tie."""
    grid = []
    for threshold in THRESHOLDS:
        filtered = [filter_boxes(p, threshold) for p in predictions]
        grid.append(dict(threshold=threshold, **score(truth, filtered)))
    best = max(grid, key=lambda x: x['bothWithoutExtras'])
    return dict(threshold=best['threshold'], grid=grid)

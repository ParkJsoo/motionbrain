"""Pinned offline YOLO proposals for the optional saved-photo selection path."""
from io import BytesIO
import math

import cv2
import numpy as np
from PIL import Image

from tools import replay_yolo_tracking as replay
from motionbrain_ros_bridge.vision_detection import apply_nms


DIRECT = {'cup': 'mug', 'scissors': 'scissors'}
SCREENS = {'tv', 'laptop', 'cell phone'}
EXCLUDE = SCREENS | {'remote', 'keyboard', 'mouse', 'bottle'}
MIN_SCORE = .20
REVIEW_SCORE = .50
TRUST_SCORE = .70


def read_image(path):
    if not path.is_file() or path.stat().st_size > 4_000_000:
        raise ValueError('expected a saved image up to 4 MB')
    raw = path.read_bytes()
    with Image.open(BytesIO(raw), formats=['PNG', 'JPEG']) as im:
        if (min(im.size) < 128 or im.width * im.height > 1920 * 1080 or getattr(im, 'is_animated', False)
                or im.mode != 'RGB' or 'transparency' in im.info or im.getexif().get(274, 1) != 1):
            raise ValueError('expected one upright opaque RGB photo, 128px minimum, up to 2073600 pixels')
        return replay.digest(raw), Image.fromarray(np.asarray(im))


def route(label, score):
    if label in EXCLUDE:
        return 'excluded'
    if label in DIRECT:
        return 'direct' if score >= TRUST_SCORE else 'confirm'
    if REVIEW_SCORE <= score < TRUST_SCORE:
        return 'review'
    return 'excluded'


def _detect(detector, config, rgb):
    ok, encoded = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if not ok:
        raise ValueError('cannot encode detector input')
    calls = detector.net.calls
    rows = list(detector.detect(encoded.tobytes(), config))
    if detector.net.calls != calls + 1:
        raise ValueError('incomplete YOLO detection')
    return rows


def proposals(image, model_path):
    raw = replay.read_file(model_path)
    digest = replay.digest(raw)
    if replay.MODELS.get(digest) != 'yolov5s' or replay.digest(replay.read_file(replay.LABELS)) != replay.LABELS_SHA:
        raise ValueError('expected pinned YOLOv5s and COCO labels')
    config = replay.DetectionConfig(mode='object', object_backend='opencv-dnn', object_input_size=640,
                                    object_min_confidence=MIN_SCORE, object_nms_threshold=0.)
    backend = cv2.dnn.readNetFromONNX(np.frombuffer(raw, np.uint8))
    net = replay.ReplayNet(backend, 'opencv-fast', MIN_SCORE)
    detector = replay.OpenCvDnnObjectDetector(net, replay.load_labels(str(replay.LABELS)))
    rgb = np.asarray(image)
    rows = _detect(detector, config, rgb)
    mirrored = not rows
    if mirrored:
        rows = _detect(detector, config, cv2.flip(rgb, 1))
    # The shared decoder returns unsuppressed rows at 0. Retain even the
    # suppressed display regions as masks, without counting duplicate boxes.
    screens = [row for row in rows if row.label in SCREENS]
    others = [row for row in rows if row.label not in SCREENS]
    kept = apply_nms(screens, .45)
    rows = kept + apply_nms(others, .45)
    if len(rows) > 8:
        raise ValueError('too many YOLO candidates')

    def original_box(row):
        x, y = row.x, row.y
        right, bottom = x + row.width, y + row.height
        if mirrored:
            x, right = image.width - right, image.width - x
        box = [max(0, math.floor(x)), max(0, math.floor(y)),
               min(image.width, math.ceil(right)), min(image.height, math.ceil(bottom))]
        if (box[0] >= box[2] or box[1] >= box[3] or not MIN_SCORE <= row.confidence <= 1
                or (row.frame_width, row.frame_height) != image.size):
            raise ValueError('invalid YOLO candidate')
        return box

    candidates = [dict(xyxy=original_box(row), yoloLabel=row.label, score=row.confidence,
                       route=route(row.label, row.confidence)) for row in rows]
    candidates.sort(key=lambda item: (item['xyxy'][1], item['xyxy'][0]))
    masks = [original_box(row) for row in screens if row not in kept]
    for item in candidates:
        x, y, right, bottom = item['xyxy']
        boxes = [other['xyxy'] for other in candidates if item is not other]
        if item['yoloLabel'] not in SCREENS:
            boxes.extend(masks)
        for a, b, c, d in boxes:
            if x < c and right > a and y < d and bottom > b:
                item['route'] = 'overlap'
                break
    return dict(sha256=digest, mirrored=mirrored, candidates=candidates)

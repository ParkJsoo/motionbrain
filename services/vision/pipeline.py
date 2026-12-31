"""Image decoding and detection geometry shared by serving and offline evaluation."""
from dataclasses import dataclass
import io

import cv2
import numpy as np
from PIL import Image

from learning import robot_yolo as yolo
from learning.robot_yolo_tracking import CUTOFF, select_pillar
from learning.yolo_tracking import Box as Candidate

from .contracts import Box, PillarSource

Size = tuple[int, int]
EXTERNAL = (1920, 1080)
CROP = (yolo.SIZE, yolo.SIZE)
PREVIEW = (640, 480)
PREVIEW_PAD = (yolo.SIZE - PREVIEW[1]) // 2


class TooManyDetections(ValueError):
    pass


class InvalidImage(ValueError):
    pass


def decode_image(raw: bytes, content_type: str, preview: bool) -> tuple[np.ndarray, Size]:
    allowed_sizes = (PREVIEW,) if preview else (EXTERNAL, CROP)
    try:
        if content_type == 'image/png':
            stream = io.BytesIO(raw)
            with Image.open(stream, formats=('PNG',)) as png:
                png.verify()
                # Pillow 12.2 checks through IDAT, leaving the IEND CRC unread.
                if stream.tell() + 4 != len(raw) or not raw.endswith(b'\0\0\0\0IEND\xaeB\x60\x82'):
                    raise InvalidImage
        with Image.open(io.BytesIO(raw), formats=('JPEG', 'PNG')) as image:
            if (Image.MIME[image.format] != content_type or image.size not in allowed_sizes
                    or image.mode != 'RGB' or 'transparency' in image.info
                    or getattr(image, 'is_animated', False)
                    or image.getexif().get(274, 1) != 1):
                raise InvalidImage
            size = image.size
            rgb = np.asarray(image)
    except Exception as exc:
        # Malformed image metadata may raise plugin-specific parsing errors.
        raise InvalidImage from exc
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if size == EXTERNAL:
        left, top, right, bottom = yolo.CROP
        bgr = cv2.resize(bgr[top:bottom, left:right], CROP, interpolation=cv2.INTER_AREA)
    elif size == PREVIEW:
        bgr = cv2.copyMakeBorder(bgr, PREVIEW_PAD, PREVIEW_PAD, 0, 0,
                                 cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return bgr, size


def project(box: Candidate, size: Size) -> Box | None:
    # Clip to the submitted image. No detection may live entirely in padding.
    if size == PREVIEW:
        top = max(0., box.y - PREVIEW_PAD)
        bottom = min(PREVIEW[1], box.y + box.h - PREVIEW_PAD)
        if bottom <= top:
            return None
        return Box(label=box.label, score=box.score, xywh=[box.x, top, box.w, bottom-top])
    left, top, right, bottom = yolo.CROP if size == EXTERNAL else (0, 0, *CROP)
    sx, sy = (right - left) / yolo.SIZE, (bottom - top) / yolo.SIZE
    return Box(label=box.label, score=box.score,
                xywh=[left + box.x*sx, top + box.y*sy, box.w*sx, box.h*sy])


@dataclass(frozen=True)
class Observations:
    candidates: list[Candidate]
    boxes: list[Box]
    pillar: Box | None
    source: PillarSource


def postprocess(image: np.ndarray, output: np.ndarray, size: Size,
                *, max_boxes: int | None = None) -> Observations:
    """Keep raw boxes for scoring and project visible boxes once for clients."""
    candidates, boxes = [], []
    for candidate in yolo.filter_boxes(yolo.decode(output), CUTOFF):
        projected = project(candidate, size)
        if projected is None:
            continue
        if max_boxes is not None and len(boxes) >= max_boxes:
            raise TooManyDetections
        candidates.append(candidate)
        boxes.append(projected)

    pillars = [b for b in candidates if b.label == yolo.CLASSES[0]]
    pillar, source = select_pillar(image, pillars, True)
    if (size == PREVIEW and pillar and (pillar.y <= PREVIEW_PAD
                                      or pillar.y + pillar.h >= PREVIEW_PAD + PREVIEW[1])):
        pillar, source = None, 'ambiguous_or_rejected'
    return Observations(candidates, boxes, project(pillar, size) if pillar else None, source)

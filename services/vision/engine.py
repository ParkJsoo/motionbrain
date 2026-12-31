"""Single-frame external-camera observations. No stream state or camera access."""
import io
import json
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
from PIL import Image

from learning import robot_yolo as yolo
from learning.robot_yolo_tracking import CUTOFF, select_pillar
from learning.yolo_runtime import COREML, float_model

from .contracts import MAX_BOXES, Detection, ModelInfo

EXTERNAL = (1920, 1080)
CROP = (yolo.SIZE, yolo.SIZE)
PREVIEW = (640, 480)
PREVIEW_PAD = (yolo.SIZE - PREVIEW[1]) // 2
PROVIDERS = {'ort-cpu': 'CPUExecutionProvider', 'coreml': COREML}


class TooManyDetections(ValueError):
    pass


class InvalidImage(ValueError):
    pass


def decode_image(raw, content_type, preview=False):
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


def project(box, size):
    # Clip to the submitted image. No detection may live entirely in padding.
    if size == PREVIEW:
        top = max(0., box.y - PREVIEW_PAD)
        bottom = min(PREVIEW[1], box.y + box.h - PREVIEW_PAD)
        if bottom <= top:
            return None
        return dict(label=box.label, score=box.score, xywh=[box.x, top, box.w, bottom-top])
    left, top, right, bottom = yolo.CROP if size == EXTERNAL else (0, 0, *CROP)
    sx, sy = (right - left) / yolo.SIZE, (bottom - top) / yolo.SIZE
    return dict(label=box.label, score=box.score,
                xywh=[left + box.x*sx, top + box.y*sy, box.w*sx, box.h*sy])


def elapsed(start, end):
    return round((end - start) / 1_000_000, 3)


class Engine:
    def __init__(self, directory: Path, engine: str):
        receipt = json.loads(yolo.read(directory / 'trained.json'))
        plan = receipt['plan']
        if (tuple(plan['classes']) != yolo.CLASSES or plan['score'] != yolo.SCORE
                or plan['nms'] != yolo.NMS or plan['controlEligible'] is not False):
            raise ValueError('unexpected detector contract')
        raw = yolo.read(directory / 'model.onnx', receipt['sha256'])
        provider = PROVIDERS[engine]
        if provider not in ort.get_available_providers():
            raise RuntimeError('requested provider unavailable')
        cv2.setNumThreads(1)
        cv2.ocl.setUseOpenCL(False)
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        settings = {}
        if provider == COREML:
            settings = dict(ModelFormat='MLProgram', MLComputeUnits='ALL', RequireStaticInputShapes='1',
                            SpecializationStrategy='FastPrediction')
            options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_BASIC
            options.add_session_config_entry('session.disable_cpu_ep_fallback', '1')
        # The streaming benchmark profiles every call to disk. Serving never collects a trace.
        graph = float_model(raw)
        self.session = ort.InferenceSession(graph, options, providers=[(provider, settings)])
        self.session.disable_fallback()
        if self.session.get_providers()[0] != provider:
            raise RuntimeError('provider fallback')
        yolo.decode(self.forward(np.zeros((1, 3, *CROP), dtype=np.float32)))
        self.info = ModelInfo(modelSha256=receipt['sha256'], graphSha256=yolo.sha(graph), provider=provider,
                         runtime=ort.__version__, opencv=cv2.__version__, classes=yolo.CLASSES,
                         externalSize=EXTERNAL, previewSize=PREVIEW, cropXYXY=yolo.CROP, inputSize=CROP, cutoff=CUTOFF,
                         nms=yolo.NMS, pipeline='single-frame-v1', controlEligible=False)

    def forward(self, tensor):
        return self.session.run(['output0'], {'images': tensor})[0]

    def predict(self, raw, content_type, frame_id, preview=False):
        start = time.perf_counter_ns()
        image, size = decode_image(raw, content_type, preview)
        tensor = yolo.blob(image)
        prepared = time.perf_counter_ns()
        output = self.forward(tensor)
        inferred = time.perf_counter_ns()
        boxes = yolo.filter_boxes(yolo.decode(output), CUTOFF)
        if preview:
            boxes = [box for box in boxes if project(box, size) is not None]
        if len(boxes) > MAX_BOXES:
            raise TooManyDetections
        pillar, source = select_pillar(image, [b for b in boxes if b.label == yolo.CLASSES[0]], True)
        if (preview and pillar and (pillar.y <= PREVIEW_PAD
                                    or pillar.y + pillar.h >= PREVIEW_PAD + PREVIEW[1])):
            pillar, source = None, 'ambiguous_or_rejected'
        result = dict(sourceFrameId=frame_id, detectionSourceFrameId=frame_id,
                      imageSha256=yolo.sha(raw), cropSha256=yolo.sha(image.tobytes()),
                      imageSize=size, modelSha256=self.info.modelSha256,
                      boxes=[project(b, size) for b in boxes],
                      pillarSource=source, pillar=project(pillar, size) if pillar else None,
                      controlEligible=False)
        done = time.perf_counter_ns()
        result['timingMs'] = dict(preprocess=elapsed(start, prepared), inference=elapsed(prepared, inferred),
                                  postprocess=elapsed(inferred, done), total=elapsed(start, done))
        return Detection(**result)

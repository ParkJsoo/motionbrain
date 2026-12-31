"""Validate a detector artifact and warm a single ONNX Runtime provider."""
import json
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

from learning import robot_yolo as yolo
from learning.robot_yolo_tracking import CUTOFF
from learning.yolo_runtime import COREML, float_model

from .contracts import ModelInfo
from .pipeline import CROP, EXTERNAL, PREVIEW

PROVIDERS = {'ort-cpu': 'CPUExecutionProvider', 'coreml': COREML}


class OnnxModel:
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
        self.info = ModelInfo(
            modelSha256=receipt['sha256'], graphSha256=yolo.sha(graph), provider=provider,
            runtime=ort.__version__, opencv=cv2.__version__, classes=yolo.CLASSES,
            externalSize=EXTERNAL, previewSize=PREVIEW, cropXYXY=yolo.CROP, inputSize=CROP,
            cutoff=CUTOFF, nms=yolo.NMS, pipeline='single-frame-v1', controlEligible=False)

    def forward(self, tensor: np.ndarray) -> np.ndarray:
        return self.session.run(['output0'], {'images': tensor})[0]

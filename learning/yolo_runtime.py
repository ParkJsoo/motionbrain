"""Offline YOLOv5 v7.0 adapters. Keep the existing letterbox, scaling and NMS."""
from bisect import bisect_right
import hashlib
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

MODELS = {
    '8bc25a47abdbe2fd23e30eb948746bf856b031ea3cc815166687f52db9f8c659': 'yolov5s',
    '04f0e55c26f58d17145b36045780fe1250d5bd2187543e11568e5141d05b3262': 'yolov5n',
}
ENGINES = ('opencv', 'opencv-fast', 'ort-cpu', 'coreml')
COREML = 'CoreMLExecutionProvider'


def candidates(output, threshold):
    """Reduce fixed YOLOv5 heads to the decoder's Nx6 xyxy, score, class format."""
    if output.shape != (1, 25200, 85) or output.dtype != np.float32:
        raise ValueError('unexpected YOLOv5 output')
    rows = output[0]
    # For sigmoid class probabilities, objectness is an upper bound on confidence.
    # Use float64 for products and corners, as in the scalar decoder.
    obj = rows[:, 4].astype(np.float64)
    if not np.all((obj >= 0) & (obj <= 1)):
        raise ValueError('invalid objectness')
    selected = rows[obj >= threshold].astype(np.float64)
    if not np.isfinite(selected).all():
        raise ValueError('invalid candidate')
    labels = np.argmax(selected[:, 5:], axis=1)
    best = selected[np.arange(len(labels)), 5 + labels]
    if not np.all((best >= 0) & (best <= 1)):
        raise ValueError('invalid class probability')
    scores = selected[:, 4] * best
    keep = scores >= threshold
    center = selected[keep, :2]
    half = selected[keep, 2:4] / 2
    return np.column_stack((center - half, center + half, scores[keep], labels[keep]))


def float_model(raw):
    """Widen the two pinned static graphs in memory so Core ML can accept them."""
    import onnx
    from onnx import TensorProto, numpy_helper
    model = onnx.load_model_from_string(raw)
    for value in [*model.graph.input, *model.graph.output]:
        if value.type.tensor_type.elem_type == TensorProto.FLOAT16:
            value.type.tensor_type.elem_type = TensorProto.FLOAT
    constants = [attr.t for node in model.graph.node for attr in node.attribute
                 if attr.type == onnx.AttributeProto.TENSOR]
    for tensor in [*model.graph.initializer, *constants]:
        if tensor.data_type == TensorProto.FLOAT16:
            array = numpy_helper.to_array(tensor).astype(np.float32)
            tensor.CopyFrom(numpy_helper.from_array(array, name=tensor.name))
    onnx.checker.check_model(model)
    return model.SerializeToString()


def verify_profile(events, calls):
    # The session is sequential. Require a Core ML kernel inside each forward
    # interval, even when a single inference is partitioned into multiple nodes.
    runs = sorted((e['ts'], e['ts'] + e['dur']) for e in events if e['name'] == 'model_run')
    starts = [start for start, _ in runs]
    if (calls != len(runs) or any(start >= end for start, end in runs)
            or any(end > start for (_, end), (start, _) in zip(runs, runs[1:]))):
        raise ValueError('incomplete or overlapping inference intervals')
    counts = [0] * calls
    for e in events:
        if e['cat'] != 'Node' or not e['name'].endswith('_kernel_time'):
            continue
        i = bisect_right(starts, e['ts']) - 1
        if (e['args'].get('provider') != COREML or i < 0 or e['dur'] <= 0
                or e['ts'] + e['dur'] > runs[i][1]):
            raise ValueError('unexpected provider or kernel outside inference interval')
        counts[i] += 1
    if not counts or min(counts) == 0:
        raise ValueError('missing Core ML kernel')
    return dict(runs=calls, kernelEvents={COREML: sum(counts)})


class OrtNet:
    """Small net interface used by OpenCvDnnObjectDetector; no runtime fallback."""

    def __init__(self, raw, engine, output, *, fast_prediction=False):
        import onnx
        import onnxruntime as ort

        if fast_prediction and engine != 'coreml':
            raise ValueError('fast prediction requires Core ML')
        if engine not in ('ort-cpu', 'coreml'):
            raise ValueError('unknown ONNX runtime')
        provider = COREML if engine == 'coreml' else 'CPUExecutionProvider'
        if provider not in ort.get_available_providers():
            raise RuntimeError(f'{provider} unavailable')
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        settings = {}
        if engine == 'coreml':
            settings = dict(ModelFormat='MLProgram', MLComputeUnits='ALL', RequireStaticInputShapes='1')
            if fast_prediction:
                settings['SpecializationStrategy'] = 'FastPrediction'
            options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_BASIC
            options.add_session_config_entry('session.disable_cpu_ep_fallback', '1')
            options.enable_profiling = True
            options.profile_file_prefix = str(output / 'coreml')
        graph = float_model(raw)
        self.session = ort.InferenceSession(graph, sess_options=options, providers=[(provider, settings)])
        self.session.disable_fallback()
        if self.session.get_providers()[0] != provider:
            raise RuntimeError('requested provider did not initialize')
        self.info = dict(onnx=onnx.__version__, onnxruntime=ort.__version__, provider=provider,
                         settings=settings, graphSha256=hashlib.sha256(graph).hexdigest())

    def setInput(self, blob):
        self.blob = blob

    def forward(self):
        return self.session.run(['output0'], {'images': self.blob})[0]


class ReplayNet:
    """Time the forward pass separately from preprocessing, decoding and tracking."""

    def __init__(self, net, engine, threshold):
        self.net = net
        self.engine = engine
        self.threshold = threshold
        self.calls = 0
        self.forward_ms = None

    def setInput(self, blob):
        self.net.setInput(blob)

    def forward(self):
        start = perf_counter_ns()
        output = self.net.forward()
        self.forward_ms = (perf_counter_ns() - start) / 1e6
        self.calls += 1
        return output if self.engine == 'opencv' else candidates(output, self.threshold)

    def finish(self):
        if self.engine == 'coreml':
            profile = Path(self.net.session.end_profiling())
            if self.calls:
                return verify_profile(json.loads(profile.read_bytes()), self.calls)
        return None

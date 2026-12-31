"""Compare the deployed YOLO graph with native Core ML on saved crops only."""
import argparse
from collections import Counter
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np
import onnx
from onnx import helper, numpy_helper

from learning import robot_yolo as yolo
from learning.robot_yolo_tracking import CUTOFF, select_pillar
from .compare import compare
from .engine import CROP, Engine, project

# This small MIL translation is specific to the static v4 graph, including its
# symmetric padding, nearest-neighbour 2x resize, and three decoded heads.
V4 = '109a6d44c4c2fbee8212abc538406f67ef05a8215b6ed5c0409fde8902b7751d'
UNITS = ('CPU_ONLY', 'CPU_AND_GPU', 'CPU_AND_NE', 'ALL')


def convert(raw, precision):
    if yolo.sha(raw) != V4:
        raise ValueError('expected the two-class YOLOv5s v4 export')
    import coremltools as ct
    from coremltools.converters.mil import Builder as mb

    graph = onnx.load_model_from_string(raw).graph

    @mb.program(input_specs=[mb.TensorSpec(shape=(1, 3, *CROP))], opset_version=ct.target.macOS15)
    def program(images):
        values = {t.name: numpy_helper.to_array(t) for t in graph.initializer}
        values['images'] = images
        for node in graph.node:
            args = [values[k] for k in node.input if k]
            attrs = {a.name: helper.get_attribute_value(a) for a in node.attribute}
            op = node.op_type
            if op == 'Constant':
                value = numpy_helper.to_array(attrs['value'])
                if value.dtype == np.int64:
                    value = value.astype(np.int32)
            elif op == 'Conv':
                value = mb.conv(x=args[0], weight=args[1], bias=args[2], strides=attrs['strides'],
                                pad_type='custom', pad=attrs['pads'])
            elif op == 'MaxPool':
                value = mb.max_pool(x=args[0], kernel_sizes=attrs['kernel_shape'],
                                    strides=attrs['strides'], pad_type='custom', pad=attrs['pads'])
            elif op == 'Resize':
                value = mb.upsample_nearest_neighbor(x=args[0], scale_factor_height=2,
                                                     scale_factor_width=2)
            elif op == 'Sigmoid':
                value = mb.sigmoid(x=args[0])
            elif op in ('Add', 'Mul', 'Pow'):
                value = getattr(mb, op.lower())(x=args[0], y=args[1])
            elif op == 'Concat':
                value = mb.concat(values=args, axis=attrs['axis'])
            elif op == 'Reshape':
                value = mb.reshape(x=args[0], shape=args[1])
            elif op == 'Transpose':
                value = mb.transpose(x=args[0], perm=attrs['perm'])
            elif op == 'Split':
                parts = mb.split(x=args[0], split_sizes=args[1], axis=attrs['axis'])
                values.update(zip(node.output, parts, strict=True))
                continue
            else:
                raise ValueError(op)
            values[node.output[0]] = value
        return mb.identity(x=values['output0'], name='output0')

    return ct.convert(program, source='milinternal', convert_to='mlprogram',
                      minimum_deployment_target=ct.target.macOS15, compute_precision=precision,
                      inputs=[ct.TensorType(name='images', shape=(1, 3, *CROP), dtype=np.float32)],
                      outputs=[ct.TensorType(name='output0', dtype=np.float32)])


def devices(plan):
    counts = Counter()
    for op in plan.model_structure.program.functions['main'].block.operations:
        if op.operator_name == 'const':
            continue
        usage = plan.get_compute_device_usage_for_mlprogram_operation(op)
        device = usage.preferred_compute_device if usage else None
        counts[type(device).__name__ if device else 'unknown'] += 1
    if not counts:
        raise ValueError('empty Core ML compute plan')
    return dict(counts)


def detect(image, output):
    boxes = yolo.filter_boxes(yolo.decode(output), CUTOFF)
    pillar, source = select_pillar(image, [b for b in boxes if b.label == yolo.CLASSES[0]], True)
    return dict(cropSha256=yolo.sha(image.tobytes()), boxes=[project(b, CROP) for b in boxes],
                pillar=project(pillar, CROP) if pillar else None, pillarSource=source), boxes


def measure(frames, forward):
    # Materialize predictions synchronously. Keep image preparation and NMS out
    # of the clock, and check the complete output (including warm-up).
    yolo.decode(forward(yolo.blob(frames[0][1])))
    results, predictions, ms = {}, [], []
    for name, image, _ in frames:
        tensor = yolo.blob(image)
        start = perf_counter_ns()
        output = forward(tensor)
        ms.append((perf_counter_ns() - start) / 1e6)
        results[name], boxes = detect(image, output)
        predictions.append(boxes)
    quality = yolo.score([truth for _, _, truth in frames], predictions)
    return results, dict(p50Ms=float(np.median(ms)), p95Ms=float(np.percentile(ms, 95)),
                         inferenceFps=len(ms) * 1000 / sum(ms), quality=quality, inferenceMs=ms)


def agreement(reference, results):
    if not reference or reference.keys() != results.keys():
        raise ValueError('incomplete frame set')
    rows = {k: compare(reference[k], results[k]) for k in reference}
    return dict(boxesAgree=sum(r['boxesAgree'] for r in rows.values()),
                pillarAgrees=sum(r['pillarAgrees'] for r in rows.values()),
                maxMatchedScoreDelta=max(r['scoreDelta'] for r in rows.values()),
                differences={k: dict(reference=reference[k], candidate=results[k])
                             for k, r in rows.items() if not (r['boxesAgree'] and r['pillarAgrees'])})


def native_forward(model):
    return lambda tensor: model.predict({'images': tensor})['output0']


def run(directory, dataset):
    import coremltools as ct
    from coremltools.models.compute_plan import MLComputePlan

    raw = yolo.read(directory / 'model.onnx', V4)
    groups, source = yolo.dataset(dataset)
    frames = [row for split in yolo.TEST_SPLITS for row in groups[split]]
    engine = Engine(directory, 'coreml')
    if engine.info.modelSha256 != V4:
        raise ValueError('reference model changed')
    forward = {'ortCoreML': engine.forward}
    plans = {}
    # Keep both owners alive: their compiled paths are temporary.
    owners = {}
    for precision in (ct.precision.FLOAT32, ct.precision.FLOAT16):
        owners[precision] = convert(raw, precision)
        compiled = owners[precision].get_compiled_model_path()
        for name in UNITS:
            key = f'{precision.name}-{name}'
            units = ct.ComputeUnit[name]
            plan = MLComputePlan.load_from_path(compiled, compute_units=units)
            plans[key] = devices(plan)
            forward[key] = native_forward(ct.models.CompiledMLModel(compiled, compute_units=units))

    rounds = []
    for order in (list(forward), list(reversed(forward))):
        measurements = {}
        outputs = {}
        for key in order:
            outputs[key], measurements[key] = measure(frames, forward[key])
        for key in order:
            measurements[key]['vsOrtCoreML'] = agreement(outputs['ortCoreML'], outputs[key])
        rounds.append(dict(order=order, results=measurements))
    return dict(reference=engine.info.model_dump(), coremltools=ct.__version__, manifestSha256=source['manifestSha256'],
                frameOrder={k: [row[0] for row in groups[k]] for k in yolo.TEST_SPLITS},
                preferredDevices=plans,
                rounds=rounds, controlEligible=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    yolo.write(args.output, run(args.model, args.dataset))

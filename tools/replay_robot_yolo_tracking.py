#!/usr/bin/env python3
"""Compare robot YOLO and causal OpenCV variants on identical, annotated saved frames."""
import argparse
from collections import Counter
from dataclasses import asdict
from itertools import groupby
import json
import math
from pathlib import Path
import re
import sys
from time import perf_counter_ns

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning import robot_yolo as data
from learning.robot_box_geometry import GripperGeometry
from learning.robot_gripper_verifier import GripperVerifier
from learning import robot_scale_check as scale_check
from learning.robot_yolo_tracking import CUTOFF, RECOVERY_CUTOFF, YOLO_PRIORITY, PillarTracker
from tools.train_robot_yolo import finish, runtime


def frames(root, manifest):
    rows = manifest['rows']
    if (not rows or len(rows) != manifest['frames'] or manifest['size'] != data.SIZE
            or tuple(manifest['classes']) != data.CLASSES or tuple(manifest['crop']) != data.CROP):
        raise ValueError('unexpected sequence contract')
    last, seen = -1, set()
    for i, row in enumerate(rows):
        seconds, digest = row['elapsed'], row['sourceSha256']
        if (type(row['index']) is not int or row['index'] != i
                or type(seconds) not in (float, int) or not math.isfinite(seconds)
                or seconds < 0 or seconds <= last or (i == 0 and seconds != 0)
                or not re.fullmatch('[0-9a-f]{64}', digest) or digest in seen):
            raise ValueError('invalid frame identity or time')
        seen.add(digest)
        last = seconds
        truth = [data.Box(**b) for b in row['truth']]
        if (tuple(b.label for b in truth) != data.CLASSES or
                any(b.score is not None or min(b.x, b.y) < 0 or
                    max(b.x+b.w, b.y+b.h) > data.SIZE for b in truth)):
            raise ValueError('expected one annotation per class')
        raw = data.read(root / 'crops' / f'{i:04}.png', row['sha256'])
        image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape != (data.SIZE, data.SIZE, 3):
            raise ValueError('invalid frame')
        yield i, seconds, image, truth


def top_one(detections):
    pillars = [b for b in detections if b.label == data.CLASSES[0]]
    others = [b for b in detections if b.label != data.CLASSES[0]]
    return ([max(pillars, key=lambda b: b.score)] if pillars else []) + others


def summarize(truth, predictions):
    result = data.score(truth, predictions)
    for label, stats in result['classes'].items():
        counts = [sum(b.label == label for b in boxes) for boxes in predictions]
        gaps = [len(list(g)) for n, g in groupby(counts) if n == 0]
        stats.update(emptyFrames=sum(gaps), gapRuns=len(gaps), longestGap=max(gaps, default=0),
                     multipleFrames=sum(n > 1 for n in counts))
    return result


def latency(ms):
    return dict(p50Ms=float(np.median(ms)), p95Ms=float(np.percentile(ms, 95)))


def location_comparison(truth, before, after):
    """Missing or ambiguous boxes get zero IoU. Pair center errors on common frames."""
    result = {}
    for label in data.CLASSES:
        overlap, errors = [], []
        for labels, old, new in zip(truth, before, after, strict=True):
            target = next(b for b in labels if b.label == label)
            pair = [[b for b in boxes if b.label == label] for boxes in (old, new)]
            overlap.append([data.iou(target, group[0]) if len(group) == 1 else 0. for group in pair])
            if all(len(group) == 1 for group in pair):
                errors.append([math.hypot(b.x-target.x+(b.w-target.w)/2, b.y-target.y+(b.h-target.h)/2)
                               for b, in pair])
        result[label] = dict(frames=len(overlap), paired=len(errors))
        for i, name in enumerate(('scaleCheck', 'geometry')):
            result[label][name] = dict(
                meanIoU=float(np.mean([o[i] for o in overlap])),
                at75=sum(o[i] >= .75 for o in overlap),
                pairedMeanCenterPx=float(np.mean([e[i] for e in errors])) if errors else None)
    return result


def replay(root, model, output, engine, verifier_training=None, gripper_templates=None, *,
           fast_prediction=False, geometry_only=False):
    if geometry_only and not gripper_templates:
        raise ValueError('geometry-only replay requires gripper templates')
    if fast_prediction and engine != 'coreml':
        raise ValueError('fast prediction requires Core ML')
    raw = data.read(root / 'manifest.json')
    manifest = json.loads(raw)
    receipt = json.loads(data.read(model / 'trained.json'))
    if (tuple(receipt['plan']['classes']) != data.CLASSES or receipt['plan']['score'] != data.SCORE
            or receipt['plan']['nms'] != data.NMS):
        raise ValueError('model and decoder disagree')
    weights = data.read(model / 'model.onnx', receipt['sha256'])
    verifiers = {}
    if verifier_training is not None:
        for key, watches in [('cameraOnly', False), ('verified', True)]:
            if geometry_only and key != 'verified':
                continue
            verifiers[key] = GripperVerifier(verifier_training, receipt['plan']['source'],
                                             watches=watches)
    geometry = None
    if gripper_templates:
        if verifier_training is None:
            raise ValueError('gripper templates require verifier training data')
        groups, source = data.dataset(verifier_training)
        if source != receipt['plan']['source']:
            raise ValueError('gripper templates must match the YOLO training dataset')
        geometry = GripperGeometry(groups['train'], gripper_templates)
        del groups
    output.mkdir(parents=True, exist_ok=False)
    net = runtime(weights, engine, output / 'inference', fast_prediction=fast_prediction)
    net.session.run(None, {'images': np.zeros((1, 3, data.SIZE, data.SIZE), np.float32)})
    trackers = {}
    if not geometry_only:
        trackers.update(combined=PillarTracker(), colorFirst=PillarTracker(prefer_yolo=False),
                        colorOnly=PillarTracker(0, use_flow=False, prefer_yolo=False),
                        local=PillarTracker(use_flow=False), longFlow=PillarTracker(2),
                        longLocal=PillarTracker(2, use_flow=False), recovered=PillarTracker(recover=True))
    trackers.update({key: PillarTracker(recover=True) for key in verifiers})
    truth, detect_ms, extra_ms = [], [], []
    baselines = [] if geometry_only else ['raw', 'topOne', 'lowerCutoff']
    variants = {key: [] for key in [*baselines, *trackers]}
    if verifiers:
        variants['scaleCheck'] = []
    geometry_ms = []
    if geometry:
        variants['geometry'] = []
    retry_ms = []
    counts = {key: Counter() for key in trackers}
    path = output / 'predictions.jsonl'

    timings = {name: [] for name in ('input', 'forward', 'postprocess', 'total')}

    def detect(image):
        nonlocal input_ns, forward_ns
        started = perf_counter_ns()
        tensor = data.blob(image)
        ready = perf_counter_ns()
        output_tensor = net.session.run(None, {'images': tensor})[0]
        forward_ns += perf_counter_ns() - ready
        input_ns += ready - started
        return data.decode(output_tensor)

    with path.open('x') as stream:
        for i, seconds, image, labels in frames(root, manifest):
            if verifiers:
                row = manifest['rows'][i]
                identities = {row['sourceSha256'], row['sha256'], data.sha(image.tobytes())}
                if identities & verifiers['verified'].training_hashes:
                    raise ValueError('replay image overlaps gripper training data')
            input_ns = forward_ns = 0
            start = perf_counter_ns()
            decoded = detect(image)
            detections = [] if geometry_only else data.filter_boxes(decoded, CUTOFF)
            detected = perf_counter_ns()
            predictions = {} if geometry_only else {'raw': detections}
            sources = {}
            for key, tracker in trackers.items():
                inputs = decoded if tracker.recover else detections
                if key in verifiers:
                    inputs = verifiers[key].filter(image, data.filter_boxes(decoded, RECOVERY_CUTOFF))
                predictions[key], sources[key] = tracker.step(i, seconds, image, inputs)
                if key == 'combined':
                    extra_ms.append((perf_counter_ns() - detected) / 1e6)
                counts[key][sources[key]] += 1
            detect_ms.append((detected - start) / 1e6)
            if not geometry_only:
                predictions['topOne'] = top_one(detections)
                predictions['lowerCutoff'] = data.filter_boxes(decoded, RECOVERY_CUTOFF)
            audit = {}
            if verifiers:
                start_check = perf_counter_ns()
                proposals = data.filter_boxes(decoded, scale_check.PROPOSAL_MIN)
                predictions['scaleCheck'], extra = scale_check.recheck(
                    image, proposals, predictions['verified'], verifiers['verified'], detect)
                if extra is not None:
                    retry_ms.append((perf_counter_ns() - start_check) / 1e6)
                    audit['scaleCheckMs'] = retry_ms[-1]
                if geometry:
                    start_geo = perf_counter_ns()
                    predictions['geometry'] = geometry.refine_frame(
                        image, predictions['scaleCheck'], proposals)
                    end = perf_counter_ns()
                    geometry_ms.append((end - start_geo) / 1e6)
                    audit['geometryMs'] = geometry_ms[-1]
                    if geometry_only:
                        # Both forwards count. Exclude input I/O, other trackers and log encoding.
                        total = end - start
                        stages = dict(input=input_ns, forward=forward_ns, total=total,
                                      postprocess=total-input_ns-forward_ns)
                        audit['pipelineMs'] = {k: v / 1e6 for k, v in stages.items()}
                        for key, value in audit['pipelineMs'].items():
                            timings[key].append(value)
                if extra is not None:
                    audit.update(proposals=[asdict(b) for b in proposals],
                                 scaled=[asdict(b) for b in data.filter_boxes(extra, RECOVERY_CUTOFF)])
            truth.append(labels)
            for key, boxes in predictions.items():
                variants[key].append(boxes)
            if not geometry_only:
                audit['combinedExtraMs'] = extra_ms[-1]
            row = dict(index=i, elapsed=seconds, sources=sources, detectMs=detect_ms[-1], **audit,
                       boxes={k: [asdict(b) for b in v] for k, v in predictions.items()})
            print(json.dumps(row, allow_nan=False), file=stream)
    retries = len(retry_ms)
    profile = finish(net, len(truth) + 1 + retries)
    summary = dict(manifestSha256=data.sha(raw), modelSha256=receipt['sha256'],
                   predictionsSha256=data.sha(data.read(path)), runtime=net.info,
                   threshold=CUTOFF, recoveryCutoff=RECOVERY_CUTOFF, yoloPriority=YOLO_PRIORITY,
                   profile=profile, controlEligible=False, opencvReportedThreads=cv2.getNumThreads(),
                   gripperVerifiers={k: v.info for k, v in verifiers.items()},
                   scaleCheckCalls=retries, scaleFactor=scale_check.SCALE,
                   scaleCheckExtra=latency(retry_ms) if retry_ms else None,
                   scaleProposalMin=scale_check.PROPOSAL_MIN,
                   detection=latency(detect_ms), sources=counts,
                   gapSeconds={key: t.max_gap_seconds for key, t in trackers.items()},
                   results={key: summarize(truth, pred) for key, pred in variants.items()})
    if geometry_only:
        summary['pipeline'] = {k: latency(v) for k, v in timings.items()}
        summary['processingFps'] = 1000 / float(np.mean(timings['total']))
    else:
        summary.update(trackingExtra=latency(extra_ms), combined=latency(np.add(detect_ms, extra_ms)))
    if geometry:
        summary.update(gripperTemplates=list(gripper_templates), geometryExtra=latency(geometry_ms),
                       location=location_comparison(truth, variants['scaleCheck'], variants['geometry']))
    data.write(output / 'evaluation.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True, help='completed robot YOLO training directory')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--verifier-training', type=Path,
                        help='YOLO training dataset with camera boxes for gripper and scale checks')
    parser.add_argument('--gripper-templates', nargs='+',
                        help='training sample names for optional geometry comparison')
    parser.add_argument('--engine', choices=('ort-cpu', 'coreml'), default='ort-cpu')
    parser.add_argument('--geometry-only', action='store_true',
                        help='time the verified tracker, scale check and geometry without other variants')
    parser.add_argument('--fast-prediction', action='store_true',
                        help='request Core ML compilation specialized for prediction speed')
    parser.add_argument('--opencv-parallel', action='store_true',
                        help='opt in to OpenCV parallel regions (macOS GCD manages concurrency)')
    args = parser.parse_args()
    # GCD ignores numeric worker limits. Keep the original serial default.
    cv2.setNumThreads(2 if args.opencv_parallel else 0)
    cv2.ocl.setUseOpenCL(False)
    result = replay(args.dataset, args.model, args.output, args.engine, args.verifier_training,
                    args.gripper_templates, fast_prediction=args.fast_prediction,
                    geometry_only=args.geometry_only)
    print(json.dumps({k: v['bothWithoutExtras'] for k, v in result['results'].items()}))


if __name__ == '__main__':
    main()

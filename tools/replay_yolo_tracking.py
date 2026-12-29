#!/usr/bin/env python3
"""Replay local MotionBrain JPEG sessions or a MOT15 training sequence, never live inputs."""
import argparse
from configparser import ConfigParser
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import sys
from time import perf_counter_ns

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from learning.yolo_tracking import Box, Tracker
from learning.yolo_runtime import ENGINES, MODELS, OrtNet, ReplayNet
from tools.evaluate_object_detector import DetectionConfig, OpenCvDnnObjectDetector
from motionbrain_ros_bridge.vision_detection import load_labels
from learning.yolo_scoring import score_mot, score_presence

LABELS = ROOT / 'config/coco80.labels'
LOCAL_CLASSES = ('cup', 'bottle', 'cell phone')
LABELS_SHA = '60e1f8d32bb673c5add80c98e228f1f8fbd2bd014e303f93378e5330426402b7'


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def read_file(path):
    # External archives use symlinks. Verify the final target before opening it.
    if not path.is_file():
        raise ValueError('expected regular input file')
    return path.read_bytes()


def session(directory):
    """Only fixed relative file names. Preserve failed capture slots and order."""
    if (directory / 'seqinfo.ini').is_file():
        raw = read_file(directory / 'seqinfo.ini')
        parser = ConfigParser(interpolation=None)
        parser.read_string(raw.decode())
        info = parser['Sequence']
        if info['name'] not in ('TUD-Campus', 'TUD-Stadtmitte'):
            raise ValueError('only MOT15 TUD-Campus and TUD-Stadtmitte are supported')
        n, fps = int(info['seqLength']), int(info['frameRate'])
        w, h = int(info['imWidth']), int(info['imHeight'])
        if (info['imDir'], info['imExt']) != ('img1', '.jpg') or min(n, fps, w, h) < 1:
            raise ValueError('unsupported sequence')
        slots = [{'frame': f'img1/{i:06d}.jpg'} for i in range(1, n + 1)]
        return dict(kind='MOT15', sourceSha256=digest(raw), fps=fps, shape=(h, w)), slots

    manifest = read_file(directory / 'manifest.json')
    labels = read_file(directory / 'labels.jsonl')
    info = json.loads(manifest)
    slots = [json.loads(line) for line in labels.splitlines()]
    if (info['schemaVersion'] != 'motionbrain.vision_dataset.v1'
            or info['label'] not in (*LOCAL_CLASSES, 'background')
            or not slots or len(slots) != info['requestedFrames']):
        raise ValueError('unexpected or incomplete session')
    for i, slot in enumerate(slots):
        if (slot['index'] != i or slot['label'] != info['label'] or type(slot['ok']) is not bool
                or not math.isfinite(slot['ts']) or (i and slot['ts'] <= slots[i-1]['ts'])
                or slot.get('frame') != (f'frames/{i:06d}.jpg' if slot['ok'] else None)):
            raise ValueError('invalid capture slot')
    if sum(slot['ok'] for slot in slots) != info['capturedFrames']:
        raise ValueError('inconsistent capture count')
    return dict(kind='presence', sourceSha256=digest(manifest), labelsSha256=digest(labels)), slots


def detect(detector, config, raw, labels):
    net = getattr(detector, 'net', None)
    before = net.calls if isinstance(net, ReplayNet) else None
    candidates = list(detector.detect(raw, config))
    # The shared detector can return [] on a failed color decode, before forward.
    if before is not None and net.calls != before + 1:
        raise ValueError('expected one forward call per detection')
    return [Box(c.label, c.x, c.y, c.width, c.height, c.confidence)
            for c in candidates if c.label in labels]


def timing(rows, fps):
    elapsed = [r['elapsedMs'] for r in rows if 'elapsedMs' in r]
    if not elapsed:
        return None
    # FIFO replay only. Individual runtimes exclude time waiting on earlier frames.
    late = None
    if fps:
        late, delay, period = 0, 0., 1000 / fps
        for ms in elapsed:
            delay = max(0., delay + ms - period)
            late += delay > 0
    forward = [r['forwardMs'] for r in rows if 'forwardMs' in r]
    return dict(simulatedLateFrames=late, frames=len(elapsed),
                yoloCalls=sum(r.get('source') == 'yolo' for r in rows),
                forwardP50Ms=float(np.median(forward)) if forward else None,
                p50Ms=float(np.median(elapsed)), p95Ms=float(np.percentile(elapsed, 95)),
                processingFps=len(elapsed) * 1000 / sum(elapsed),
                overFrameBudget=sum(ms > 1000 / fps for ms in elapsed) if fps else None)


def replay(directory, detector, config, every, log):
    if not 1 <= every <= 8:
        raise ValueError('unsupported detection interval')
    info, slots = session(directory)
    mot = info['kind'] == 'MOT15'
    if not mot and every != 1:
        raise ValueError('sparse tracking requires regularly sampled MOT frames')
    labels = ('person',) if mot else LOCAL_CLASSES
    tracker, rows, warmup_ms = Tracker(), [], None
    for i, slot in enumerate(slots):
        index = i + 1 if mot else i
        if not slot.get('frame'):
            row = dict(index=index, source='captureFailed')
        else:
            raw = read_file(directory / slot['frame'])
            if not mot and len(raw) != slot['frameBytes']:
                raise ValueError('frame size mismatch')
            if warmup_ms is None:
                start = perf_counter_ns()
                detect(detector, config, raw, labels)
                warmup_ms = (perf_counter_ns() - start) / 1e6
            start = perf_counter_ns()
            gray = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None or (mot and gray.shape != info['shape']):
                raise ValueError('invalid input image')
            if not mot and i and slot['ts'] - slots[i-1]['ts'] > 1.0:
                tracker.active.clear()
            observations = detect(detector, config, raw, labels) if i % every == 0 else None
            tracks = tracker.step(index, gray, observations)
            elapsed = (perf_counter_ns() - start) / 1e6
            row = dict(index=index, sha256=digest(raw), elapsedMs=elapsed,
                       source='flow' if observations is None else 'yolo',
                       tracks={k: asdict(v) for k, v in tracks.items()})
            if observations is not None and isinstance(getattr(detector, 'net', None), ReplayNet):
                row['forwardMs'] = detector.net.forward_ms
        rows.append(row)
        print(json.dumps(row, allow_nan=False), file=log, flush=True)

    if mot:
        truth = read_file(directory / 'gt/gt.txt')
        info['truthSha256'] = digest(truth)
        score = score_mot(rows, truth)
    else:
        score = score_presence(rows, slots[0]['label'], LOCAL_CLASSES)
    return dict(**info, slots=len(rows), warmupMs=warmup_ms,
                timing=timing(rows, info.get('fps')), score=score)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, nargs='+', required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--every', type=int, choices=range(1, 9), default=1)
    parser.add_argument('--engine', choices=ENGINES, default='opencv-fast')
    args = parser.parse_args()
    raw = read_file(args.model)
    model_sha = digest(raw)
    if model_sha not in MODELS or digest(read_file(LABELS)) != LABELS_SHA:
        raise ValueError('expected pinned YOLOv5s or YOLOv5n ONNX and COCO labels')
    if len(set(d.resolve() for d in args.dataset)) != len(args.dataset):
        raise ValueError('duplicate dataset')
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    config = DetectionConfig(mode='object', object_backend='opencv-dnn',
                             object_model=str(args.model), object_labels=str(LABELS),
                             object_input_size=640, object_min_confidence=.20, object_nms_threshold=.45)
    args.output.mkdir(parents=True, exist_ok=False)
    start = perf_counter_ns()
    if args.engine.startswith('opencv'):
        backend = cv2.dnn.readNetFromONNX(np.frombuffer(raw, np.uint8))
        runtime = dict(provider='opencv-dnn')
    else:
        backend = OrtNet(raw, args.engine, args.output)
        runtime = backend.info
    net = ReplayNet(backend, args.engine, config.object_min_confidence)
    detector = OpenCvDnnObjectDetector(net, load_labels(str(LABELS)))
    setup_ms = (perf_counter_ns() - start) / 1e6
    plan = dict(schema='motionbrain.yolo_replay.v2', modelSha256=model_sha, labelsSha256=LABELS_SHA,
                model=MODELS[model_sha], engine=args.engine, runtime=runtime, setupMs=setup_ms,
                opencv=cv2.__version__, numpy=np.__version__, every=args.every,
                confidence=config.object_min_confidence, nms=config.object_nms_threshold,
                inputSize=config.object_input_size, threads=cv2.getNumThreads(),
                datasets=[d.name for d in args.dataset], controlEligible=False)
    with (args.output / 'plan.json').open('x') as f:
        json.dump(plan, f, indent=2)
    results = []
    for i, directory in enumerate(args.dataset):
        with (args.output / f'{i:03d}.jsonl').open('x') as log:
            result = replay(directory, detector, config, args.every, log)
        results.append(result)
    profile = net.finish()
    with (args.output / 'evaluation.json').open('x') as f:
        json.dump(dict(plan=plan, results=results, profile=profile), f, allow_nan=False, indent=2)
    for i, result in enumerate(results):
        print(i, json.dumps(result['timing']), json.dumps(result['score']), flush=True)


if __name__ == '__main__':
    main()

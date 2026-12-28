#!/usr/bin/env python3
"""Read-only YOLO/OpenCV sidecar for an external-stream directory on macOS."""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning import robot_yolo as data
from learning.robot_box_geometry import GripperGeometry
from learning.robot_gripper_verifier import GripperVerifier
from learning.robot_yolo_stream import Recorder, Detector, consume
from tools.train_robot_yolo import runtime, finish


def run(args):
    root = args.stream.resolve(strict=True)
    output = args.output.resolve()
    if output.is_relative_to(root):
        raise ValueError('output must be outside the recording')
    reader = Recorder(root)
    receipt = json.loads(data.read(args.model / 'trained.json'))
    plan = receipt['plan']
    if tuple(plan['classes']) != data.CLASSES or plan['score'] != data.SCORE or plan['nms'] != data.NMS:
        raise ValueError('model and decoder disagree')
    weights = data.read(args.model / 'model.onnx', receipt['sha256'])
    verifier = GripperVerifier(args.verifier_training, plan['source'])
    groups, source = data.dataset(args.verifier_training)
    if source != plan['source']:
        raise ValueError('gripper templates must match the YOLO training dataset')
    geometry = GripperGeometry(groups['train'], args.gripper_templates)
    del groups
    output.mkdir(parents=True, exist_ok=False)
    net = runtime(weights, args.engine, output / 'inference', fast_prediction=args.fast_prediction)
    net.session.run(None, {'images': np.zeros((1, 3, data.SIZE, data.SIZE), np.float32)})
    detector = Detector(net, verifier, geometry)
    rows = output / 'predictions.jsonl'
    with rows.open('x') as stream:
        summary = consume(reader, detector, stream, follow=args.mode == 'follow',
                          max_age_ms=args.max_age_ms, timeout=args.idle_timeout)
    summary.update(profile=finish(net, detector.calls+1), runtime=net.info, calls=detector.calls,
                   crop=data.CROP, size=data.SIZE, templates=args.gripper_templates,
                   modelSha256=receipt['sha256'], predictionsSha256=data.sha(rows.read_bytes()))
    data.write(output / 'evaluation.json', summary)
    print(json.dumps(summary, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('replay', 'follow'), required=True)
    for name in ('stream', 'output', 'model', 'verifier-training'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--gripper-templates', nargs='+', required=True)
    parser.add_argument('--engine', choices=('coreml', 'ort-cpu'), required=True)
    parser.add_argument('--fast-prediction', action='store_true')
    parser.add_argument('--max-age-ms', type=float, default=500,
                        help='discard if PTS age upper estimate exceeds this many milliseconds')
    parser.add_argument('--idle-timeout', type=float, default=5, help='seconds awaiting next receipt')
    args = parser.parse_args()
    if args.fast_prediction and args.engine != 'coreml':
        parser.error('fast prediction requires Core ML')
    cv2.setNumThreads(0)
    cv2.ocl.setUseOpenCL(False)
    run(args)


if __name__ == '__main__':
    main()

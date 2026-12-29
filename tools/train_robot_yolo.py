#!/usr/bin/env python3
"""Offline YOLOv5s head transfer and evaluation on annotated robot images."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
from time import perf_counter_ns

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning import robot_yolo as data
from learning.yolo_runtime import OrtNet, verify_profile


def runtime(raw, engine, folder, *, fast_prediction=False):
    folder.mkdir(exist_ok=False)
    return OrtNet(raw, engine, folder, fast_prediction=fast_prediction)


def finish(net, calls):
    if net.info['provider'] == 'CPUExecutionProvider':
        return None
    events = json.loads(data.read(Path(net.session.end_profiling())))
    return verify_profile(events, calls)


def train(root, base, output, engine, pillar_occlusion=False, fingertip_occlusion=False):
    import onnx
    import torch
    from learning import robot_yolo_head as head

    torch.set_num_threads(1)
    backgrounds = {}
    groups, source = data.dataset(root, backgrounds=backgrounds)
    raw = data.read(base)
    initial, features, anchors = head.graphs(raw)
    output.mkdir(parents=True, exist_ok=False)
    plan = dict(source=source, baseSha256=data.sha(raw), classes=data.CLASSES,
                score=data.SCORE, nms=data.NMS, epochs=head.EPOCHS, seed=head.SEED,
                batch=head.BATCH, engine=engine, torch=torch.__version__, onnx=onnx.__version__,
                numpy=np.__version__, opencv=cv2.__version__, cameraRegions=len(backgrounds),
                pillarOcclusion=pillar_occlusion, fingertipOcclusion=fingertip_occlusion,
                controlEligible=False)
    data.write(output / 'plan.json', plan)
    net = runtime(features, engine, output / 'features')
    rng = np.random.default_rng(head.SEED)
    # Preserve the random draws for geometry and background cells across runs.
    occlusion_rng = np.random.default_rng(head.SEED + 1) if pillar_occlusion else None
    fingertip_rng = np.random.default_rng(head.SEED + 2) if fingertip_occlusion else None
    cache = []
    for name, image, boxes in groups['train']:
        # Apply the same crop transform to the optional background region.
        regions = boxes + ([backgrounds[name]] if name in backgrounds else [])
        for frame, transformed in head.augmented(image, regions, rng, occlusion_rng, fingertip_rng):
            truth = transformed[:len(boxes)]
            camera = transformed[-1] if name in backgrounds else None
            tensors = net.session.run(None, {'images': data.blob(frame)})
            cache.append(head.sample(tensors, truth, anchors, rng, camera))
    profile = finish(net, len(cache))
    print(f'Frozen features for {len(cache)} inputs', flush=True)
    with (output / 'loss.jsonl').open('x') as stream:
        def record(row):
            print(json.dumps(row, allow_nan=False), file=stream, flush=True)
            print(row, flush=True)
        layers = head.fit(cache, record)
    trained = head.export(initial, layers)
    with (output / 'model.onnx').open('xb') as f:
        f.write(trained)
    receipt = dict(plan=plan, sha256=data.sha(trained), profile=profile, inputs=len(cache),
                   runtime=net.info, parameters=sum(p.numel() for p in layers.parameters()))
    data.write(output / 'trained.json', receipt)
    return receipt


def validated_threshold(folder, receipt, runtime_info, validation):
    """Recompute the decision from the frozen validation predictions before testing."""
    doc = json.loads(data.read(folder / 'evaluation.json'))
    if (doc['source'] != receipt['plan']['source'] or doc['modelSha256'] != receipt['sha256']
            or doc['runtime'] != runtime_info or list(doc['results']) != ['val']):
        raise ValueError('validation run does not match this evaluation')
    raw = data.read(folder / 'predictions.jsonl', doc['predictionsSha256'])
    rows = [json.loads(line) for line in raw.splitlines()]
    if [(r['split'], r['name']) for r in rows] != [('val', name) for name, _, _ in validation]:
        raise ValueError('invalid validation samples')
    choice = data.calibrate([boxes for _, _, boxes in validation],
                            [[data.Box(**b) for b in r['detections']] for r in rows])
    if choice != doc['calibration']:
        raise ValueError('validation decision changed')
    return choice['threshold']


def evaluate(root, model_dir, output, engine, validation=None, test_dataset=None,
             reference_threshold=None):
    if validation is None and (test_dataset is not None or reference_threshold is not None):
        raise ValueError('test options require a completed validation run')
    identities = {}
    groups, source = data.dataset(root, identities=identities)
    receipt = json.loads(data.read(model_dir / 'trained.json'))
    plan = receipt['plan']
    if (source != plan['source'] or tuple(plan['classes']) != data.CLASSES
            or plan['score'] != data.SCORE or plan['nms'] != data.NMS):
        raise ValueError('changed dataset or scoring contract')
    raw = data.read(model_dir / 'model.onnx', receipt['sha256'])
    test_source = source
    if test_dataset is not None:
        replacement, test_source = data.fresh_tests(test_dataset, identities)
        groups.update(replacement)
    output.mkdir(parents=True, exist_ok=False)
    net = runtime(raw, engine, output / 'inference')
    splits = ['val'] if validation is None else data.TEST_SPLITS
    threshold = (data.SCORE if validation is None else
                 validated_threshold(validation, receipt, net.info, groups['val']))
    if reference_threshold is not None and not threshold <= reference_threshold <= 1.:
        raise ValueError('reference threshold must be at least the validated threshold and at most 1')
    # Warm up with a training frame, never an evaluation image.
    net.session.run(None, {'images': data.blob(groups['train'][0][1])})
    fixed = data.baseline(groups['train'])
    summary = {}
    calls = 1
    with (output / 'predictions.jsonl').open('x') as log:
        for split in splits:
            predictions, elapsed, labels = [], [], []
            for name, image, boxes in groups[split]:
                start = perf_counter_ns()
                tensor = net.session.run(None, {'images': data.blob(image)})[0]
                predicted = data.filter_boxes(data.decode(tensor), threshold)
                elapsed.append((perf_counter_ns() - start) / 1e6)
                calls += 1
                predictions.append(predicted)
                labels.append(boxes)
                row = dict(name=name, split=split, ms=elapsed[-1],
                           detections=[asdict(b) for b in predicted])
                print(json.dumps(row, allow_nan=False), file=log, flush=True)
            summary[split] = dict(model=data.score(labels, predictions),
                                  fixed=data.score(labels, [fixed] * len(labels)),
                                  p50Ms=float(np.median(elapsed)), p95Ms=float(np.percentile(elapsed, 95)))
            if reference_threshold is not None:
                reference = [data.filter_boxes(p, reference_threshold) for p in predictions]
                summary[split]['atReference'] = data.score(labels, reference)
    profile = finish(net, calls)
    result = dict(source=source, modelSha256=receipt['sha256'], runtime=net.info,
                  threshold=threshold, predictionsSha256=data.sha(data.read(output / 'predictions.jsonl')),
                  profile=profile, results=summary, controlEligible=False)
    if validation is None:
        result['calibration'] = data.calibrate(labels, predictions)
        print('Selected threshold', result['calibration']['threshold'])
    else:
        result.update(testSource=test_source, referenceThreshold=reference_threshold)
    data.write(output / 'evaluation.json', result)
    print(json.dumps(summary))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('train', 'validate', 'test'))
    parser.add_argument('--dataset', required=True, type=Path)
    parser.add_argument('--model', required=True, type=Path,
                        help='base ONNX for training, finished training directory for scoring')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--pillar-occlusion', action='store_true',
                        help='mask part of the pillar in one training variant per original')
    parser.add_argument('--fingertip-occlusion', action='store_true',
                        help='add synthetic fingers in the first transformed training variant')
    parser.add_argument('--validation', type=Path, help='completed validation directory for test only')
    parser.add_argument('--test-dataset', type=Path,
                        help='score a previous model on disjoint test splits of another dataset')
    parser.add_argument('--reference-threshold', type=float,
                        help='also score at a shared cutoff at or above the validated threshold')
    parser.add_argument('--engine', choices=('ort-cpu', 'coreml'), default='ort-cpu')
    args = parser.parse_args()
    if (args.pillar_occlusion or args.fingertip_occlusion) and args.mode != 'train':
        parser.error('occlusion options are for train only')
    if args.mode != 'test' and (args.test_dataset is not None or args.reference_threshold is not None):
        parser.error('--test-dataset and --reference-threshold are for test only')
    if (args.mode == 'test') != (args.validation is not None):
        parser.error('--validation is required for test and forbidden otherwise')
    cv2.setNumThreads(0)
    cv2.ocl.setUseOpenCL(False)
    if args.mode == 'train':
        train(args.dataset, args.model, args.output, args.engine,
              args.pillar_occlusion, args.fingertip_occlusion)
    else:
        evaluate(args.dataset, args.model, args.output, args.engine, args.validation,
                 args.test_dataset, args.reference_threshold)


if __name__ == '__main__':
    main()

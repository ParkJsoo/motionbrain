#!/usr/bin/env python3
"""Offline, fixed-photo comparison. No downloads, training, camera or robot I/O."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools import yolo_selection as yolo
from tools.grounding_dino import PROMPT, REVISION, SETTINGS, iou, load_dino
from tools.select_vlm_objects import CLASSES

DATA = ROOT / 'docs/assets/vlm-selection/multi-object.json'
DATA_SHA = '41428851d22ee9989ef08269c69f79d4c506ab7fc5ae68f31ef1f3bff74c697c'


def matched(gold, predicted, *, labels=True):
    """Maximum one-to-one matches. A locally best box may be needed by another object."""
    taken = {}

    def visit(i, seen):
        name, box = gold[i]
        for j, obj in enumerate(predicted):
            if j in seen or (labels and obj['label'] != name) or iou(box, obj['xyxy']) < .5:
                continue
            seen.add(j)
            if j not in taken or visit(taken[j], seen):
                taken[j] = i
                return True
        return False

    return sum(visit(i, set()) for i in range(len(gold)))


def score(scene, predicted, interpretations=None):
    """Hold the requested class set fixed across detectors. No scene-level veto here."""
    gold = [(name, b) for name, boxes in scene['gold'].items() for b in boxes]
    result = Counter(objects=len(gold), proposals=len(predicted),
                     located=matched(gold, predicted, labels=False), classified=matched(gold, predicted))
    for q in scene['queries']:
        targets = q['targets'] if interpretations is None else interpretations[q['command']]
        if (not isinstance(targets, list) or not all(name in CLASSES for name in targets)
                or len(set(targets)) != len(targets)):
            raise ValueError('expected a list of distinct supported target classes')
        wanted = [(name, b) for name, b in gold if name in q['targets']]
        selected = [o for o in predicted if o['label'] in targets]
        if not wanted:
            result['held' if not selected else 'falsePick'] += 1
            result[q['kind']] += int(not selected)
            continue
        result['requests'] += 1
        result['possible'] += matched(wanted, predicted, labels=False) == len(wanted)
        n = matched(wanted, selected)
        if n == len(wanted) == len(selected):
            result['exact'] += 1
            result[q['kind']] += 1
        elif not selected:
            result['miss'] += 1
        elif n == len(selected):
            result['partial'] += 1
        else:
            result['wrong'] += 1
    return result


def evaluate(images, yolo_path, dino_path):
    raw = DATA.read_bytes()
    if hashlib.sha256(raw).hexdigest() != DATA_SHA:
        raise ValueError('expected the original seven-photo annotations')
    scenes = json.loads(raw)
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    inputs = []
    for scene in scenes:
        digest, image = yolo.read_image(images / (scene['key'] + '.jpg'))
        if digest != scene['sha256'] or list(image.size) != scene['size']:
            raise ValueError('different input: ' + scene['key'])
        inputs.append(image)
    detect = load_dino(dino_path)
    totals = {name: Counter() for name in ('yolo', *SETTINGS)}
    rows = []
    for scene, image in zip(scenes, inputs, strict=True):
        baseline = yolo.proposals(image, yolo_path)
        # Include even excluded/overlapping detections: measure the proposal stage.
        boxes = [dict(xyxy=c['xyxy'], label=yolo.DIRECT.get(c['yoloLabel']),
                      phrase=c['yoloLabel'], score=c['score']) for c in baseline['candidates']]
        predictions = dict(yolo=boxes, **detect(image))
        for name, proposals in predictions.items():
            totals[name].update(score(scene, proposals))
        rows.append(dict(key=scene['key'], yoloMirrored=baseline['mirrored'], detections=predictions))
    return dict(controlEligible=False, dataSha256=DATA_SHA, yoloSha256=baseline['sha256'],
                dinoRevision=REVISION, prompt=PROMPT, thresholds=SETTINGS, totals=totals, rows=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', required=True, type=Path)
    parser.add_argument('--yolo-model', required=True, type=Path)
    parser.add_argument('--dino-dir', required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(evaluate(args.images, args.yolo_model, args.dino_dir), indent=2, allow_nan=False))

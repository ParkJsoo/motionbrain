#!/usr/bin/env python3
"""Compare paired local VLM responses with and without image-derived measurements."""
import argparse
import hashlib
from http.client import HTTPException
import json
from pathlib import Path
from statistics import median
import sys

import cv2
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning import vlm_panel_measurements as vision
from tools import evaluate_local_vlm as vlm

ARMS = ('image', 'imageWithPixels')
QUESTION = f"""{vlm.INTRO}
{vlm.DETAIL_LAYOUT}
Consider the distances from the pink square to the left and right jaw tips in
the top view, and the height of the block bottom above its resting position
in the side view. Use measured pixel distances when provided. Null means
unmeasured. A distance of 0 to 3 pixels is indistinguishable from zero;
8 pixels or more is a clear gap. A closed grip near the table does not show
whether the block is supported. In this case choose unknown.
{vlm.QUESTION}"""
COMPACT = """Classify the pink block. Top: two black jaw tips. Bottom: side view.
Use the image and, when available, prioritize the three measured distances in pixels.
1. Both jaw clearances <= 3 means closed. Both >= 8 means open. Otherwise unclear.
2. Height >= 8 means gap. Height within 3 of zero means on_table. Otherwise unclear.
3. closed + gap = air_held. open + on_table = released_standing.
Closed near the table cannot prove support: answer unknown. Null is missing.
Example: left 2, right 2, height 20 -> closed, gap, air_held.
Example: left 12, right 15, height 0 -> open, on_table, released_standing.
Example: left 1, right 2, height 1 -> closed, on_table, unknown.
Return jaws, base and state for the actual image."""
DESCRIBED = """Identify the state of the pink block from the two views.
Top: when the black jaw tips are flush against both pink edges, jaws are closed.
When there is space on both sides, jaws are open.
Bottom: if the bottom of the block is well above the table, base is gap.
If at resting height, base is on_table. Use the measured geometry if provided.
Report air_held for a raised block between closed jaws, released_standing for
an upright block on the table with open jaws, unknown for uncertain cases
including closed jaws near the tabletop where support cannot be determined.
Return jaws, base and state."""
LANDMARKS = """Inspect two close-ups of the pink block. Prefer measured geometry if given.
Top: black bars flush with both pink edges = closed. Wide clear spaces on
BOTH sides = open. Ignore the empty area above and below the jaws.
Bottom: imagine a horizontal line connecting the two blue ticks.
The bottom pink edge far above the line = gap. At the line = on_table.
Use unclear for missing evidence. Choose state from your two observations:
closed and gap -> air_held
open and on_table -> released_standing
closed and on_table -> unknown (support is invisible)
any other combination -> unknown. Return jaws, base and state."""
OBSERVATIONS = """Read two independent geometric features of the pink block.
Use the OpenCV descriptions when supplied, otherwise inspect the image.
sides (top view): flush if both black jaw tips are flush with the pink edges;
space if there is free space on both sides. Otherwise unclear.
height (bottom view): above if the bottom is well above resting height;
near if the bottom is near resting height. Otherwise unclear.
Use unclear for missing or ambiguous observations. Return sides and height."""
PROTOCOLS = {'distances': QUESTION, 'examples': COMPACT, 'described': DESCRIBED,
             'landmarks': LANDMARKS, 'observations': OBSERVATIONS}
SUFFIX = """
OpenCV measurements (pixels):
Left jaw to block: {leftPx}
Right jaw to block: {rightPx}
Height above resting position: {risePx}"""


def describe(key, value):
    if value is None:
        return 'unmeasured'
    if key == 'risePx':
        if abs(value) <= 3:
            return 'bottom near resting height'
        if value >= 8:
            return 'bottom well above resting height'
    elif 0 <= value <= 3:
        return 'jaw tip flush with pink edge'
    elif value >= 8:
        return 'space between jaw tip and pink edge'
    return 'uncertain'


def prompts(values, protocol='distances'):
    question = PROTOCOLS[protocol]
    numbers = {key: 'null' if value is None else f'{value:g}' for key, value in values.items()}
    if protocol in ('described', 'landmarks', 'observations'):
        numbers = {k: f'{numbers[k]} ({describe(k, v)})' for k, v in values.items()}
    questions = {'image': question, 'imageWithPixels': question + SUFFIX.format(**numbers)}
    if protocol == 'observations':
        questions['pixelsOnly'] = questions['imageWithPixels']
    return questions


def loaded_model(port, model):
    # Snapshot reported by Ollama, not an OS measurement of peak memory.
    models = vlm.request(port, '/api/ps')['models']
    matches = [m for m in models if m['name'] == model]
    if len(matches) != 1 or matches[0]['digest'] != vlm.pinned_digest(model):
        raise ValueError('expected the pinned model to be loaded')
    entry = matches[0]
    size, vram = entry['size'], entry['size_vram']
    if type(size) is not int or type(vram) is not int or size <= 0 or not 0 <= vram <= size:
        raise ValueError('invalid runtime memory counters')
    return {'sizeBytes': size, 'vramBytes': vram,
            'quantization': entry['details']['quantization_level']}


def prepare(dataset, reference, *, protocol='distances', model=vlm.MODEL):
    key_sha, cases = vlm.load_cases(dataset)
    ref_sha, raw = vlm.panel(reference)
    ref = vision.rgb(raw, (320, 300))
    plan = {'schema': 'motionbrain.paired_vlm.v1', 'model': model, 'digest': vlm.pinned_digest(model),
            'keySha256': key_sha, 'tableReferenceSha256': ref_sha,
            'tableBottomY': vision.reference_bottom(ref), 'opencv': cv2.__version__,
            'cropBox': list(vlm.DETAIL_BOX), 'options': vlm.OPTIONS, 'format': vlm.FORMAT,
            'protocol': protocol, 'prompt': PROTOCOLS[protocol],
            'measurementSuffix': SUFFIX, 'cases': [],
            'controlEligible': False, 'trainingEligible': False}
    if protocol == 'observations':
        plan.update(format=vlm.OBSERVATION_FORMAT, stateSource='observationRule',
                    schema='motionbrain.paired_observations.v1')
    panels = {}
    seen = set()
    for i, (name, truth, source_sha, panel) in enumerate(cases):
        detail = vlm.detail_panel(panel)
        sent = vision.landmark_panel(detail, plan['tableBottomY']) if protocol == 'landmarks' else detail
        digest = hashlib.sha256(sent).hexdigest()
        if digest in seen:
            raise ValueError('duplicate detail image')
        seen.add(digest)
        values = vision.measure(detail, ref)
        panels[name] = sent
        order = list(ARMS if i % 2 == 0 else reversed(ARMS))
        if protocol == 'observations':
            order.append('pixelsOnly')
        plan['cases'].append({'id': name, 'inputSha256': source_sha, 'sentSha256': digest,
                              'expected': truth, 'measurements': values,
                              'addedText': prompts(values, protocol)['imageWithPixels'][len(plan['prompt']):],
                              'order': order})
    return plan, panels


def agreement_only(answer, pixel_rule):
    """Offline veto only: never supply a different state for a model answer."""
    if answer['state'] == pixel_rule and answer['cluesConsistent'] is True:
        return answer['state']
    return 'unknown'


def summarize(rows):
    scores = {}
    arms = (*ARMS, 'pixelsOnly') if 'pixelsOnly' in rows[0] else ARMS
    for arm in arms:
        answers = [dict(row[arm], expected=row['expected']) for row in rows]
        scores[arm] = dict(vlm.score(answers), medianRequestMs=median(r['requestMs'] for r in answers))
        if answers[0].get('stateSource') == 'observationRule':
            # No state in the raw response, so internal contradictions do not apply.
            del scores[arm]['inconsistent']
    for key in ('pixelRule', 'agreementOnly'):
        correct = sum(r[key] == r['expected'] for r in rows)
        held = sum(r[key] == 'unknown' for r in rows)
        scores[key] = {'total': len(rows), 'correct': correct, 'wrong': len(rows) - correct - held,
                       'abstained': held}
    scores['gained'] = [r['id'] for r in rows
                        if r['image']['state'] != r['expected'] == r['imageWithPixels']['state']]
    scores['lost'] = [r['id'] for r in rows
                      if r['image']['state'] == r['expected'] != r['imageWithPixels']['state']]
    if 'pixelsOnly' in scores:
        # Hold the measurement text fixed and vary only the presence of the image.
        scores['withVsWithoutImage'] = {
            'sameObservations': sum(all(r['imageWithPixels'][k] == r['pixelsOnly'][k]
                                        for k in ('sides', 'height')) for r in rows),
            'sameState': sum(r['imageWithPixels']['state'] == r['pixelsOnly']['state'] for r in rows),
            'gained': [r['id'] for r in rows
                       if r['pixelsOnly']['state'] != r['expected'] == r['imageWithPixels']['state']],
            'lost': [r['id'] for r in rows
                     if r['pixelsOnly']['state'] == r['expected'] != r['imageWithPixels']['state']],
        }
    scores['missingMeasurements'] = sum(None in r['measurements'].values() for r in rows)
    return scores


def run(port, dataset, reference, output, *, protocol='distances', model=vlm.MODEL,
        record_memory=False):
    if not 1 <= port <= 65535:
        raise ValueError('invalid port')
    plan, panels = prepare(dataset, reference, protocol=protocol, model=model)
    plan['recordMemory'] = record_memory
    output.mkdir(parents=True, exist_ok=False)
    vlm.check_model(port, model)
    plan['ollama'] = vlm.request(port, '/api/version')['version']
    vlm.write_new(output / 'plan.json', plan)
    rows = []
    for case in plan['cases']:
        name = case['id']
        questions = prompts(case['measurements'], protocol)
        row = dict(case, pixelRule=vision.pixel_baseline(case['measurements']))
        for arm in case['order']:
            try:
                image = None if arm == 'pixelsOnly' else panels[name]
                row[arm] = vlm.predict(port, image, questions[arm], model=model,
                                       observations=protocol == 'observations')
                vlm.write_new(output / f'{name}-{arm}.json', row[arm])
            except (OSError, HTTPException, KeyError, TypeError, ValueError) as exc:
                vlm.write_new(output / 'failure.json', {'id': name, 'arm': arm, 'error': type(exc).__name__,
                                                        'completed': False, 'previousPairs': len(rows)})
                raise
        row['agreementOnly'] = agreement_only(row['imageWithPixels'], row['pixelRule'])
        rows.append(row)
    vlm.check_model(port, model)
    result = {'completed': True, 'plan': plan, 'rows': rows, 'score': summarize(rows)}
    if record_memory:
        result['loadedModel'] = loaded_model(port, model)
    vlm.write_new(output / 'evaluation.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, required=True)
    parser.add_argument('--reference', type=Path, required=True, help='separate 320x300 resting side crop')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--protocol', choices=PROTOCOLS, default='distances')
    parser.add_argument('--model', choices=vlm.MODEL_DIGESTS, default=vlm.MODEL)
    parser.add_argument('--record-memory', action='store_true', help='sample Ollama /api/ps after the last pair')
    parser.add_argument('--port', type=int, default=19538)
    args = parser.parse_args()
    cv2.setNumThreads(0)
    try:
        result = run(args.port, args.dataset, args.reference, args.output, protocol=args.protocol,
                     model=args.model, record_memory=args.record_memory)
    except (OSError, HTTPException, KeyError, TypeError, ValueError,
            Image.DecompressionBombError, cv2.error) as exc:
        print(f'Comparison incomplete: {exc}', file=sys.stderr)
        return 1
    print(json.dumps(result['score'], ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

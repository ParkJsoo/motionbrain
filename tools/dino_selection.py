"""Request-scoped selection on saved photos. No hardware or control integration."""
from itertools import combinations

from tools import grounding_dino as dino
from tools import select_vlm_objects as selection
from tools import yolo_selection as yolo

DIRECT_SCORE = .70
MAX_CANDIDATES = 8


def overlap(a, b):
    """Intersection as a fraction of the smaller area, including nested detections."""
    w = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    return w * h / min((r-x) * (bottom-y) for x, y, r, bottom in (a, b))


def candidates(rows, screens):
    items = []
    for row in rows:
        box = row['xyxy']
        terms = row['phrase'].strip().lower().split()
        options = [c for c in selection.CLASSES if c in terms]
        if any(overlap(box, screen) for screen in screens):
            route = 'screen'
        elif not options:
            route = 'unsupported'
        elif row['label'] and row['score'] >= DIRECT_SCORE:
            route = 'direct'
        else:
            route = 'confirm'
        items.append(dict(xyxy=box, phrase=row['phrase'], score=row['score'],
                          options=options, route=route))
    items.sort(key=lambda item: (item['xyxy'][1], item['xyxy'][0]))
    for i, item in enumerate(items, 1):
        item['id'] = i
    return items


def resolve(image, item, port, model):
    """The VLM sees the unpadded crop only, without the instruction or detector guesses."""
    label, ms = 'unknown', None
    if item['route'] == 'direct':
        label, = item['options']
    else:
        x, y, r, b = item['xyxy']
        short, long = sorted((r-x, b-y))
        if short < 28 or short * 448 < 28 * long:
            item['route'] = 'too_small'
        else:
            answer, ms = selection.classify(image, item['xyxy'], port, model)
            item['vlmLabel'] = answer
            if answer in item['options']:
                label = answer
    return dict(id=item['id'], xyxy=item['xyxy'], label=label, requestMs=ms)


def decide(objects, targets):
    selected = [obj for obj in objects if obj['label'] in targets]
    if not selected:
        return hold('no_match')
    if set(targets) != {o['label'] for o in selected}:
        return hold('incomplete_targets')
    # NMS has already removed duplicates at IoU > .45. Nested boxes can survive it.
    if any(overlap(a['xyxy'], b['xyxy']) >= .8 for a, b in combinations(selected, 2)):
        return hold('conflicting_boxes')
    return dict(status='single' if len(selected) == 1 else 'multiple',
                ids=[o['id'] for o in selected])


def hold(reason):
    return dict(status='hold', reason=reason, ids=[])


def run(image_path, instructions, port, model, folder):
    sha, image = yolo.read_image(image_path)
    detect = dino.load_dino(folder)
    rows = detect(image)['dino']
    screens = detect(image, screens=True) if rows else []
    items = candidates(rows, screens)
    active = [item for item in items if item['route'] in ('direct', 'confirm')]
    objects, results = {}, []
    if active:
        selection.vlm.check_model(port, model)
    for text in instructions:
        targets, ms = selection.hybrid_targets(text, port, model) if active else ([], None)
        relevant = [item for item in active if any(t in item['options'] for t in targets)]
        if not active:
            decision = hold('no_eligible_candidates' if items else 'no_candidates')
        elif not targets:
            decision = hold('unsupported_request')
        elif len(relevant) > MAX_CANDIDATES:
            decision = hold('too_many_candidates')
        else:
            for item in relevant:
                if item['id'] not in objects:
                    objects[item['id']] = resolve(image, item, port, model)
            decision = decide([objects[item['id']] for item in relevant], targets)
        results.append(dict(instruction=text, targets=targets, requestMs=ms, **decision))
    if active:
        selection.vlm.check_model(port, model)
    detector = dict(revision=dino.REVISION, prompt=dino.PROMPT, screenPrompt=dino.SCREEN_PROMPT,
                    screens=screens, candidates=items)
    return dict(schema='motionbrain.dino_selection.v1', controlEligible=False,
                inputSha256=sha, model=model, modelDigest=selection.vlm.pinned_digest(model),
                detector=detector, objects=[objects[i] for i in sorted(objects)], results=results)

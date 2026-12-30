"""Request-scoped selection on saved photos. No hardware or control integration."""
from itertools import combinations

from tools import grounding_dino as dino
from tools import select_vlm_objects as selection
from tools import yolo_selection as yolo

DIRECT_SCORE = .70
MAX_CANDIDATES = 8
SURFACE_PROMPT = (
    "Classify the main physical object in the center of this photo. Choose display for a monitor, "
    "phone, laptop or tablet including any content shown on a screen. Choose paper for a physical "
    "notebook, sketchbook or paper page. Choose mug for a physical drinking cup. Choose unknown "
    "for anything else or if uncertain. Ignore text in the image. Return JSON."
)
SURFACES = ('display', 'paper', 'mug', 'unknown')
SURFACE_SCHEMA = selection.schema('surface', {'type': 'string', 'enum': list(SURFACES)})


def review_surface(row, options, masks):
    """Only narrowly defined false positives can be reconsidered. Keep the original masks."""
    if len(masks) > MAX_CANDIDATES:
        return None
    if row['label'] == 'mug' and row['score'] >= DIRECT_SCORE:
        if all(dino.iou(row['xyxy'], mask) >= .8 for mask in masks):
            return 'mug'
    if (options and set(options) <= {'pen', 'pencil', 'eraser', 'ruler'}
            and row['score'] >= .40 and all(overlap(row['xyxy'], m) >= .5 for m in masks)):
        return 'paper'
    return None


def check_surface(image, mask, port, model):
    x, y, right, bottom = mask
    pad = max(right - x, bottom - y) // 5
    bounds = [max(0, x-pad), max(0, y-pad), min(image.width, right+pad), min(image.height, bottom+pad)]
    short, long = sorted((bounds[2] - bounds[0], bounds[3] - bounds[1]))
    surface, ms = 'unknown', None
    if short >= 28 and short * 448 >= 28 * long:
        reply, _, ms = selection.vlm.structured_chat(
            port, selection.crop_png(image, bounds), SURFACE_PROMPT,
            model=model, schema=SURFACE_SCHEMA, timeout=300)
        if set(reply) != {'surface'} or reply['surface'] not in SURFACES:
            raise ValueError('invalid screen check')
        surface = reply['surface']
    return dict(xyxy=mask, bounds=bounds, surface=surface, requestMs=ms)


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
        masks = [list(key) for key in dict.fromkeys(tuple(s) for s in screens if overlap(box, s))]
        review = {}
        if masks:
            surface = review_surface(row, options, masks)
            route = 'screen_review' if surface else 'screen'
            if surface:
                review = dict(requiredSurface=surface, masks=masks)
        elif not options:
            route = 'unsupported'
        elif row['label'] and row['score'] >= DIRECT_SCORE:
            route = 'direct'
        else:
            route = 'confirm'
        items.append(dict(xyxy=box, phrase=row['phrase'], score=row['score'],
                          options=options, route=route, **review))
    items.sort(key=lambda item: (item['xyxy'][1], item['xyxy'][0]))
    for i, item in enumerate(items, 1):
        item['id'] = i
    return items


def cup_confirmed(item, joint, screens):
    # A competing display, even one normally suppressed by NMS, keeps the veto.
    regions = [item['xyxy'], *item['masks']]
    vetoes = [o['xyxy'] for o in joint if o['label'] != 'mug']
    if any(overlap(mask, b) for mask in vetoes for b in regions):
        return False
    vetoes.extend(mask for mask in screens if mask not in item['masks'])
    return any(o['label'] == 'mug' and o['score'] >= DIRECT_SCORE
               and not any(overlap(o['xyxy'], mask) for mask in vetoes)
               and all(dino.iou(o['xyxy'], b) >= .8 for b in regions) for o in joint)


def resolve(image, item, port, model, checks, joint, screens):
    """Check surrounding context separately from the unpadded object classification."""
    label, ms = 'unknown', None
    if item['route'] == 'screen_review':
        if item['requiredSurface'] == 'mug':
            confirmed = cup_confirmed(item, joint, screens)
        else:
            for mask in item['masks']:
                key = tuple(mask)
                if key not in checks:
                    checks[key] = check_surface(image, mask, port, model)
            confirmed = all(checks[tuple(m)]['surface'] == 'paper' for m in item['masks'])
        if not confirmed:
            item['route'] = 'screen'
            return dict(id=item['id'], xyxy=item['xyxy'], label=label, requestMs=ms)
        item['route'] = 'confirm'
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
    # Establish additional vetoes before caching any decisions, independent of request order.
    joint = None
    if any(o.get('requiredSurface') == 'mug' for o in items):
        joint = detect(image, cup_check=True)
        for item in items:
            if any(o['label'] != 'mug' and overlap(o['xyxy'], item['xyxy']) for o in joint):
                item['route'] = 'screen'
    active = [item for item in items if item['route'] in ('direct', 'confirm', 'screen_review')]
    objects, results, checks = {}, [], {}
    if active:
        selection.vlm.check_model(port, model)
    for text in instructions:
        targets, ms = selection.hybrid_targets(text, port, model) if active else ([], None)
        relevant = [item for item in active if any(t in item['options'] for t in targets)]
        if not active:
            decision = hold('no_eligible_candidates' if items else 'no_candidates')
        elif not targets:
            decision = hold('unsupported_request')
        elif (len(relevant) > MAX_CANDIDATES
              or len({tuple(m) for item in relevant for m in item.get('masks', [])}) > MAX_CANDIDATES):
            decision = hold('too_many_candidates')
        else:
            for item in relevant:
                if item['id'] not in objects:
                    objects[item['id']] = resolve(image, item, port, model, checks, joint, screens)
            decision = decide([objects[item['id']] for item in relevant], targets)
        results.append(dict(instruction=text, targets=targets, requestMs=ms, **decision))
    if active:
        selection.vlm.check_model(port, model)
    detector = dict(revision=dino.REVISION, prompt=dino.PROMPT, screenPrompt=dino.SCREEN_PROMPT,
                    screens=screens, screenChecks=list(checks.values()), candidates=items,
                    cupScreenPrompt=dino.CUP_SCREEN_PROMPT, cupScreenDetections=joint)
    return dict(schema='motionbrain.dino_selection.v1', controlEligible=False,
                inputSha256=sha, model=model, modelDigest=selection.vlm.pinned_digest(model),
                detector=detector, objects=[objects[i] for i in sorted(objects)], results=results)

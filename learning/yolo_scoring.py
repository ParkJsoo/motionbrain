"""Diagnostics, not the official MOTChallenge metrics. Labels never enter the tracker."""
from collections import Counter, defaultdict

from learning.yolo_tracking import Box, match


def score_presence(rows, expected, labels):
    observed = [r for r in rows if r['source'] == 'yolo']
    counts = Counter()
    for row in observed:
        # One count per class and frame, independent of how many boxes were emitted.
        counts.update({b['label'] for b in row['tracks'].values()})
    return dict(expected=expected, captured=len(observed), captureFailed=len(rows) - len(observed),
                found={label: counts[label] for label in labels},
                anyTarget=sum(bool(r['tracks']) for r in observed))


def ground_truth(raw, count):
    frames = defaultdict(dict)
    for line in raw.decode().splitlines():
        f, ident, x, y, w, h, valid, _, _, _ = line.split(',')
        f, ident = int(f), int(ident)
        if not 1 <= f <= count or ident <= 0 or ident in frames[f] or float(valid) != 1:
            raise ValueError('expected complete MOT15 annotations without ignore regions')
        # MOT coordinates start at one. Keep even partially out-of-frame boxes.
        frames[f][ident] = Box('person', float(x) - 1, float(y) - 1, float(w), float(h))
    if len(frames) != count:
        raise ValueError('expected at least one annotation in every frame')
    return frames


def score_mot(rows, raw):
    truth = ground_truth(raw, len(rows))
    previous, previous_truth, held = {}, {}, {}
    hits = predictions = adjacent = same = changed = 0
    held_hits = held_predictions = 0
    for i, row in enumerate(rows, 1):
        if row['index'] != i or row['source'] not in ('yolo', 'flow'):
            raise ValueError('expected contiguous MOT frames')
        boxes = {int(k): Box(**v) for k, v in row['tracks'].items()}
        pairs = match(truth[i], boxes, .50)
        hits += len(pairs)
        predictions += len(boxes)
        adjacent += len(previous_truth.keys() & truth[i].keys())
        for ident in previous.keys() & pairs.keys():
            if previous[ident] == pairs[ident]:
                same += 1
            else:
                changed += 1
        previous, previous_truth = pairs, truth[i]
        # Counterfactual only. Never emit stale coordinates as tracker results.
        if row['source'] == 'yolo':
            held = boxes
        held_hits += len(match(truth[i], held, .50))
        held_predictions += len(held)
    total = sum(map(len, truth.values()))
    return dict(annotations=total, hits=hits, missed=total - hits, extra=predictions - hits,
                adjacent=adjacent, sameId=same, changedId=changed,
                unmatchedTransitions=adjacent - same - changed,
                holdLastHits=held_hits, holdLastExtra=held_predictions - held_hits)

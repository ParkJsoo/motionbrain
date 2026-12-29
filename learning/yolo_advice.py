"""Frame-local, observation-only second opinion for the stationary V2 approach."""
import json
import time

import cv2
import numpy as np

from learning import robot_yolo as data
from learning.action_execution import finite
from learning.artifacts import _decode_json
from learning.dual_view_policy import usable
from learning.relative_response_policy import distal_depth
from learning.sequence_approach import SequenceApproachPolicy, _same_scene
from learning.yolo_tracking import Box, iou


class AdviceBuffer:
    """One producer, one consumer. A busy or overwritten slot is a miss, never a wait."""

    def __init__(self, ctx):
        self.slots = [ctx.Array('c', 2048) for _ in range(8)]
        self.written = ctx.RawArray('d', len(self.slots))

    def publish(self, frame, row, wall_offset):
        i = frame['frameIndex'] % len(self.slots)
        slot = self.slots[i]
        raw = json.dumps(dict(row, pixelSha256=frame['pixelSha256'], wallOffset=wall_offset),
                         allow_nan=False).encode()
        if len(raw) >= len(slot.get_obj()) or not slot.acquire(False):
            return
        try:
            slot.get_obj().value = raw
            self.written[i] = time.monotonic()
        finally:
            slot.release()

    def snapshot(self, frame):
        i = frame['frameIndex'] % len(self.slots)
        slot = self.slots[i]
        if not slot.acquire(False):
            return None
        try:
            raw = slot.get_obj().value
            written = self.written[i]
        finally:
            slot.release()
        if raw:
            row = _decode_json(raw)
            if row['frameId'] == frame['frameId'] and row['pixelSha256'] == frame['pixelSha256']:
                checked = time.monotonic()
                row['delivery'] = dict(writtenAt=written, checkedAt=checked,
                                       clockDrift=abs(time.time()-checked-row.pop('wallOffset')))
                return row
        return None


def external_boxes(boxes):
    x, y, right, bottom = data.CROP
    sx, sy = (right-x)/data.SIZE, (bottom-y)/data.SIZE
    return [dict(b, x=x+sx*b['x'], y=y+sy*b['y'], w=sx*b['w'], h=sy*b['h']) for b in boxes]


def _pillar(boxes):
    if len(boxes) != 2 or sorted(b['label'] for b in boxes) != sorted(data.CLASSES):
        return None
    for b in boxes:
        x, y, w, h = (b[k] for k in 'xywh')
        if not (all(map(finite, (x, y, w, h))) and 0 <= x < x+w <= data.SIZE
                and 0 <= y < y+h <= data.SIZE):
            return None
    return next(b for b in external_boxes(boxes) if b['label'] == data.CLASSES[0])


def advise(policy, vote, frame, row, side, plan, *, historical=False):
    """Use only a completed, same-frame detection. Never modify the policy vote."""
    delivery = row.get('delivery') if row is not None and not historical else None
    evidence = dict(controlEligible=False, delivery=delivery,
                    timing='completion_only' if historical else 'shared_buffer')

    def excluded(reason):
        return dict(status='excluded', reason=reason, **evidence)

    if (type(policy) is not SequenceApproachPolicy or vote.get('activeCommandId') is not None
            or vote.get('closeCommandId') is not None or vote['action'] == 'hold'
            or vote['action'] != vote.get('modelAction') or not vote.get('features')
            or vote['action'] not in (vote.get('eligibleActions') or ())):
        return excluded('not_stationary_approach')
    at = vote['decidedAt']
    boundary = vote.get('candidateVerifiedOffAt')
    if not finite(boundary) or not usable(vote, boundary, at, plan['maxAge'], plan['maxSkew']):
        return excluded('pair_not_fresh')
    if row is None:
        return excluded('not_available')
    if (row.get('mode') != 'follow' or row.get('controlEligible') is not False
            or row.get('frameId') != vote['frameId'] or vote['frameId'] != frame['frameId']
            or row.get('index') != frame['frameIndex']
            or row.get('stdoutReadAt') != frame['stdoutReadAt']
            or row.get('sourceEarliest') != frame['sourceEarliest']
            or vote['extClock'] != dict(sourceEarliest=frame['sourceEarliest'],
                                         sourceLatest=frame['sourceLatest'], availableAt=frame['stdoutReadAt'])):
        return excluded('frame_mismatch')
    if row.get('status') != 'processed':
        return excluded('not_processed')
    delay = row.get('readToDetectionMs')
    if not finite(delay) or delay < 0:
        return excluded('invalid_time')
    completed = frame['stdoutReadAt'] + delay/1000
    if completed > at:
        return excluded('late')
    checked, drift = at, 0.
    if not historical:
        if not isinstance(delivery, dict):
            return excluded('no_delivery_clock')
        written, checked, drift = (delivery.get(k) for k in ('writtenAt', 'checkedAt', 'clockDrift'))
        if (not all(map(finite, (written, checked, drift))) or drift < 0
                or not completed <= written <= at <= checked):
            return excluded('delivery_outside_decision')
    if (checked + drift - frame['sourceEarliest'] > .5
            or not usable(vote, boundary, checked+drift, plan['maxAge'], plan['maxSkew'])):
        return excluded('detection_expired')
    try:
        pillar = _pillar(row['boxes'])
        if pillar is None:
            return excluded('ambiguous_boxes')
        f = vote['features']
        x, y, w, h = [round(pillar[k]) for k in 'xywh']
        if min(w, h) <= 0:
            return excluded('invalid_box')
        ox, oy, ow, oh = f['sideBox']
        # Keep the same measured jaw point and near image. Depth is measured
        # from the pillar top, so changing the reference requires a fresh ROI.
        alt = dict(f, sideBox=[x, y, w, h], width=w, height=h,
                   sx=f['sx'] + ox + ow/2 - x - w/2, sy=f['sy'] + oy - y)
        overlap = iou(Box('pink_pillar', ox, oy, ow, oh), Box(**pillar))
        if overlap < .5 or not _same_scene(f, alt):
            return excluded('pillar_mismatch')
        alt['distalDepth'] = distal_depth(np.asarray(side.convert('RGB')), alt['sideBox'])
        other = policy.decide(alt, eligible=vote['eligibleActions'])
        same = other['action'] == vote['action']
        return dict(status='support' if same else 'disagree', candidate=other['action'],
                    reason=other['reason'], pillarIoU=overlap, sideBox=alt['sideBox'],
                    supportedAction=vote['action'] if same else None, **evidence)
    except (ValueError, KeyError, TypeError, ArithmeticError, cv2.error):
        return excluded('invalid_observation')

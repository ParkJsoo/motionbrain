"""Fit three replacement 1x1 detection layers on frozen YOLOv5s feature maps."""
import numpy as np
import onnx
from onnx import helper, numpy_helper
import torch
from torch import nn
from torch.nn import functional as F

from learning.robot_yolo import CLASSES, SIZE, Box, sha
from learning.yolo_runtime import MODELS, float_model

STRIDES = (8, 16, 32)
CHANNELS = (128, 256, 512)
SAMPLES = (512, 384, 256)
SEED = 42
EPOCHS = 20
BATCH = 12


def graphs(raw):
    """Separate the frozen neck and read anchor sizes from the exact v7.0 export."""
    if MODELS.get(sha(raw)) != 'yolov5s':
        raise ValueError('expected pinned YOLOv5s v7.0')
    initial = float_model(raw)
    model = onnx.load_model_from_string(initial)
    nodes = {n.name: n for n in model.graph.node}
    features, anchors = [], []
    for i, (stride, channels) in enumerate(zip(STRIDES, CHANNELS)):
        x = nodes[f'/model.24/m.{i}/Conv'].input[0]
        features.append(helper.make_tensor_value_info(
            x, onnx.TensorProto.FLOAT, [1, channels, SIZE // stride, SIZE // stride]))
        constant = nodes[f'/model.24/Constant_{i * 8 + 6}'].attribute[0].t
        anchors.append(numpy_helper.to_array(constant)[0, :, 0, 0].copy())
    del model.graph.output[:]
    model.graph.output.extend(features)
    for n in list(model.graph.node):
        if n.name.startswith('/model.24/') or n.output[0] == 'onnx::Split_349':
            model.graph.node.remove(n)
    for t in list(model.graph.initializer):
        if t.name.startswith('model.24.'):
            model.graph.initializer.remove(t)
    onnx.checker.check_model(model)
    return initial, model.SerializeToString(), np.stack(anchors)


def export(initial, heads):
    model = onnx.load_model_from_string(initial)
    params = {t.name: t for t in model.graph.initializer}
    for i, head in enumerate(heads):
        for field, value in [('weight', head.weight[:, :, None, None]), ('bias', head.bias)]:
            key = f'model.24.m.{i}.{field}'
            params[key].CopyFrom(numpy_helper.from_array(value.detach().cpu().numpy(), name=key))
    # Preserve grid, strides and anchor decode. Replace 80 classes with two.
    for n in model.graph.node:
        if n.output[0] == 'onnx::Split_349':
            n.attribute[0].t.CopyFrom(numpy_helper.from_array(np.array([2, 2, 3], np.int64)))
        elif n.name.startswith('/model.24/Constant'):
            t = n.attribute[0].t
            if t.data_type == onnx.TensorProto.INT64:
                shape = numpy_helper.to_array(t).copy()
                shape[shape == 85] = 7
                t.CopyFrom(numpy_helper.from_array(shape))
    model.graph.output[0].type.tensor_type.shape.dim[2].dim_value = 7
    for prop in model.metadata_props:
        if prop.key == 'names':
            prop.value = str(dict(enumerate(CLASSES)))
    onnx.checker.check_model(model, full_check=True)
    return model.SerializeToString()


def targets(boxes, anchors, stride):
    """Encode positives in the native sigmoid space of the YOLOv5 decode."""
    side = SIZE // stride
    y = np.zeros((side, side, 3, 7), dtype=np.float32)
    for box in boxes:
        center = np.array([box.x + box.w / 2, box.y + box.h / 2]) / stride
        ratio = np.array([box.w, box.h]) / anchors
        valid = np.maximum(ratio, 1 / ratio).max(axis=1) < 3.5
        if not valid.any():
            continue
        # Cell containing the center and the nearest neighbor along each axis.
        x0, y0 = np.floor(center).astype(int)
        sx, sy = np.where(center - [x0, y0] < .5, -1, 1)
        for x, row in ((x0, y0), (x0 + sx, y0), (x0, y0 + sy)):
            if 0 <= x < side and 0 <= row < side:
                if y[row, x, valid, 4].any():
                    raise ValueError('conflicting anchor labels')
                y[row, x, valid, :2] = (center - [x, row] + .5) / 2
                y[row, x, valid, 2:4] = np.sqrt(ratio[valid]) / 2
                y[row, x, valid, 4] = 1
                y[row, x, valid, 5 + CLASSES.index(box.label)] = 1
    return y.reshape(-1, 3, 7)


def occlude_pillar(frame, pillar, rng):
    """Cover a narrow diagonal band while preserving both ends of the pillar."""
    import cv2
    if pillar.label != CLASSES[0]:
        raise ValueError('expected pillar annotation')
    center = pillar.y + rng.uniform(.33, .64) * pillar.h
    delta = rng.uniform(.055, .15) * pillar.h
    left = round(pillar.x - .10 * pillar.w)
    right = round(pillar.x + 1.10 * pillar.w)
    gray = int(rng.integers(15, 64))
    cv2.line(frame, (left, round(center + delta)), (right, round(center - delta)),
             (gray, gray, gray), max(1, round(pillar.h * rng.uniform(.10, .20))), cv2.LINE_AA)


def fingertip_overlap(frame, regions, rng):
    """Add synthetic rounded fingertips at one upper edge of a training pillar."""
    import cv2
    pillar = regions[0]
    if pillar.label != CLASSES[0]:
        raise ValueError('expected pillar annotation')
    # Approach from a side, leaving the lower part and opposite edge visible.
    width = pillar.w
    side = rng.choice([-1, 1])
    center = pillar.x + .5 * width
    for box in regions[1:]:
        if (box.x < center + 4*width and box.x + box.w > center - 4*width
                and box.y < pillar.y + .3*pillar.h and box.y + box.h > pillar.y - 4*width):
            side = -1 if box.x + box.w / 2 > center else 1
            break
    edge = pillar.x if side < 0 else pillar.x + width
    tip = pillar.y + rng.uniform(.05, .26) * pillar.h
    radius = rng.uniform(.30, .54) * width
    angle = rng.uniform(.10, .60)
    skin = np.array([(75, 74, 125), (86, 74, 146), (102, 122, 177),
                     (133, 151, 205), (55, 62, 103)], np.float32)
    color = skin[rng.integers(len(skin))] * rng.uniform(.85, 1.12)
    overlay = frame.copy()
    palm = (round(edge + side*width*2.3), round(tip - width*3.95))
    cv2.ellipse(overlay, palm, (round(1.86*width), round(1.7*width)), 0, 0, 360,
                tuple(map(float, color)), -1, cv2.LINE_AA)
    for i in range(3):
        r = max(1, round(radius * (1 - .07*i)))
        x = edge + side * (radius*.5 + i*width*.95)
        y = tip - r - i*.18*width
        # Each finger extends upward and bends toward the palm.
        points = np.int32([[round(x + side*width*dx), round(y - width*dy)]
                           for dx, dy in [(0, 0), (angle, 1.45), (.85, 3.25)]])
        for shade, thickness in [(.78, 2*r), (.91, round(1.75*r)), (1., round(1.3*r))]:
            cv2.polylines(overlay, [points], False, tuple(map(float, color*shade)),
                          thickness, cv2.LINE_AA)
    # Never obscure another labelled target or the marked background camera.
    for box in regions[1:]:
        x, y = max(0, int(box.x)), max(0, int(box.y))
        end_x, end_y = int(np.ceil(box.x + box.w)), int(np.ceil(box.y + box.h))
        overlay[y:end_y, x:end_x] = frame[y:end_y, x:end_x]
    return overlay


def augmented(image, boxes, rng, occlusion_rng=None, fingertip_rng=None):
    """Keep originals and add two scale/translation variants, training only."""
    import cv2
    yield image, boxes
    for variant in range(2):
        scale = rng.uniform(.82, 1.05)
        low = -scale * np.min([(b.x, b.y) for b in boxes], axis=0)
        high = SIZE - scale * np.max([(b.x + b.w, b.y + b.h) for b in boxes], axis=0)
        shift = np.clip(rng.uniform([-60, -45], [170, 65]), low, high)
        if np.any(high < low):
            raise ValueError('augmentation would clip a target')
        dx, dy = shift
        frame = cv2.warpAffine(image, np.array([[scale, 0, dx], [0, scale, dy]]),
                               (SIZE, SIZE), borderValue=(114, 114, 114))
        transformed = [Box(b.label, scale*b.x + dx, scale*b.y + dy, scale*b.w, scale*b.h)
                       for b in boxes]
        if variant == 0 and fingertip_rng is not None:
            frame = fingertip_overlap(frame, transformed, fingertip_rng)
        if variant == 1 and occlusion_rng is not None:
            occlude_pillar(frame, transformed[0], occlusion_rng)
        yield frame, transformed


def background_cells(positive, stride, count, rng, camera):
    """Prefer background cells centered on the camera, never a target cell."""
    candidates = np.flatnonzero(~positive)
    if camera is None:
        return rng.choice(candidates, count, replace=False)
    rows, cols = np.divmod(candidates, SIZE // stride)
    x, y = (cols + .5) * stride, (rows + .5) * stride
    inside = ((x >= camera.x) & (x < camera.x + camera.w) &
              (y >= camera.y) & (y < camera.y + camera.h))
    # Draw at least half the budget randomly from the rest of the grid.
    preferred = candidates[inside]
    if len(preferred) > count // 2:
        preferred = rng.choice(preferred, count // 2, replace=False)
    other = np.setdiff1d(candidates, preferred, assume_unique=True)
    remaining = rng.choice(other, count - len(preferred), replace=False)
    return np.concatenate((preferred, remaining))


def sample(features, boxes, anchors, rng, camera=None):
    """Cache every positive cell and a bounded random subset of background cells."""
    batches, covered = [], np.zeros(2, dtype=bool)
    for level, stride in enumerate(STRIDES):
        x = features[level][0].reshape(CHANNELS[level], -1).T
        y = targets(boxes, anchors[level], stride)
        covered |= y[:, :, 5:].any(axis=(0, 1))
        positive = y[:, :, 4].any(1)
        neg = background_cells(positive, stride, SAMPLES[level] - positive.sum(), rng, camera)
        ids = np.concatenate([np.flatnonzero(positive), neg])
        batches.append((x[ids], y[ids]))
    if not covered.all():
        raise ValueError('no matching anchor for a target')
    return batches


def loss(logits, truth):
    mask = truth[:, 4].bool()
    confidence = logits[:, 4]
    obj = F.binary_cross_entropy_with_logits(confidence, truth[:, 4], reduction='none')
    # Focal weighting keeps numerous easy background anchors from dominating.
    focal = obj * (confidence.sigmoid() - truth[:, 4]).square()
    cost = focal.sum() / mask.sum().clamp(min=1)
    if mask.any():
        cost = cost + 4 * F.smooth_l1_loss(logits[mask, :4].sigmoid(), truth[mask, :4], beta=.05)
        cost = cost + F.binary_cross_entropy_with_logits(logits[mask, 5:], truth[mask, 5:])
    return cost


def fit(cache, log):
    torch.manual_seed(SEED)
    heads = nn.ModuleList([nn.Linear(ch, 3 * 7) for ch in CHANNELS])
    with torch.no_grad():
        for head in heads:
            head.weight.normal_(0, .005)
            head.bias.zero_()
            head.bias.view(3, 7)[:, 4] = -4
    batches = []
    for level in zip(*cache):
        xs, ys = zip(*level)
        batches.append((torch.from_numpy(np.stack(xs)), torch.from_numpy(np.stack(ys))))
    optimizer = torch.optim.AdamW(heads.parameters(), lr=.006)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, EPOCHS, eta_min=.0003)
    for epoch in range(EPOCHS):
        costs = []
        for ids in torch.randperm(len(cache)).split(BATCH):
            optimizer.zero_grad(set_to_none=True)
            cost = sum(loss(head(x[ids]).reshape(-1, 7), y[ids].reshape(-1, 7))
                       for head, (x, y) in zip(heads, batches))
            if not torch.isfinite(cost):
                raise ValueError('nonfinite loss')
            cost.backward()
            nn.utils.clip_grad_norm_(heads.parameters(), 5, error_if_nonfinite=True)
            optimizer.step()
            costs.append(cost.item())
        schedule.step()
        log(dict(epoch=epoch + 1, updates=len(costs), meanLoss=float(np.mean(costs))))
    return heads

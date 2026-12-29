"""Refine object boxes from visible landmarks and color, offline only."""
import cv2
import numpy as np

from learning.robot_yolo import Box, CLASSES, SIZE, iou


def _template(image, box, sift):
    """Approximate the dark body and yellow plate, excluding thin wires."""
    x, y, w, h = map(round, (box.x, box.y, box.w, box.h))
    if min(w, h) < 8:
        raise ValueError('gripper template too small')
    patch = image[y:y+h, x:x+w]
    gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY)
    body = cv2.morphologyEx(cv2.inRange(gray, 0, 90), cv2.MORPH_OPEN,
                            np.ones((5, 5), np.uint8))
    plate = cv2.inRange(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV), (8, 95, 85), (35, 255, 255))
    mask = cv2.bitwise_or(body, plate)
    pixels = cv2.findNonZero(mask)
    if pixels is None:
        raise ValueError('no gripper outline')
    hull = cv2.convexHull(pixels).astype(np.float32)
    kp, desc = sift.detectAndCompute(gray, cv2.dilate(mask, np.ones((5, 5), np.uint8)))
    if len(kp) < 8:
        raise ValueError('too few gripper features')
    return np.float32([k.pt for k in kp]), desc, hull


def _project(template, points, descriptors):
    source, desc, hull = template
    pairs = cv2.BFMatcher().knnMatch(desc, descriptors, k=2)
    good = [(a.queryIdx, a.trainIdx) for a, b in pairs if a.distance < .78 * b.distance]
    if len(good) < 8:
        return None
    i, j = zip(*good)
    left, right = source[list(i)], points[list(j)]
    matrix, mask = cv2.estimateAffinePartial2D(left, right, ransacReprojThreshold=3.)
    if matrix is None or not .70 <= np.linalg.norm(matrix[0, :2]) <= 1.40:
        return None
    inliers = mask.ravel().astype(bool)
    matched = np.unique(right[inliers].round(), axis=0)
    if len(matched) < 6 or inliers.mean() < .55 or cv2.contourArea(cv2.convexHull(matched)) < 450:
        return None
    outline = cv2.transform(hull, matrix).reshape(-1, 2)
    x, y = map(float, outline.min(axis=0))
    u, v = map(float, outline.max(axis=0))
    if min(x, y) <= 0 or max(u, v) >= SIZE:
        return None
    return len(matched), Box(CLASSES[1], x, y, u-x, v-y)


class GripperGeometry:
    def __init__(self, training, names):
        self.sift = cv2.SIFT_create(contrastThreshold=.018)
        self.templates = [_template(image, boxes[1], self.sift)
                          for name, image, boxes in training if name in names]
        if not names or len(set(names)) != len(names) or len(self.templates) != len(names):
            raise ValueError('expected unique gripper templates from training')

    def candidates(self, image):
        kp, desc = self.sift.detectAndCompute(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), None)
        if len(kp) < 8:
            return []
        points = np.float32([k.pt for k in kp])
        return [hit for template in self.templates if (hit := _project(template, points, desc))]

    def refine_frame(self, image, boxes, proposals):
        """Share HSV only within this call. Never carry pixels between frames."""
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        refined = pillar_outline(image, boxes, proposals, hsv=hsv)
        return self.refine(image, refined, hsv=hsv)

    def refine(self, image, boxes, *, hsv=None):
        original = [b for b in boxes if b.label == CLASSES[1]]
        if len(original) > 1 or (original and (original[0].score or 0) >= .80):
            return list(boxes)
        if hsv is None:
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        marks = _marks(hsv)
        visible = [b for point in marks if (b := _visible_jaw(image, hsv, point)) is not None]
        # A mark on the true gripper must not validate a weak box on the camera.
        marked = any(b.x <= x <= b.x+b.w and b.y <= y <= b.y+b.h
                     for b in original for x, y in marks)
        if len(visible) == 1 and (not marked or iou(original[0], visible[0]) >= .25):
            return [b for b in boxes if b.label != CLASSES[1]] + visible
        if len(visible) > 1:
            return list(boxes)
        matches = self.candidates(image)
        if not matches:
            # A weak wrist-only detection has neither a housing mark nor landmarks.
            if original and not marked:
                return [b for b in boxes if b.label != CLASSES[1]]
            return list(boxes)
        count, best = max(matches, key=lambda pair: pair[0])
        if (any(iou(best, b) < .65 for _, b in matches)
                or (original and iou(best, original[0]) < .25)
                or (not original and count < 10 and len(matches) < 2)):
            return list(boxes)
        if original:
            # A rigid reference may have a shorter jaw than the current one.
            # Keep the observation if a visible dark tip extends beyond the projection.
            b = original[0]
            if b.x + 6 < best.x:
                tip = image[int(b.y):int(b.y+b.h), int(b.x):int(best.x)]
                if cv2.countNonZero(cv2.inRange(tip, (0, 0, 0), (90, 90, 90))) >= 50:
                    return list(boxes)
        return [b for b in boxes if b.label != CLASSES[1]] + [best]


def pillar_outline(image, boxes, proposals, *, hsv=None):
    """Use saturated pink patches only with a unique overlapping observation."""
    previous = [b for b in boxes if b.label == CLASSES[0]]
    hints = previous or [b for b in proposals if b.label == CLASSES[0]]
    if len(hints) != 1:
        return list(boxes)
    if hsv is None:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (150, 145, 100), (179, 255, 255))
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    parts = [c for c in contours if cv2.contourArea(c) >= 250]
    if not 1 <= len(parts) <= 2:
        return list(boxes)
    points = np.concatenate(parts)
    x, y, w, h = cv2.boundingRect(points)
    short, tall = sorted(cv2.minAreaRect(points)[1])
    if (min(x, y) <= 0 or max(x+w, y+h) >= SIZE or not 80 <= tall <= 160 or h < .85*tall
            or not .21*tall <= short <= .36*tall
            or cv2.countNonZero(mask[y:y+h, x:x+w]) < .60*short*tall):
        return list(boxes)
    if len(parts) == 2:
        a, b = sorted(map(cv2.boundingRect, parts), key=lambda rect: rect[1])
        if (not -.1*h <= b[1]-a[1]-a[3] <= .30*h
                or min(a[0]+a[2], b[0]+b[2])-max(a[0], b[0]) < .35*short):
            return list(boxes)
    measured = Box(CLASSES[0], x, y, w, h)
    overlap = iou(measured, hints[0])
    if overlap < .45 or (previous and overlap >= .80):
        return list(boxes)
    return [measured] + [b for b in boxes if b.label != CLASSES[0]]


def _marks(hsv):
    mask = cv2.inRange(hsv, (130, 45, 50), (174, 255, 165))
    # Crop only empty borders. Every foreground pixel still participates.
    left, top, width, height = cv2.boundingRect(mask)
    if width < 8 or height < 6:
        return []
    region = mask[top:top+height, left:left+width]
    stats = cv2.connectedComponentsWithStats(region)[2][1:]
    return [(left+x+w/2, top+y+h/2) for x, y, w, h, a in stats
            if 8 <= w <= 25 and 6 <= h <= 23 and 55 <= a <= 200 and a >= .45*w*h]


def _visible_jaw(image, hsv, center):
    """Orient the measurement by the yellow plate above the purple housing mark."""
    origin = np.array(center)
    x, y = map(int, origin)
    if min(x, y, SIZE-x, SIZE-y) < 110:
        return None
    patch = hsv[y-110:y+110, x-110:x+110]
    points = cv2.findNonZero(cv2.inRange(patch, (8, 105, 115), (35, 255, 255)))
    if points is None or len(points) < 200:
        return None
    # findNonZero returns (N, 1, 2) in OpenCV 4 and (N, 2) in OpenCV 5.
    plate = points.reshape(-1, 2).astype(np.float32) - 110
    ux, uy, _, _ = cv2.fitLine(plate, cv2.DIST_L2, 0, .01, .01).ravel()
    basis = np.array([[ux, -uy], [uy, ux]])
    axis, normal = (plate @ basis).T
    if (not 65 <= np.ptp(axis) <= 125 or not -85 < np.mean(normal) < -45
            or np.std(normal) > 5 or np.min(axis) > -15 or np.max(axis) < 35):
        return None
    left, top = max(0, x-210), max(0, y-210)
    roi = image[top:y+210, left:x+110]
    dark = cv2.inRange(roi, (0, 0, 0), (90, 90, 90))
    solid = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    rows, cols = np.nonzero(solid)
    local = np.column_stack((cols, rows)) + (left, top) - origin
    axis, normal = (local @ basis).T
    inside = (axis > -195) & (axis < 34) & (normal > -64) & (normal < 12)
    # A dark object under the occluder must not extend the apparent tip.
    # Only use solid components reaching from the tip into the housing.
    solid[rows[~inside], cols[~inside]] = 0
    count, components = cv2.connectedComponents(solid)
    labels = components[rows, cols]
    tip = np.bincount(labels[inside & (axis < -105)], minlength=count)
    body = np.bincount(labels[inside & (axis > -40)], minlength=count)
    supported = (tip >= 125) & (body >= 100)
    if not supported.any():
        return None
    outline = np.vstack([local[inside & supported[labels]], plate]) + origin
    x, y = map(float, outline.min(axis=0))
    u, v = map(float, outline.max(axis=0))
    if min(x, y) <= 0 or max(u, v) >= SIZE-1:
        return None
    return Box(CLASSES[1], x, y, u-x+1, v-y+1)

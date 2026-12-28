"""고정 측면 구도의 저장 영상 두 쌍 사이 변화 진단. 정지 증명이나 출력 허가에 쓰지 않는다."""
import cv2
import numpy as np


def _check(view):
    for key, shape in (('sideGray', (1080, 1920)), ('nearGray', (240, 320))):
        im = view[key]
        if not isinstance(im, np.ndarray) or im.shape != shape or im.dtype != np.uint8:
            raise ValueError
    points = {}
    for key in ('sideTip', 'sideBox', 'nearBox', 'left', 'right', 'inner', 'axisDeg'):
        a = np.asarray(view[key])
        box = key.endswith('Box')
        if a.shape != (4 if box else 2,) or a.dtype.kind not in 'iuf' or not np.isfinite(a).all():
            raise ValueError
        a = a.astype(float)
        if key == 'axisDeg':
            if np.any(abs(a) > 360):
                raise ValueError
        elif key == 'inner':
            if not 0 <= a[0] < a[1] < 320:
                raise ValueError
        else:
            bounds = (1920, 1080) if key.startswith('side') else (320, 240)
            if np.any(a[:2] < 0) or np.any(a[:2] >= bounds):
                raise ValueError
            if box and (np.any(a[2:] <= 0) or np.any(a[:2] + a[2:] > bounds)):
                raise ValueError
        points[key] = a
    if points['left'][0] >= points['right'][0]:
        raise ValueError
    return points


def _background(a, b):
    # 팔·기둥 밖 왼쪽 벽과 탁상 모서리. 밝기 오프셋 제거 후 두 위치의 이동량을 대조한다.
    shifts = []
    window = cv2.createHanningWindow((320, 320), cv2.CV_32F)
    for x, y in ((300, 600), (270, 240)):
        patches = []
        for image in (a, b):
            patch = cv2.GaussianBlur(image[y:y+320, x:x+320].astype(np.float32), (0, 0), 1)
            if patch.std() < 3:
                return None
            patches.append(patch - patch.mean())
        shift, confidence = cv2.phaseCorrelate(*patches, window)
        if not np.isfinite((*shift, confidence)).all() or confidence < .45:
            return None
        shifts.append(np.array(shift))
    if np.linalg.norm(shifts[0] - shifts[1]) > 1:
        return None
    return np.mean(shifts, axis=0)


def _edges(a, b, point, radius):
    # 좌표가 같아도 가림이나 부분 이동이 있으면 안정으로 채택하지 않는다.
    x, y = np.rint(point).astype(int)
    if min(x, y, a.shape[1]-x, a.shape[0]-y) < radius:
        return None
    gradients = []
    for image in (a, b):
        area = image[y-radius:y+radius, x-radius:x+radius]
        blur = cv2.GaussianBlur(area, (5, 5), 1.)
        grad = np.stack([cv2.Sobel(blur, cv2.CV_32F, i, 1-i) for i in (0, 1)])
        norm = np.linalg.norm(grad)
        if norm < 10 * radius:
            return None
        gradients.append(grad / norm)
    return float(np.sum(gradients[0] * gradients[1]))


def _object_change(a, b, box):
    """모서리가 그대로여도 물체 내부의 넓은 가림을 놓치지 않도록 밝기 변화를 대조한다."""
    x, y, w, h = np.rint(box).astype(int)
    if min(w, h) <= 0:
        return 1.
    delta = a[y:y+h, x:x+w].astype(float) - b[y:y+h, x:x+w]
    return float(np.mean(np.abs(delta - np.median(delta)) > 35))


def compare_views(first, current):
    """보수적인 개발용 변화 지표. 두 시점 사이의 동작, 장면 이동 원인, 접촉은 미확인이다."""
    try:
        a, b = _check(first), _check(current)
    except (ValueError, KeyError, TypeError):
        return dict(state='unknown', reasons=['missing_or_invalid_view'], metrics={})
    if first.get('nearMethod') != current.get('nearMethod'):
        return dict(state='unknown', reasons=['near_method_changed'], metrics={})
    shift = _background(first['sideGray'], current['sideGray'])
    if shift is None:
        return dict(state='unknown', reasons=['background_unverified'], metrics={})
    delta = {k: b[k] - a[k] for k in a}
    metrics = dict(backgroundShiftPx=shift.tolist())
    reasons = []

    def check(key, diff, limit):
        metrics[key] = float(np.max(np.abs(diff)))
        if metrics[key] > limit:
            reasons.append(key)

    # 모두 영상 좌표 단위의 진단 경계. 실제 거리·허용 이동량으로 환산하지 않는다.
    check('backgroundPx', shift, 1.)
    check('sideTipRelativePx', delta['sideTip'] - shift, 2.)
    for key in ('sideBox', 'nearBox'):
        size = delta[key][2:]
        origin = delta[key][:2] - (shift if key == 'sideBox' else 0.)
        check(key+'EdgesPx', np.r_[origin, origin+size], 2.)
        check(key+'SizePx', size, 2.)
    for key in ('left', 'right', 'inner'):
        check(key+'Px', delta[key], 2.)
    check('gapPx', delta['right'][0] - delta['left'][0], 2.)
    check('innerGapPx', delta['inner'][1] - delta['inner'][0], 2.)
    check('axisDeg', (delta['axisDeg']+90) % 180-90, 2.)
    if reasons:
        return dict(state='changed', reasons=reasons, metrics=metrics)

    if 'tableFailure' in first or 'tableFailure' in current:
        reasons.append('table_reference_unverified')
    if any(view.get('fragments', 1) != 1 for view in (first, current)):
        reasons.append('fragmented_object')
    left, right = first.get('nearMask'), current.get('nearMask')
    if not all(isinstance(m, np.ndarray) and m.shape == (240, 320)
               and m.dtype == np.uint8 and m.max() == 1 for m in (left, right)):
        reasons.append('missing_mask')
    else:
        metrics['maskIoU'] = float((left & right).sum() / (left | right).sum())
        if metrics['maskIoU'] < .90:
            reasons.append('mask_unverified')
    for key in ('left', 'right', 'sideTip', 'nearBox', 'sideBox'):
        side = key.startswith('side')
        image = 'sideGray' if side else 'nearGray'
        corners = [a[key][:2]]
        if key.endswith('Box'):
            fraction = _object_change(first[image], current[image], a[key])
            metrics[key+'ChangedFraction'] = fraction
            if fraction > .10:
                reasons.append(key+'_interior_unverified')
            x, y, w, h = a[key]
            corners.extend(((x+w, y), (x, y+h), (x+w, y+h)))
        scores = [_edges(first[image], current[image], point, 32 if side else 18) for point in corners]
        score = None if None in scores else min(scores)
        metrics[key+'EdgeAgreement'] = score
        if score is None or score < .75:
            reasons.append(key+'_edges_unverified')
    return dict(state='unknown' if reasons else 'stable', reasons=reasons, metrics=metrics)

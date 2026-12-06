"""고정된 손목 실험 구도의 외부 카메라 미세 정합. 원본과 보정 관측을 분리한다."""
from hashlib import sha256

import cv2
import numpy as np
from PIL import Image

from learning.supervised_collection import plan_digest
from learning.wrist_observation import check_reference, coordinates, observe_window, require

# 정지한 배경판과 받침대 쪽만 쓴다. 검증용 패치와 손목·기둥은 추정에서 제외한다.
_REGIONS = ((80, 85, 490, 805), (1340, 175, 1630, 470), (1330, 682, 1740, 839))
_CORNERS = np.array([[0., 0.], [1920., 0.], [0., 1080.], [1920., 1080.]])
_WORK_AREA = np.array([[480., 320.], [1344., 320.], [480., 992.], [1344., 992.]])


def _gray(rgb):
    require(rgb.shape == (1080, 1920, 3) and rgb.dtype == np.uint8, 'wrong_side_format')
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)


def _project(points, matrix):
    return points @ matrix[:, :2].T + matrix[:, 2]


class WristRegistration:
    """고정 기준당 한 번 준비하고 정지 영상 두 장에서 독립적으로 변환을 추정한다."""

    def __init__(self, reference, background_rgb):
        check_reference(reference)
        self.digest = plan_digest(reference)
        self.origin = _gray(background_rgb)
        require(sha256(background_rgb.tobytes()).hexdigest() == reference['backgroundSha256'],
                'background_reference_changed')
        mask = np.zeros_like(self.origin)
        for x, y, u, v in _REGIONS:
            mask[y:v, x:u] = 255
        for point in reference['landmarks']:
            cv2.circle(mask, tuple(point), 115, 0, -1)
        banks = []
        for lo, hi in ((0, 640), (1200, 1920)):
            region = mask.copy()
            region[:, :lo] = region[:, hi:] = 0
            points = cv2.goodFeaturesToTrack(self.origin, 160, .001, 19, mask=region, blockSize=7)
            require(points is not None and len(points) >= 4, 'insufficient_static_features')
            banks.append(points)
        self.points = np.concatenate(banks)

    def align(self, rgb):
        gray = _gray(rgb)
        opts = dict(winSize=(25, 25), maxLevel=2,
                    criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, .001))
        forward, ok, _ = cv2.calcOpticalFlowPyrLK(self.origin, gray, self.points, None, **opts)
        back, rev, _ = cv2.calcOpticalFlowPyrLK(gray, self.origin, forward, None, **opts)
        good = ((ok.ravel() > 0) & (rev.ravel() > 0)
                & (np.linalg.norm((back-self.points).reshape(-1, 2), axis=1) <= 1))
        x, y = self.points.reshape(-1, 2)[good], forward.reshape(-1, 2)[good]
        require(len(x) >= 16, 'insufficient_background_tracks')
        fit, _ = cv2.estimateAffinePartial2D(x, y, method=cv2.RANSAC, ransacReprojThreshold=1.5,
                                              maxIters=3000, confidence=.999, refineIters=20)
        require(fit is not None and np.isfinite(fit).all(), 'invalid_background_fit')
        support = x[np.linalg.norm(_project(x, fit)-y, axis=1) <= 1.5]
        require(len(support) >= max(16, .65*len(x))
                and min(sum(support[:, 0] < 640), sum(support[:, 0] > 1200)) >= 4
                and cv2.contourArea(cv2.convexHull(support)) >= 100000, 'weak_background_support')
        matrix = cv2.invertAffineTransform(fit)
        # 영상 가장자리의 확대·축소와 작업 영역의 실제 픽셀 이동을 구분한다.
        require(np.max(np.linalg.norm(_project(_CORNERS, matrix)-_CORNERS, axis=1)) <= 12
                and np.max(np.linalg.norm(_project(_WORK_AREA, matrix)-_WORK_AREA, axis=1)) <= 6,
                'excessive_camera_shift')
        return cv2.warpAffine(rgb, matrix, (1920, 1080)), dict(
            matrix=matrix.tolist(), tracks=len(x), inliers=len(support))

    def observe(self, info, decisions, decode, reference, background_rgb):
        """원본 디코더를 한 번만 호출한다. 정합은 원본의 물체·턱 이동을 대체할 수 없다."""
        require(len(decisions) == 2 and plan_digest(reference) == self.digest, 'registration_context')
        cache, fits = {}, []

        def original(data, row):
            key = row['frameId']
            require(key not in cache, 'reused_side_frame')
            cache[key] = decode(data, row)
            return cache[key]

        def corrected(data, row):
            side, near, jpeg = cache[row['frameId']]
            rgb, fit = self.align(np.asarray(side.convert('RGB')))
            fits.append(fit)
            return Image.fromarray(rgb), near, jpeg

        raw = observe_window(info, decisions, original, reference, background_rgb)
        aligned = observe_window(info, decisions, corrected, reference, background_rgb)
        check_pair(raw, aligned, fits, reference)
        return dict(raw=raw, aligned=aligned, fits=fits)


def check_pair(raw, aligned, fits, reference):
    coordinates(aligned, reference)
    require(raw['proof'] == aligned['proof'] and len(raw['rows']) == len(fits) == 2
            and raw['referenceSha256'] == aligned['referenceSha256'], 'unbound_registration')
    corners = [_project(_CORNERS, np.asarray(f['matrix'])) for f in fits]
    require(np.max(np.linalg.norm(corners[0]-corners[1], axis=1)) <= 1, 'camera_moved_during_pair')
    for window in (raw, aligned):
        require(len({h for r in window['rows'] for h in r['hashes']}) == 4, 'reused_frame')
    for old, new in zip(raw['rows'], aligned['rows'], strict=True):
        require(old['frameIds'] == new['frameIds'] and old['hashes'][1] == new['hashes'][1],
                'unbound_registration')
        a, b = old['features'], new['features']
        require(all(a[k] == b[k] for k in ('nx', 'ny', 'gap', 'leftMargin', 'rightMargin'))
                and all(abs(a[k]-b[k]) <= 2 for k in ('sx', 'sy'))
                and all(abs(x-y) <= 3 for x, y in zip(a['sideBox'], reference['box'], strict=True)),
                'registration_pose_disagreement')
    a, b = (r['features'] for r in raw['rows'])
    require(all(abs(a[k]-b[k]) <= 3 for k in ('sx', 'sy')), 'unstable_raw_pose')

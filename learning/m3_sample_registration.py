"""M3 단발 하강의 외부 영상 정합과 현재 세션 내 배경 변화 검사."""
import hashlib
from math import atan2, degrees, hypot
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

from learning.action_journal import digest
from learning.artifacts import _decode_json
from learning.m3_sample_vision import _OFFSET
from learning.m3_visual_measurement import FixedAnchor, _anchor_region, _require, _side


def _gray(image):
    _require(image.mode == 'RGB' and image.size == (1920, 1080), 'm3_registration_view')
    return cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2GRAY)


def _points(gray):
    # 이 구도의 가동부·집게 위 카메라·물체와 독립 검사용 고정점은 추정에서 제외한다.
    mask = np.full(gray.shape, 255, np.uint8)
    for x0, y0, x1, y1 in ((550, 80, 1350, 680), (550, 600, 700, 880), (1488, 644, 1666, 824)):
        mask[y0:y1, x0:x1] = 0
    points = cv2.goodFeaturesToTrack(gray, 800, .03, 12, mask=mask)
    _require(points is not None and len(points) >= 100, 'm3_registration_texture')
    return points


def _check_matrix(matrix):
    _require(matrix.shape == (2, 3) and np.isfinite(matrix).all(), 'm3_registration_invalid')
    a, b = matrix[:, 0]
    corners = np.array([[0, 0], [0, 1079], [1919, 0], [1919, 1079]], dtype=float)
    shift = corners @ matrix[:, :2].T + matrix[:, 2] - corners
    _require(matrix[0, 1] == -b and matrix[1, 1] == a and abs(hypot(a, b)-1) <= .005
             and abs(degrees(atan2(b, a))) <= .15 and np.linalg.norm(shift, axis=1).max() <= 6,
             'm3_registration_out_of_range')
    return shift


def _estimate(gray, points, current):
    options = dict(winSize=(21, 21), maxLevel=2)
    end, ok, err = cv2.calcOpticalFlowPyrLK(gray, current, points, None, **options)
    back, returned, rev_err = cv2.calcOpticalFlowPyrLK(current, gray, end, None, **options)
    keep = ((ok == 1) & (returned == 1) & (np.linalg.norm(points-back, axis=2) < .25)
            & (err < 12) & (rev_err < 12)).ravel()
    source, target = points[keep, 0], end[keep, 0]
    _require(len(source) >= max(100, .4*len(points)), 'm3_registration_tracks')
    matrix, support = cv2.estimateAffinePartial2D(
        source, target, method=cv2.RANSAC, ransacReprojThreshold=.5, maxIters=2000, confidence=.999)
    _require(matrix is not None and support.mean() >= .9, 'm3_registration_consensus')
    _check_matrix(matrix)
    x, y = source[support.ravel() == 1].T
    counts = np.bincount(2*(x >= 960).astype(int)+(y >= 540), minlength=4)
    _require(counts.min() >= 10, 'm3_registration_coverage')
    return matrix, dict(candidates=len(points), tracked=len(source), quadrants=counts.tolist())


def _consensus(matrices):
    matrix = np.median(matrices, axis=0)
    shift = _check_matrix(matrix)
    for other in matrices:
        _require(np.linalg.norm(_check_matrix(other)-shift, axis=1).max() < .5,
                 'm3_registration_disagreement')
    return matrix


class CurrentBackground:
    """첫 IDLE 원본을 고정한다. 이후 추정한 배경 이동은 거부에만 쓴다."""

    def __init__(self, image):
        self.gray = _gray(image)
        self.points = _points(self.gray)
        self.sha = hashlib.sha256(self.gray).hexdigest()

    def check(self, image):
        try:
            matrix, stats = _estimate(self.gray, self.points, _gray(image))
        except cv2.error as exc:
            raise ValueError('m3_registration_failed') from exc
        drift = float(np.linalg.norm(_check_matrix(matrix), axis=1).max())
        _require(drift < .5, 'm3_registration_drift')
        return dict(stats, firstGraySha256=self.sha, cornerDrift=drift)


def check_layout(expected, observed):
    """시작 구도 확인용 두 표식의 상대 위치 검사. 관측 픽셀에 변환을 적용하지 않는다."""
    def point(p, name):
        return complex(p[name+'X'], p[name+'Y'])
    mark = point(expected, 'mark')
    current = point(observed, 'mark')
    ratio = (point(observed, 'anchor')-current)/(point(expected, 'anchor')-mark)
    shift = current-ratio*mark
    _check_matrix(np.array([[ratio.real, -ratio.imag, shift.real],
                            [ratio.imag, ratio.real, shift.imag]]))
    residual = point(observed, 'side')-(ratio*point(expected, 'side')+shift)
    _require(max(abs(residual.real), abs(residual.imag)) <= 1, 'm3_sample_start_pose_changed')


class Registration(FixedAnchor):
    """기준 영상 네 장은 정합용으로만 쓴다. 관측 시각과 제어 입력은 새 두 영상에서 얻는다."""

    def __init__(self, references, spec, session, boot):
        _require(len(references) == 4, 'm3_registration_references')
        self.refs = []
        for image in references:
            gray = _gray(image)
            self.refs.append((gray, _points(gray), _anchor_region(image, anchor_offset=_OFFSET)[9:-9, 9:-9].copy()))
        self.binding = dict(session=session, boot=boot, referenceSha256=digest(spec))
        self.record = None

    @classmethod
    def load(cls, spec, config, session, boot):
        from learning.dual_view_capture import side_image, verified
        root = Path(spec['root'])
        frames = []
        for item in spec['frames']:
            idx = item['index']
            frame = _decode_json(verified(root/'host-ingress'/f'{idx:04d}.json', item['sha256']))
            _require(frame['frameIndex'] == idx and (not frames or idx > frames[-1]['frameIndex']),
                     'm3_registration_frame_order')
            frames.append(frame)
        sessions = {f['frameId'].rsplit(':', 1)[0] for f in frames}
        _require(len(sessions) == 1 and session not in sessions and len(frames) == 4
                 and len({f['frameId'] for f in frames}) == 4, 'm3_registration_references')
        return cls([side_image(root, f, config).convert('RGB') for f in frames], spec, session, boot)

    def apply(self, image, frame_id):
        try:
            return self._apply(image, frame_id)
        except cv2.error as exc:
            raise ValueError('m3_registration_failed') from exc

    def _apply(self, image, frame_id):
        current = _gray(image)
        first = self.record is None
        if first:
            matrices, stats = zip(*(_estimate(gray, points, current) for gray, points, _ in self.refs))
            self.matrix = _consensus(matrices)
            self.matrix.setflags(write=False)
            self.first_gray, self.first_points = current, _points(current)
            self.record = dict(self.binding, frameId=frame_id, matrix=self.matrix.tolist(),
                               fits=[m.tolist() for m in matrices], support=list(stats))
            self.identity = digest(self.record)
        else:
            # 고정점을 중심으로 화면이 회전하면 해당 무늬만으로 구별할 수 없다.
            # 첫 원본과의 배경 변화는 거부에만 사용하고 보정 행렬은 갱신하지 않는다.
            drift, _ = _estimate(self.first_gray, self.first_points, current)
            _require(np.linalg.norm(_check_matrix(drift), axis=1).max() < .5, 'm3_registration_drift')
        # 항상 같은 행렬로 새 원본을 기준 좌표계에서 읽는다. 원본 자체는 바꾸지 않는다.
        corrected = Image.fromarray(cv2.warpAffine(np.asarray(image), self.matrix, image.size,
                                    flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR))
        raw_zone = _anchor_region(image, anchor_offset=_OFFSET)
        if first:
            zone = _anchor_region(corrected, anchor_offset=_OFFSET)
            for _, _, template in self.refs:
                self.template = template
                self._match(zone)
            self.template = raw_zone[9:-9, 9:-9].copy()
        self._match(raw_zone)
        source = _side(np.asarray(image), anchor_offset=_OFFSET)
        # 색상 임계값을 보간한 뒤 중심을 다시 구하면 경계 픽셀에 따라 중심이 흔들린다.
        # 원본 고정점의 중심을 직접 사상하고 보정 영상의 검출과도 대조한다.
        x, y = cv2.invertAffineTransform(self.matrix) @ [source['anchorX'], source['anchorY'], 1.]
        source.update(registrationSha256=self.identity, mappedX=float(x), mappedY=float(y))
        return corrected, source


def verify_registration(record, spec, calibration, session, boot):
    _require(record['session'] == session and record['boot'] == boot
             and record['referenceSha256'] == digest(spec) and record['frameId'] == calibration[0]['frameId']
             and len(record['fits']) == len(record['support']) == len(calibration) == 4
             and all(p['features']['sourceSide']['registrationSha256'] == digest(record) for p in calibration),
             'm3_registration_binding')
    matrix = _consensus(np.asarray(record['fits'], dtype=float))
    _require(np.array_equal(record['matrix'], matrix), 'm3_registration_matrix_changed')
    for item in record['support']:
        counts = item['quadrants']
        _require(len(counts) == 4 and min(counts) >= 10
                 and max(100, .4*item['candidates']) <= item['tracked'] <= item['candidates'] <= 800
                 and .9*item['tracked'] <= sum(counts) <= item['tracked'], 'm3_registration_support')

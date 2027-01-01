"""정지한 세 영상에서 시작하는 한 구간의 몸체 광류 대조. 실물 제어 입력은 만들지 않는다."""
from dataclasses import dataclass

import cv2
import numpy as np

from learning.occluded_jaw import _flow, _frame, _require
from learning.open_side_approach import _distal_mark_pixels
from learning.pink_prism_height import _pink_mask, open_scene_prism_candidate
from learning.sequence_approach import JITTER


@dataclass(frozen=True)
class _Body:
    gray: np.ndarray
    mark: np.ndarray
    points: np.ndarray
    bottom: int


def _body(rgb, prior):
    _require(isinstance(rgb, np.ndarray) and rgb.shape == (1080, 1920, 3)
             and rgb.dtype == np.uint8, 'side_1080p_rgb_required')
    x, y = np.rint(prior).astype(int)
    _require(52 <= x <= 1920-52 and 52 <= y <= 1080-64, 'body_clipped')
    crop = np.s_[y-52:y+64, x-52:x+52]
    patch = rgb[crop]
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    hsv = cv2.cvtColor(patch, cv2.COLOR_RGB2HSV)
    levels = patch.max(axis=2)
    bottoms = []
    for level in (65, 80, 95):
        _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(levels < level))
        ids = np.flatnonzero(stats[1:, 4] >= 200)+1
        # 두 턱이 분리되어 보이면 세 밝기 기준마다 표식을 감싼 아래쪽 턱만 쓴다.
        _require(len(ids) in (1, 2), 'body_ambiguous')
        ends = stats[ids, 1]+stats[ids, 3]
        _require(len(ids) == 1 or abs(ends[0]-ends[1]) > JITTER, 'body_ambiguous')
        component = labels == ids[np.argmax(ends)]
        pixels = _distal_mark_pixels(hsv, component, 0, 52, width=104, dark_fringe=gray[crop] < 90)
        _require(pixels is not None, 'body_mark_missing')
        my, mx = map(np.mean, pixels)
        bottom = np.where(component)[0].max()
        _require(14 <= bottom-my <= 27 and bottom < 115, 'body_bottom_unverified')
        bottoms.append(int(bottom+y-52))
    _require(np.ptp(bottoms) <= JITTER, 'body_bottom_disagreement')
    mark = np.array([x-52+mx, y-52+my])
    _require(max(abs(mark-prior)) <= 24, 'body_step_too_large')
    # 표식 주변과 몸체에 걸친 광류를 요구한다. 지지점의 분포는 _flow에서 검사한다.
    polygon = mark + [[-20, -13], [128, -168], [165, -115], [17, 14]]
    _require(np.all((polygon >= 0) & (polygon < [1920, 1080])), 'body_flow_clipped')
    mask = np.zeros_like(gray)
    cv2.fillPoly(mask, [np.int32(polygon)], 255)
    points = cv2.goodFeaturesToTrack(gray, 400, .006, 3, mask=mask)
    _require(points is not None and len(points) >= 20, 'body_features_missing')
    return _Body(gray, mark, points, bottoms[1])


class BodyFlow:
    """앞 턱을 직접 읽고 고정 기준과 직전 영상에서 각각 왕복 광류를 확인한다.

    첫 세 장의 뒤 턱 위치는 기존 관측기로만 얻는다. 이후 프레임은 새 기준으로
    승격하지 않는다. 시간순으로 정리된 한 구간의 재생용으로, 한 번 실패하면 종료한다.
    """

    def __init__(self, calibration, references):
        _require(len(references) == 3, 'three_references_required')
        tips, anchors = [], []
        last = None
        for index, rgb in references:
            _require(type(index) is int and index >= 0 and (last is None or index == last+1),
                     'reference_order')
            last = index
            check = calibration.observe(rgb)
            point = check['estimatedRear'] if check['covered'] else check['directContour']
            tips.append(point)
            anchors.append(_body(rgb, np.asarray(check['frontMark'])))
        marks = np.array([a.mark for a in anchors])
        _require(np.ptp(tips, axis=0).max() <= JITTER and np.ptp(marks, axis=0).max() <= JITTER
                 and np.ptp([a.bottom for a in anchors]) <= JITTER, 'unstable_anchors')
        self.anchors = anchors
        self.origin = np.median(marks, axis=0)
        self.rear = np.median(tips, axis=0)
        self.slope = calibration.slope.copy()
        self.previous = anchors[-1]
        self.index = last
        self.stopped = False

    def observe(self, index, rgb):
        _require(not self.stopped, 'body_track_ended')
        self.stopped = True
        _require(type(index) is int and index == self.index+1, 'body_frame_gap')
        now = _body(rgb, self.previous.mark)
        # 정지 기준에서 한 번의 근거리 이동만 다룬다. 영상 변위는 실물 각도가 아니다.
        delta = now.mark-self.origin
        _require(abs(delta[0]) <= 30 and abs(delta[1]) <= 40, 'outside_body_segment')
        previous, count = _flow(self.previous, now, self.previous.points)
        votes, rotations = [], []
        for anchor in self.anchors:
            try:
                predicted, _, matrix = _flow(anchor, now, anchor.points, with_transform=True)
            except ValueError:
                continue
            votes.append(predicted)
            rotations.append((matrix[:, :2]-np.eye(2)) @ (self.rear-self.origin))
        _require(len(votes) >= 2, 'insufficient_body_references')
        points = np.array([*votes, previous, now.mark])
        _require(np.ptp(points, axis=0).max() <= JITTER, 'inconsistent_body_flows')
        displacement = (np.median(votes, axis=0)+now.mark)/2-self.origin
        rear = self.rear+displacement-self.slope*displacement[1]
        # 투영 시차와 평면 회전은 같은 가정이 아니다. 두 가설의 차이를 따로 남긴다.
        _require(np.ptp(rotations, axis=0).max() <= JITTER, 'inconsistent_body_rotation')
        rotate = np.median(rotations, axis=0)
        _require(max(abs(rotate)) <= JITTER or max(abs(displacement)) > JITTER,
                 'rotation_without_translation')
        planar = self.rear+displacement+rotate
        uncertainty = float(np.ptp([rear, self.rear+displacement, planar], axis=0).max())
        x, y = np.rint(rear).astype(int)
        covered = bool(_pink_mask(rgb[y-2:y+3, x-2:x+3]).all())
        if covered:
            box = open_scene_prism_candidate(rgb)
            _require(box is not None and box[0]+3 <= x < box[0]+box[2]-3
                     and box[1]+3 <= y < box[1]+box[3]-3, 'body_occlusion_unconfirmed')
        else:
            direct = _frame(rgb)
            _require(not direct.covered and max(abs(direct.direct-rear)) <= JITTER
                     and max(abs(direct.mark-now.mark)) <= JITTER, 'body_tip_disagreement')
        _require(8+JITTER <= now.bottom-rear[1] <= 35-JITTER, 'body_depth_disagreement')
        self.index, self.previous = index, now
        self.stopped = False
        return dict(controlEligible=False, estimatedRear=rear.tolist(), frontMark=now.mark.tolist(),
                    bottom=now.bottom, references=len(votes), inliers=count,
                    covered=covered, projectionSpread=uncertainty, planarRear=planar.tolist(),
                    spread=float(np.ptp(points, axis=0).max()))

"""정지한 세 영상에서 시작하는 한 구간의 몸체 광류 대조. 실물 제어 입력은 만들지 않는다."""
from dataclasses import dataclass, replace

import cv2
import numpy as np

from learning.occluded_jaw import _flow, _frame, _require
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_side_tip
from learning.open_side_approach import _distal_mark_pixels
from learning.pink_prism_height import _pink_mask, open_scene_prism_candidate
from learning.sequence_approach import JITTER


@dataclass(frozen=True)
class _Body:
    gray: np.ndarray
    mark: np.ndarray
    points: np.ndarray
    bottom: int


def _body(rgb, prior, *, min_saturation=55):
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
        pixels = _distal_mark_pixels(hsv, component, 0, 52, width=104,
                                     dark_fringe=gray[crop] < 90, min_saturation=min_saturation)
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

    def _motion(self, now):
        delta = now.mark-self.origin
        _require(abs(delta[0]) <= 30 and abs(delta[1]) <= 40, 'outside_body_segment')
        return _flow(self.previous, now, self.previous.points)

    def _reference(self, anchor, now):
        return _flow(anchor, now, anchor.points, with_transform=True)

    def _visible(self, rgb, rear, now):
        direct = _frame(rgb)
        _require(not direct.covered and max(abs(direct.direct-rear)) <= JITTER
                 and max(abs(direct.mark-now.mark)) <= JITTER, 'body_tip_disagreement')

    def observe(self, index, rgb):
        _require(not self.stopped, 'body_track_ended')
        self.stopped = True
        _require(type(index) is int and index == self.index+1, 'body_frame_gap')
        now = _body(rgb, self.previous.mark)
        # 정지 기준에서 한 번의 근거리 이동만 다룬다. 영상 변위는 실물 각도가 아니다.
        previous, count = self._motion(now)
        votes, rotations = [], []
        for anchor in self.anchors:
            try:
                predicted, _, matrix = self._reference(anchor, now)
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
            self._visible(rgb, rear, now)
        _require(8+JITTER <= now.bottom-rear[1] <= 35-JITTER, 'body_depth_disagreement')
        self.index, self.previous = index, now
        self.stopped = False
        return dict(controlEligible=False, estimatedRear=rear.tolist(), frontMark=now.mark.tolist(),
                    bottom=now.bottom, references=len(votes), inliers=count,
                    covered=covered, projectionSpread=uncertainty, planarRear=planar.tolist(),
                    spread=float(np.ptp(points, axis=0).max()))


class M3BrakeFlow(BodyFlow):
    """M3 한 구간의 정지 관측. 제동 표시는 출력 OFF나 기계 정지를 보증하지 않는다."""

    def __init__(self, calibration, references, *, motion):
        super().__init__(calibration, references)
        # 정지 자세의 시차와 M3 하강 중의 시차를 분리한다.
        slope = np.asarray(motion.slope, dtype=float)
        _require(slope.shape == (2,) and np.all((0 < slope) & (slope < .25)),
                 'invalid_m3_parallax')
        self.slope = slope.copy()
        self.rotation = np.eye(2)
        self.brake = None
        self.bottom = float(np.median([a.bottom for a in self.anchors]))

    def mark_brake(self, index):
        """이미 읽은 제동 근거 프레임에 한 번만 묶는다. 이후에는 정지 확인만 가능하다."""
        if (self.stopped or self.brake is not None or type(index) is not int
                or index != self.index or self.previous.mark[1]-self.origin[1] <= JITTER):
            self.stopped = True
            raise ValueError('invalid_m3_brake_frame')
        self.brake = self.previous.mark.copy()

    def _motion(self, now):
        delta = now.mark-self.origin
        start = self.origin if self.brake is None else self.brake
        _require(abs(delta[0]) <= 30 and -JITTER <= now.mark[1]-start[1] <= 40,
                 'outside_body_segment')
        _require(abs(now.bottom-self.bottom-delta[1]) <= JITTER, 'm3_bottom_disagreement')
        point, count, matrix = _flow(self.previous, now, self.previous.points, with_transform=True)
        rotation = matrix[:, :2] @ self.rotation
        self.rotation = rotation/np.linalg.norm(rotation[:, 0])
        return point, count

    def _reference(self, anchor, now):
        if self.brake is None:
            return super()._reference(anchor, now)
        # 누적 회전은 정합 초기화에만 쓴다. 이동량은 원래 정지 기준에서 다시 측정한다.
        r = self.rotation
        transform = np.column_stack([r, now.mark-r@anchor.mark])
        gray = cv2.warpAffine(now.gray, transform, now.gray.shape[::-1],
                              flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP)
        aligned = replace(now, gray=gray, mark=anchor.mark)
        point, count, fit = _flow(anchor, aligned, anchor.points, with_transform=True)
        matrix = r@fit
        matrix[:, 2] += transform[:, 2]
        _require(matrix[0, 0] > .97, 'flow_out_of_range')
        return r@point+transform[:, 2], count, matrix

    def _visible(self, rgb, rear, now):
        # 앞쪽 표식은 이미 _body에서 세 밝기로 확인했다. 뒤쪽 끝만 독립 판독한다.
        tip, mode = observe_side_tip(rgb, view_id=LEGACY_SIDE_VIEW)
        x, y = map(round, tip)
        _require(mode == 'paired_markers' and max(abs(np.asarray(tip)-rear)) <= JITTER
                 and not _pink_mask(rgb[y-9:y+10, x-10:x+10]).any(), 'body_tip_disagreement')

    def observe(self, index, rgb):
        record = super().observe(index, rgb)
        # 제동 뒤에도 뒤 턱의 전체 이동 한도를 유지한다. 기준을 새로 잡아 누적하지 않는다.
        delta = np.asarray(record['estimatedRear'])-self.rear
        if abs(delta[0]) > 30 or not -JITTER <= delta[1] <= 40:
            self.stopped = True
            raise ValueError('outside_m3_rear_segment')
        return dict(record, afterBrake=self.brake is not None)

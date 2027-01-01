"""열린 집게에서 닫기 시작 시점까지의 양안 재생. 뒤 턱 깊이나 접촉을 추정하지 않는다."""
from dataclasses import dataclass

import cv2
import numpy as np

from learning.dual_view_policy import usable
from learning.jaw_body_flow import _body
from learning.near_gripper_tip_observer import NearGripperTipObserver
from learning.occluded_jaw import _require
from learning.open_side_approach import LEGACY_SIDE_VIEW, observe_table_side
from learning.relative_response_policy import distal_depth
from learning.sequence_approach import JITTER
from learning.stationary_pick_policy import UNRESOLVED_PX, _marked_jaw_projection, _near_evidence
from learning.table_grip import overlap


@dataclass(frozen=True)
class JawSample:
    front: tuple
    bottom: int
    left: tuple
    right: tuple
    contours: tuple
    side_box: tuple
    near_box: tuple
    edge: tuple | None = None


def _sample(rgb, near, observer, anchor, prior):
    side = observe_table_side(rgb, view_id=LEGACY_SIDE_VIEW, anchor_box=anchor)
    box = side['box']
    depths = distal_depth(rgb, box)
    _require(side['trackingMode'] == 'paired_markers' and depths is not None, 'front_depth_missing')
    x, y, w, _ = box
    # 첫 위치만 물체와 말단에서 찾는다. 다음 표식은 직전 표식 주변에서 다시 검출한다.
    center = prior.front if prior else (x+w+32, y+np.median(depths)-21)
    front = _body(rgb, np.asarray(center), min_saturation=85)
    _require(max(abs(front.bottom-y-d) for d in depths) <= JITTER, 'front_bottom_mismatch')
    ok, encoded = cv2.imencode('.png', cv2.cvtColor(near, cv2.COLOR_RGB2BGR))
    _require(ok, 'near_encoding_failed')
    raw = encoded.tobytes()
    detected = observer.observe(raw)
    _require(detected['nearClosingVisibilityGate']['passed'] is True, 'both_jaws_required')
    distances = _near_evidence({}, raw, detected).get('nearContourDistancesPx')
    _require(distances is not None and len(distances) == 2, 'both_contours_required')
    left, right = (tuple(detected['components'][k]['point']) for k in ('left', 'right'))
    evidence = _marked_jaw_projection(rgb, box, LEGACY_SIDE_VIEW, sequence_tip=side['toolPoint'])
    edge = evidence and evidence.get('edgeOverlapDepthPx')
    return JawSample(tuple(map(float, front.mark)), int(front.bottom), left, right,
                     tuple(distances), tuple(box), tuple(detected['object']['bbox']),
                     tuple(edge) if edge else None)


def _edges(box):
    x, y, w, h = box
    return np.array([x, y, x+w, y+h])


def _change(a, b):
    # 외부 표식은 왼쪽 아래로, 집게 위 양쪽 끝은 안쪽 아래로 움직이는 구도에 한정한다.
    return np.array([a.front[0]-b.front[0], b.front[1]-a.front[1], b.bottom-a.bottom,
                     b.left[0]-a.left[0], a.right[0]-b.right[0],
                     b.left[1]-a.left[1], b.right[1]-a.right[1],
                     a.contours[0]-b.contours[0], a.contours[1]-b.contours[1]])


def _check_scene(start, sample):
    for a, b in [(start.side_box, sample.side_box), (start.near_box, sample.near_box)]:
        _require(np.max(abs(_edges(a)-_edges(b))) <= JITTER, 'onset_object_moved')
    _require(sample.left[0] < sample.right[0] and min(sample.contours) >= 0
             and np.isfinite(_change(start, sample)).all(), 'invalid_onset_sample')


def _still(change):
    # 두 턱이 각각 조금씩 움직이면 개별 변화보다 폭 변화가 먼저 관측된다.
    return np.max(abs(change)) <= JITTER and abs(change[3]+change[4]) <= JITTER


class CloseOnset:
    """호출자가 원본 결합을 검증한 한 구간만 처리한다. 첫 두 쌍은 출력 전 정지 기준이다.

    command는 자동 닫기의 (명령 ID, ACK 시각)이며, None은 별도 수동·정지 자료용이다.
    결과는 한 시점의 움직임 증거다. 정지·불일치·결측을 구동 지속 근거로 쓰지 않는다.
    """

    def __init__(self, anchor_box, *, command=None):
        if command is not None:
            _require(isinstance(command, tuple) and len(command) == 2
                     and isinstance(command[0], str) and command[0]
                     and type(command[1]) in (float, int) and np.isfinite(command[1])
                     and command[1] > 0, 'invalid_onset_command')
        self.anchor = tuple(anchor_box)
        self.command = command
        self.observer = NearGripperTipObserver(policy_version=6)
        self.first = self.start = self.last = self.row = self.quiet = None
        self.peak = np.zeros(9)
        self.ended = False

    def _clock(self, row):
        previous = self.row
        current = (row['activeCommandId'], row['activeAcknowledgedAt'])
        active = self.start is not None and self.command is not None
        _require(not row.get('fault') and row['closeCommandId'] is None
                 and current == (self.command if active else (None, None)), 'onset_context_changed')
        boundary = self.command[1] if active else 0
        _require(usable(row, boundary, row['decidedAt'], .69, .69), 'stale_onset_pair')
        if previous is None:
            return
        prior = row.get('previousPair') or {}
        _require(row['decidedAt'] > previous['decidedAt']
                 and usable(previous, 0, row['decidedAt'], .69, .69), 'onset_gap')
        for name, clock in [('frameId', 'extClock'), ('nearFrameId', 'nearClock')]:
            a, b = previous[name], row[name]
            _require(prior.get(name) == a and prior.get(clock) == previous[clock]
                     and a.rpartition(':')[0] == b.rpartition(':')[0]
                     and int(a.rpartition(':')[2]) < int(b.rpartition(':')[2])
                     and previous[clock]['sourceLatest'] < row[clock]['sourceEarliest'],
                     'onset_pair_order')

    def _measure(self, sample):
        if self.first is None:
            _check_scene(sample, sample)
            self.first = sample
            return 'reference', None
        if self.start is None:
            _check_scene(self.first, sample)
            _require(_still(_change(self.first, sample)), 'unstable_onset_reference')
            self.start = self.quiet = sample
            return 'reference', None
        _check_scene(self.start, sample)
        delta = _change(self.start, sample)
        _require(np.all(delta >= self.peak-JITTER), 'onset_reversal')
        self.peak = np.maximum(self.peak, delta)
        _require(abs(delta[1]-delta[2]) <= JITTER, 'front_motion_disagreement')
        # 누적 변화만 크고 직전 영상과 같으면 계속 닫힌다는 증거가 아니다.
        step = _change(self.last, sample)
        if _still(step):
            # 작은 변화가 누적되면 정지 판정을 끊되 이전 이동을 현재 수축으로 승격하지 않는다.
            if _still(_change(self.quiet, sample)):
                return 'stationary', delta
            self.quiet = sample
            return 'incomplete_onset', delta
        self.quiet = sample
        if np.all(delta > JITTER) and np.all(step > JITTER):
            # 물체가 옆으로 밀려도 두 윤곽 거리의 합만 보면 정상 수축처럼 보일 수 있다.
            _require(all(abs(v[3]-v[4]) <= 2*JITTER and abs(v[5]-v[6]) <= 2*JITTER
                         for v in (delta, step)), 'asymmetric_jaw_motion')
            return 'bilateral_closing', delta
        return 'incomplete_onset', delta

    def observe(self, row, side, near):
        _require(not self.ended, 'onset_ended')
        self.ended = True
        self._clock(row)
        sample = _sample(np.asarray(side.convert('RGB')), np.asarray(near.convert('RGB')),
                         self.observer, self.anchor, self.last)
        _require(min(sample.contours) > UNRESOLVED_PX or self.start is not None,
                 'onset_not_open')
        if self.start is None and self.command is not None:
            _require(row['decidedAt'] < self.command[1], 'onset_reference_after_ack')
        reason, delta = self._measure(sample)
        brake = min(sample.contours) <= UNRESOLVED_PX
        self.row = dict(frameId=row['frameId'], nearFrameId=row['nearFrameId'],
                        extClock=dict(row['extClock']), nearClock=dict(row['nearClock']),
                        decidedAt=row['decidedAt'])
        self.last = sample
        self.ended = bool(brake)
        return dict(reason=reason, front=sample.front, bottom=sample.bottom,
                    left=sample.left, right=sample.right, contours=sample.contours,
                    directDepth=sample.edge, directOverlap=overlap(sample.edge, sample.side_box[3]),
                    change=None if delta is None else delta.tolist(),
                    brake=bool(brake), controlEligible=False, trainingEligible=False)

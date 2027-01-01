"""제동 후 별도 촬영한 정지 양안의 사후 대조. 중단된 추적이나 구동을 재개하지 않는다.

호출자는 같은 부팅, DISARM과 촬영 전후 출력 원장 불변을 별도로 검증하고
검증된 시간순 촬영분 전체를 전달한다. 두 추정은 투영 시차를 외삽할 수 있어
일치하더라도 실측 정답이나 제어·학습 입력으로 쓸 수 없다.
"""
import cv2
import numpy as np

from learning.dual_view_policy import usable
from learning.jaw_body_flow import M3BrakeFlow, _body
from learning.m3_agreement import BodyRegistration, LABEL, _alternate, _entry
from learning.occluded_jaw import _flow, _frame, _require
from learning.pink_prism_height import _pink_mask
from learning.sequence_approach import JITTER, _depth_verified, _jaw, observed_progress, stable_pair
from learning.side_registration import _features


class _StillBody(BodyRegistration):
    @staticmethod
    def _crop(rgb):
        patch = cv2.resize(rgb[390:640, 955:1190], None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        points, desc = _features(patch)
        _require(desc is not None and len(points) >= 10, 'settled_body_texture_missing')
        # 두 배 확대 시 원본 픽셀 중심은 2x+0.5에 놓인다.
        return (points-.5)*.5+[955, 390], desc


class SettledComparison:
    """하강 전 고정 광류 기준 세 장과 뒤 턱이 직접 보인 별도 몸체 기준 일곱 장."""

    def __init__(self, observer, anchors, clear, start, off_at):
        _require(_entry(start), 'settled_start_required')
        self.policy = observer.policy
        self.start, self.off_at = start, off_at
        self.flow = M3BrakeFlow(observer.idle, anchors, motion=observer.motion)
        _require(max(abs(self.flow.rear-_jaw(start))) <= JITTER, 'settled_reference_mismatch')
        _require(len(clear) == 7, 'seven_clear_frames_required')
        self.bodies = []
        for rgb in clear:
            ref = _frame(rgb)
            _require(not ref.covered and max(abs(ref.direct-self.flow.rear)) <= JITTER
                     and max(abs(ref.mark-self.flow.origin)) <= JITTER, 'settled_clear_mismatch')
            body = _StillBody(rgb, ref.direct)
            _require(not any(np.array_equal(body.source, b.source) for b in self.bodies),
                     'duplicate_settled_reference')
            self.bodies.append(body)

    def _locate(self, rgb, f):
        # 현재 영상만으로 표식을 다시 찾는다. 직전 추적점이나 몸체 정합값은 쓰지 않는다.
        x, y, w, _ = f['sideBox']
        bottom = y+np.median(f['distalDepth'])
        now = _body(rgb, np.array([x+w+40, bottom-21]), min_saturation=85)
        _require(max(abs(now.bottom-y-z) for z in f['distalDepth']) <= JITTER,
                 'settled_bottom_mismatch')
        marks = [_flow(a, now, a.points)[0] for a in self.flow.anchors]
        _require(np.ptp([*marks, now.mark], axis=0).max() <= JITTER, 'settled_flow_disagreement')
        delta = (np.median(marks, axis=0)+now.mark)/2-self.flow.origin
        rear = self.flow.rear+delta-self.flow.slope*delta[1]
        # 매 시각에 서로 다른 기준 영상으로 정합한다. 현재 영상 간 평활화는 하지 않는다.
        target = _StillBody._crop(rgb)
        points = np.asarray([body.project(*target) for body in self.bodies])
        body = np.median(points, axis=0)
        support = int(np.sum(np.max(abs(points-body), axis=1) <= JITTER))
        _require(np.isfinite(points).all() and support >= 4, 'settled_body_disagreement')
        return rear, body, support

    def compare(self, row, side, near):
        """원래 판정 시각의 신선도를 확인한다. 반환값은 언제나 보류다."""
        result = dict(action='hold', controlEligible=False, trainingEligible=False, agreed=False)
        try:
            _require(usable(row, self.off_at, row['decidedAt'], .69, .69)
                     and row['activeCommandId'] is None and row['closeCommandId'] is None
                     and not row.get('fault'), 'settled_pair_required')
            f = self.policy.observe(side, near)
            _require(f and f == row['features'] and f.get('sideTracking') == 'paired_markers'
                     and _depth_verified(f) and row['action'] == 'hold'
                     and row['reason'] == 'preclose_ready', 'settled_original_veto')
            rgb = np.asarray(side.convert('RGB'))
            rear, body, support = self._locate(rgb, f)
            change = rear-self.flow.rear
            result.update(flowPoint=rear.tolist(), bodyPoint=body.tolist(), support=support,
                          difference=float(max(abs(rear-body))), rearDelta=change.tolist(),
                          outsideMotionWindow=bool(abs(change[0]) > 30 or not -JITTER <= change[1] <= 40))
            x, y, w, h = f['sideBox']
            first = dict(f, sx=float(rear[0]-x-w/2), sy=float(rear[1]-y))
            second = _alternate(first, body)
            for point in (rear, body):
                u, v = np.rint(point).astype(int)
                _require(x+3 <= u < x+w-3 and y+3 <= v < y+h-3
                         and _pink_mask(rgb[v-2:v+3, u-2:u+3]).all(), 'settled_occlusion_unverified')
            for pose in (f, first, second):
                vote = self.policy.decide(pose, eligible=self.policy.labels)
                _require(observed_progress(self.start, pose, LABEL) and vote['action'] == 'hold'
                         and vote['reason'] == 'preclose_ready' and vote['profile'] == row['profile'],
                         'settled_policy_disagreement')
            return dict(result, agreed=True, reason='settled_projection_agreement',
                        frameId=row['frameId'], nearFrameId=row['nearFrameId'],
                        original=f, flow=first, body=second)
        except (ValueError, cv2.error) as exc:
            return dict(result, reason=str(exc))


def settled_neighbors(previous, current, before, after):
    """같은 촬영에서 바로 이어진 두 쌍만 비교한다. 중간 누락이나 거부를 건너뛰지 않는다."""
    if not before['agreed'] or not after['agreed']:
        return False
    prior = current.get('previousPair') or {}
    for field, clock in [('frameId', 'extClock'), ('nearFrameId', 'nearClock')]:
        old, new = previous[field], current[field]
        if (before[field] != old or after[field] != new or prior.get(field) != old or old == new
                or old.rpartition(':')[0] != new.rpartition(':')[0]
                or prior.get(clock) != previous[clock]
                or current[clock]['sourceEarliest'] <= previous[clock]['sourceLatest']):
            return False
    a, b = (int(r['frameId'].rsplit(':', 1)[1]) for r in (previous, current))
    return (b == a+1 and current['decidedAt'] > previous['decidedAt']
            and usable(previous, 0, current['decidedAt'], .69, .69)
            and all(stable_pair(dict(features=before[k]), dict(features=after[k]),
                                check_depth=True, check_side=True) for k in ('original', 'flow', 'body')))

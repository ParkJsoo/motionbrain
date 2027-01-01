"""현재 구도의 열린 집게에 한정한 V2 단발 M3 하강 감시."""
from pathlib import Path

import cv2
import numpy as np

from learning.autonomous_output import LiveApproachCatalog
from learning.dual_view_policy import PoseRejected
from learning.m3_brake_observer import M3BrakeObserver
from learning.occluded_jaw import _require
from learning.pick_approach_audit import policy_digest
from learning.sequence_approach import (JITTER, SequenceApproachPolicy, _depth_verified,
                                        _jaw, observed_progress, stable_pair)
from learning.side_registration import _features, _fit

LABEL = 'elbow/down'
# 접속 정보와 보관 경로를 제외하고 두 기준 자세와 하강 자료, 정책과 시간 예산을 고정한다.
POLICY = '452402385f5c25da5d16952df12d29f82f2b70946dd60d231567630d62da48aa'


def validate_plan(plan):
    refs = {k: v['frame'] for k, v in plan['m3Agreement'].items()}
    _require('pickTrial' not in plan and policy_digest(dict(plan, m3Agreement=refs)) == POLICY,
             'm3_agreement_plan_changed')


class BodyRegistration:
    """직접 보인 뒤 턱을 몸체 무늬로 옮긴다. 광류, 앞 턱 표식, 추정 위치는 입력하지 않는다."""

    def __init__(self, rgb, tip):
        self.tip = np.array(tip)
        self.source, self.descriptors = self._crop(rgb)

    @staticmethod
    def _crop(rgb):
        points, desc = _features(rgb[390:640, 955:1190])
        _require(desc is not None and len(points) >= 10, 'm3_body_texture_missing')
        return points + [955, 390], desc

    def estimate(self, rgb):
        return self.project(*self._crop(rgb))

    def project(self, points, desc):
        matcher = cv2.BFMatcher()
        forward = matcher.knnMatch(self.descriptors, desc, k=2)
        back = matcher.match(desc, self.descriptors)
        matches = [m for m, n in forward if m.distance < .82*n.distance
                   and back[m.trainIdx].trainIdx == m.queryIdx]
        fit = _fit(matches, self.source, points, np.ones(len(self.source), bool))
        _require(fit is not None, 'm3_body_registration_failed')
        point = fit @ np.r_[self.tip, 1.]
        # 별도 하강 구간의 마지막 세 장에서 직접 관측한 시차의 중앙값.
        return point - np.array([.04027619, .11162086]) * (point[1]-self.tip[1])


def _alternate(f, point):
    _require(np.isfinite(point).all() and np.max(np.abs(_jaw(f)-point)) <= JITTER,
             'm3_estimates_disagree')
    x, y, w, _ = f['sideBox']
    other = dict(f, sx=float(point[0]-x-w/2), sy=float(point[1]-y))
    _require(_depth_verified(f) and _depth_verified(other), 'm3_depth_unverified')
    return other


def _entry(f):
    # 단발 시험 전 대조한 기둥·양턱 구도 밖으로 일반화하지 않는다.
    return (f.get('sideTracking') == 'paired_markers'
            and np.max(np.abs(np.array(f['sideBox'])-[868, 650, 65, 200])) <= 3
            and -2 <= f['sx'] <= 2 and 7 <= f['sy'] <= 11
            and -4 <= f['nx'] <= 1 and 20 <= f['ny'] <= 24
            and 126 <= f['gap'] <= 134 and min(f['leftMargin'], f['rightMargin']) >= 30
            and 34 <= min(f['distalDepth']) <= max(f['distalDepth']) <= 39)


def stable_agreement(first, second):
    if not all(v.get('features') and v.get('m3Rear') is not None for v in (first, second)):
        return False
    other = [dict(features=_alternate(v['features'], v['m3Rear'])) for v in (first, second)]
    return (first['reason'] == second['reason']
            and stable_pair(first, second, check_depth=True, check_side=True)
            and stable_pair(*other, check_depth=True, check_side=True))


class AgreementCatalog(LiveApproachCatalog):
    m3_agreement = True

    def __init__(self, plan, profiles, policy):
        validate_plan(plan)
        _require(profiles == plan['profiles'] and type(policy) is SequenceApproachPolicy,
                 'm3_agreement_policy_required')
        super().__init__(profiles)
        self.policy, self.boot = policy, plan['controllerBootId']
        self.used = False

    def validate(self, request):
        command = super().validate(request)
        if command != dict(self.profiles[LABEL][0], bootId=self.boot, commandId=command['commandId']):
            raise PoseRejected('m3_agreement_target_required')
        return command

    def verify_agreement(self, request, feedback, deadline):
        from learning.dual_view_policy import _VisualStep
        step = getattr(feedback, '__self__', None)
        _require(not self.used and isinstance(step, _VisualStep) and step.catalog is self
                 and feedback == step.during and deadline == step.feedback_wakeup
                 and step.request == self.validate(request) and step.label == LABEL
                 and step.timing.get('earlyReviewMs') == 590 and step.previous is None
                 and step.overlap_pose_with_capture and step.gripper_gate is not None
                 and step.gripper_gate.paused.is_set() and step.gripper_gate.requested.is_set(),
                 'm3_agreement_monitor_required')
        self.used = True
        control = step.control
        latest = control.latest()
        pairs = control.admission(latest, step.boundary, candidate_boundary=step.boundary)
        _require(pairs and pairs == step.admission and sorted(step.menu) == sorted(self.profiles)
                 and (control.age, control.skew, control.dispatch_reserve) == (.69, .69, .4),
                 'm3_agreement_admission_changed')
        alternatives = []
        for vote in pairs:
            f = vote['features']
            other = _alternate(f, vote['m3Rear'])
            alternatives.append(dict(features=other))
            for value in (f, other):
                decision = self.policy.decide(value, eligible=step.menu)
                _require(_entry(value) and decision['action'] == vote['action'] == LABEL
                         and decision['reason'] == vote['reason'] == 'visual_direction_gain',
                         'm3_agreement_start_changed')
        _require(all(stable_pair(*v, check_depth=True, check_side=True) for v in
                     (pairs, alternatives)), 'unstable_m3_agreement')
        current = control.latest()
        _require(current == latest and step.gripper_gate.paused.is_set()
                 and step.gripper_gate.requested.is_set()
                 and control.admission(current, step.boundary, candidate_boundary=step.boundary) == pairs,
                 'm3_agreement_changed_during_review')
        now = control.clock()
        for vote in pairs:
            control._check_dispatch_vote(vote, LABEL, step.boundary, now)
        step.timing['dispatchVisualRemainingMs'] = 1000*control.require_dispatch_reserve(latest, now)
        step.timing['m3Agreement'] = POLICY


class AgreementMonitor:
    def __init__(self, plan, policy, read_side):
        validate_plan(plan)
        self.policy = policy
        refs = plan['m3Agreement']
        self.body = M3BrakeObserver.load(dict(plan, m3BrakeObserver=refs), policy, read_side)
        ref = refs['idleEnd']
        rgb = read_side(Path(ref['root']), ref['frame'], plan['external']).convert('RGB')
        self.registration = BodyRegistration(np.asarray(rgb), self.body.idle.start.direct)
        self.config, self.read_side = plan['external'], read_side
        self.start = self.command = self.brake = None
        self.failed = False

    def _advance(self, camera, frame, side):
        with camera.lock:
            pending = camera.frames[self.body.next_index:frame['frameIndex']+1]
        _require(pending and pending[-1]['frameId'] == frame['frameId']
                 and pending[-1]['frameIndex'] == frame['frameIndex'], 'm3_frame_missing')
        for row in pending:
            image = side if row is pending[-1] else self.read_side(camera.root, row, self.config)
            rgb = np.asarray(image.convert('RGB'))
            point = self.registration.estimate(rgb)
            self.body.advance(row['frameIndex'], rgb)
            record = self.body.record
            if record is None:
                _require(np.max(np.abs(point-self.registration.tip)) <= JITTER, 'm3_reference_changed')
                continue
            _require(record['covered'] and np.max(np.abs(point-record['estimatedRear'])) <= JITTER,
                     'm3_estimates_disagree')
        return point, record

    def compare(self, camera, frame, side, vote, active, candidates, earliest):
        """미등록 영상이나 인식 실패는 접근으로 바꾸지 않는다. 한 번 실패하면 해당 구간을 끝낸다."""
        _require(not self.failed, 'm3_agreement_ended')
        self.failed = True
        point, record = self._advance(camera, frame, side)
        if record is None:
            _require(active is None, 'm3_missing_anchors')
            self.failed = False
            return dict(action='hold', reason='await_m3_references', features=None)
        if (active is None and candidates and earliest <= candidates['after']
                and vote.get('reason') == 'await_pair_after_candidate_readback'
                and not vote.get('activeCommandId') and not vote.get('closeCommandId')
                and not vote.get('fault')):
            # OFF 확인에 걸친 쌍은 추적에만 쓴다. 새 경계 뒤의 두 쌍을 기다린다.
            self.failed = False
            return dict(action='hold', reason='await_m3_off', features=None)
        raw = vote['features']
        _require(candidates and earliest > candidates['after'] and not vote.get('closeCommandId')
                 and raw and raw.get('sideTracking') == 'paired_markers'
                 and (vote['action'] == LABEL or vote['reason'] == 'approach_depth_unverified'
                      or self.command is not None or active is not None), 'm3_input_unavailable')
        menu = candidates['labels']
        motion = alternate_motion = None
        if active is not None:
            key = (active['commandId'], active['after'])
            _require(vote.get('activeCommandId') == key[0] and earliest > key[1]
                     and active['action']['label'] == LABEL and self.start is not None
                     and self.start[0] == active['action']['startFeatures']
                     and self.command in (None, key), 'm3_ack_mismatch')
            self.command = key
            motion = dict(active['action'], observedAfterAckMs=int(1000*(earliest-key[1])))
            alternate_motion = dict(motion, startFeatures=self.start[1])
        proposal = self.body.compare(raw, menu, replay_action=motion)
        f = proposal['features']
        other = _alternate(f, point)
        meta = dict(features=f, m3Rear=point.tolist(), rawSideOffset=[raw['sx'], raw['sy']])
        if self.command is not None and not active and candidates['after'] <= self.command[1]:
            self.failed = False
            return dict(meta, action='hold', reason='await_m3_off')
        first = self.policy.decide(f, eligible=menu, active_action=motion)
        second = self.policy.decide(other, eligible=menu, active_action=alternate_motion)
        keys = ('action', 'reason', 'motionDecision', 'profile')
        _require(all(first.get(k) == second.get(k) for k in keys), 'm3_policies_disagree')
        if active:
            _require(vote['reason'] == 'approach_depth_unverified'
                     or vote.get('motionDecision') == 'continue'
                     or vote.get('motionDecision') == first.get('motionDecision') == 'planned_stop',
                     'm3_original_motion_veto')
            if self.brake:
                # 응답 대기 중에도 양쪽의 거부를 보존하며 계속 투표가 제동을 해제하지 못한다.
                _require(first.get('motionDecision') == 'planned_stop' or
                         (first.get('motionDecision') == 'continue' and first['action'] == LABEL),
                         'm3_dissent_after_brake')
                first = dict(first, action='hold', reason=self.brake, motionDecision='planned_stop')
            elif first.get('motionDecision') == 'planned_stop':
                _require(self.body.flow.brake is not None, 'm3_brake_unverified')
                self.brake = first['reason']
            else:
                _require(first.get('motionDecision') == 'continue' and first['action'] == LABEL,
                         'm3_motion_unverified')
        elif self.command is None:
            _require(first['action'] == LABEL and first['reason'] == 'visual_direction_gain'
                     and _entry(f) and _entry(other), 'm3_outside_entry')
            self.start = f, other
        else:
            _require(self.brake and all(observed_progress(a, b, LABEL) for a, b in
                                        zip(self.start, (f, other))), 'm3_progress_unverified')
            meta['nextProposal'] = first['action']
            first = dict(first, action='hold')
        self.failed = False
        return dict(first, **meta)

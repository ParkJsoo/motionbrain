"""V2 단발 수집 검증. 방향 선택만 사용하며 변위 평가나 학습에 넣지 않는다."""
import re

from learning.autonomous_output import LiveApproachCatalog
from learning.dual_view_policy import PoseRejected
from learning.edge_clearance import MODE, UP, EdgeClearancePolicy, stable, start_window
from learning.gripper_uart import check_config
from learning.pick_approach_audit import policy_digest
from learning.relative_response_policy import normalized
from learning.sequence_approach import SequenceApproachPolicy, stable_pair
from learning.supervised_collection import plan_digest


TARGET = 'elbow/down'
# 주소와 부팅 식별자를 제외한 고정 정책. 전체 후보, 관측, 시간, 예산을 포함한다.
POLICY = 'b1dd984064c725c655c0e4abb9a45417070906ce875918e9a1f79e64a0347651'
USB_MODE = 'retained_usb_v1'
USB_POLICY = '7e71c8d071f1e7a9d606216aa193716ad3591a43b149e65a8db07f38cfe096ce'
EARLY_MODE = 'early_review_v1'
# 이 모드는 일반 단발과 구별하도록 정지 검사 선택까지 해시에 넣는다.
EARLY_POLICY = 'e6d5e81c3967ccbdacefa4621097734e8069740949f7aed33489dd8b53c37e9c'
EDGE_POLICY = '5bf63afdea2f9d18f2c1cd5a443f4804be96afedeee1f79d17a589fbe31681b8'


class M3PilotCatalog(LiveApproachCatalog):
    phase1_m3_pilot = True

    def __init__(self, plan, profiles, policy):
        fixed = dict(plan)
        mode = fixed.pop('phase1M3Pilot', None)
        self.early_m3_review = mode == EARLY_MODE
        self.edge_clearance = mode == MODE
        self.target = UP if self.edge_clearance else TARGET
        self.camera_boot = None
        if mode == USB_MODE:
            # 직접 포트 개방은 허용하지 않는다. 유지 중인 카메라 부팅과 세션을 대조한다.
            serial = fixed.get('gripperSerial')
            self.camera_boot = fixed.get('gripperBootId')
            check_config(serial, boot=self.camera_boot)
            if 'retainedPty' not in serial:
                raise ValueError('phase1_m3_retained_camera_required')
            self.policy_sha256 = USB_POLICY
        elif self.edge_clearance and isinstance(policy, EdgeClearancePolicy):
            fixed['phase1M3Pilot'] = mode
            self.policy_sha256 = EDGE_POLICY
        elif self.early_m3_review and 'gripperSerial' not in fixed:
            fixed['phase1M3Pilot'] = mode
            self.policy_sha256 = EARLY_POLICY
        elif mode is True and 'gripperSerial' not in fixed:
            self.policy_sha256 = POLICY
        else:
            raise ValueError('phase1_m3_policy_mismatch')
        if ('pickTrial' in fixed or profiles != fixed['profiles']
                or policy_digest(fixed) != self.policy_sha256):
            raise ValueError('phase1_m3_policy_mismatch')
        super().__init__(profiles)
        self.policy = policy
        self.boot = plan['controllerBootId']
        self.bound = False
        self.pending = None

    def validate(self, request):
        # 후보를 줄여 방향을 바꾸지 않는다. 제안과 제출에서만 대상을 제한한다.
        command = super().validate(request)
        if command != dict(self.profiles[self.target][0], bootId=self.boot, commandId=command['commandId']):
            raise PoseRejected('phase1_m3_target_required')
        return command

    def bind_prediction(self, step, request):
        """기존 OFF 갱신과 촬영 정렬이 끝난 뒤에만 두 방향 예측을 고정한다."""
        if self.bound:
            raise ValueError('phase1_m3_already_bound')
        self.bound = True
        self.validate(request)
        first, last = step.admission
        menu = sorted(self.profiles)
        if (step.label != self.target or not stable_pair(first, last)
                or first != last.get('previousPair') or last.get('modelAction') != self.target
                or sorted(last.get('eligibleActions', [])) != menu or sorted(step.menu) != menu):
            raise ValueError('phase1_m3_vote_mismatch')
        if self.edge_clearance and (step.timing.get('clearanceReviewMs') != 440
                                    or not stable(first['features'], last['features'])):
            raise ValueError('edge_review_unverified')
        for vote in step.admission:
            f = vote['features']
            if self.early_m3_review and not (-f['height']/2 <= f['sy'] <= -35):
                raise ValueError('phase1_m3_review_window_required')
            if self.camera_boot is not None and not re.fullmatch(
                    self.camera_boot + r':[1-9][0-9]*', str(vote.get('nearFrameId'))):
                raise ValueError('phase1_m3_camera_boot_mismatch')
            if (vote['action'] != self.target or vote.get('modelAction', self.target) != self.target
                    or vote.get('closeCommandId') or vote.get('fault') or vote.get('supervisedMotor')
                    or vote.get('candidateVerifiedOffAt') != step.boundary
                    or f.get('sideTracking') != 'paired_markers'
                    or min(f['leftMargin'], f['rightMargin']) < 0
                    or not (start_window(f) if self.edge_clearance else SequenceApproachPolicy._sweep_clear(f))):
                raise ValueError('phase1_m3_start_unverified')
            prediction = self.policy.decide(f, eligible=menu)
            if prediction['action'] != self.target or prediction['reason'] != vote['reason']:
                raise ValueError('phase1_m3_prediction_mismatch')
        proof = dict(policySha256=self.policy_sha256, request=dict(request), direction=self.target,
                     pairs=[[v['frameId'], v['nearFrameId']] for v in step.admission],
                     start=normalized(last['features']).tolist(), observationSha256=plan_digest(last),
                     predictedAt=step.control.clock(), evaluationEligible=False)
        if self.early_m3_review:
            proof['nearReviewMs'] = step.timing['earlyReviewMs']
        step.timing['phase1M3Pilot'] = proof
        self.pending = step, plan_digest(proof)

    def verify_prediction(self, request):
        """예약 후 마지막 조회 작업자 검사까지 마친 시점. 실패한 예측은 교체하지 않는다."""
        if self.pending is None:
            raise ValueError('phase1_m3_prediction_required')
        step, digest = self.pending
        self.pending = None
        proof = step.timing['phase1M3Pilot']
        try:
            control, gate = step.control, step.gripper_gate
            current = control.latest()
            if (plan_digest(proof) != digest or self.validate(request) != proof['request']
                    or not gate.requested.is_set() or not gate.paused.is_set()
                    or plan_digest(current) != proof['observationSha256']
                    or not control.admission(current, step.boundary, candidate_boundary=step.boundary)):
                raise ValueError('phase1_m3_prediction_changed')
            now = control.clock()
            if now < proof['predictedAt']:
                raise ValueError('phase1_m3_clock_regressed')
            for vote in (current['previousPair'], current):
                control._check_dispatch_vote(vote, self.target, step.boundary, now)
            step.timing['dispatchVisualRemainingMs'] = 1000 * control.require_dispatch_reserve(current, now)
            proof['verifiedAt'] = now
        except ValueError as exc:
            step.timing['finalAdmissionError'] = str(exc)
            raise

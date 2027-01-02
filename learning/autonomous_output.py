"""일반 양안 자율 명령의 출력·시간 검사. 관측과 과거 기록은 원래 후보를 보존한다."""
import re

from learning.action_execution import (AUTO_M4_PREFIX, V2_PREFIX, V2_M4_DESCENT_PERCENT,
                                       V2_M4_IDS, V2_SERVO_IDS, V2_SERVO_PREFIX, canonical_request, finite)
from learning.attended_collection_profile import ordinary_output_limits, planned_pwm
from learning.dual_view_policy import ACTIONS, Catalog, PoseRejected, shoulder_drive_limit

SERVO_PREFIX = V2_SERVO_PREFIX[255]
SERVO_MIN, SERVO_MAX = 214.5, 218.5


def descent_profile(target_degrees, speed=255):
    """새 하강과 과거 원장의 표기를 구분하면서 동일한 PWM 153을 요구한다."""
    if type(speed) is not int or speed not in V2_M4_DESCENT_PERCENT:
        raise ValueError('unknown_descent_speed')
    return dict(motorDefaultSpeed=speed, command=dict(
        kind='shoulder', motor=4, pwm=0, percent=V2_M4_DESCENT_PERCENT[speed],
        targetDegrees=target_degrees, durationMs=1500))


def output_check(command, default_speed, sequence):
    """Catalog가 검증한 명령에 적용한다. 감속·취소·조기 정지에는 하한이 없다."""
    limits = ordinary_output_limits()
    errors = []
    pwm = abs(command['pwm'])
    if command['motor'] == 4:
        # M4의 percent는 제어기 기본 속도 기준이다. 실제 드라이버 출력은 이보다 작을 수 있다.
        if type(default_speed) is not int or not 1 <= default_speed <= 255:
            pwm = None
            errors.append('shoulder_default_speed_unbound')
        else:
            pwm = planned_pwm(command['percent'], default_speed)
    if pwm is not None and not planned_pwm(limits['minimumPercent']) <= pwm <= planned_pwm(limits['maximumPercent']):
        errors.append('autonomous_pwm_out_of_range')
    if not limits['minimumDurationMs'] <= command['durationMs'] <= limits['maximumDurationMs']:
        errors.append('autonomous_duration_out_of_range')
    if sequence and command['motor'] == 3 and command['pwm'] > 0:
        # sequence_v1은 +95/550만 수락한다. 다른 ID나 타이머로 자동 대체하지 않는다.
        errors.append('sequence_v1_elbow_down_incompatible')
    return dict(plannedPwmMagnitude=pwm, durationMs=command['durationMs'], violations=errors)


class LiveApproachCatalog(Catalog):
    """모델의 표는 유지하고 등록 명령의 출력 조건을 계획 검사와 제출 양쪽에서 확인한다."""

    servo_min = SERVO_MIN
    lateral_only_trial = False
    left_edge_review = False

    def __init__(self, profiles, *, excluded=()):
        super().__init__(profiles, excluded=excluded)
        self.sequence_mode = False
        self.sequence_v2 = False
        speeds = [profiles[label].get('motorDefaultSpeed')
                  for label, (cmd, _, _) in self.profiles.items() if cmd['motor'] == 4]
        self.default_speed = speeds[0] if speeds and all(
            type(v) is int and v == speeds[0] for v in speeds) else None

    def verify_left_review(self, request, feedback, deadline):
        """조회 작업자 대기 중 두 관측이나 정지 기한이 바뀌면 전송하지 않는다."""
        from learning.dual_view_policy import _VisualStep
        from learning.supervised_collection import plan_digest

        step = getattr(feedback, '__self__', None)
        if (not isinstance(step, _VisualStep) or step.catalog is not self or step.request != request
                or feedback != step.during or deadline != step.feedback_wakeup
                or not step.overlap_pose_with_capture or step.gripper_gate is None):
            raise ValueError('left_review_monitor_required')
        try:
            control, gate = step.control, step.gripper_gate
            current = control.latest()
            now = control.clock()
            if not step.timing['gripperPauseConfirmedAt'] <= now < step.timing['lateralReviewAt']:
                raise ValueError('left_review_expired')
            if (not gate.requested.is_set() or not gate.paused.is_set()
                    or plan_digest(current) != step.timing['lateralObservationSha256']
                    or not control.admission(current, step.boundary, candidate_boundary=step.boundary)):
                raise ValueError('left_review_admission_changed')
            now = control.clock()
            if not step.timing['gripperPauseConfirmedAt'] <= now < step.timing['lateralReviewAt']:
                raise ValueError('left_review_expired')
            for vote in (current['previousPair'], current):
                control._check_dispatch_vote(vote, 'base/left', step.boundary, now)
            if not finite(control.dispatch_reserve) or control.dispatch_reserve < .4:
                raise ValueError('left_review_reserve_required')
            step.timing['dispatchVisualRemainingMs'] = 1000 * control.require_dispatch_reserve(current, now)
        except ValueError as exc:
            step.timing['finalAdmissionError'] = str(exc)
            raise

    def review(self):
        checks = {}
        for label in ACTIONS:
            if label not in self.profiles:
                checks[label] = dict(registered=False)
                continue
            command = self.profiles[label][0]
            check = output_check(command, self.default_speed, self.sequence_mode)
            if command['motor'] == 4:
                check.update(percent=command['percent'], motorDefaultSpeed=self.default_speed)
            checks[label] = dict(registered=True, **check)
        return checks

    def _next_descent(self):
        timing = getattr(self, 'timings', {}).get('shoulder/down', {})
        if not self.sequence_v2 or 'nextTargetDegrees' not in timing:
            return None
        command, lo, hi = self.profiles['shoulder/down']
        profile = dict(command=dict(command, targetDegrees=timing['nextTargetDegrees']))
        if lo is not None:
            profile['shoulderRangeDeg'] = [lo, hi]
        return Catalog({'shoulder/down': profile}, excluded=self.excluded.intersection({'shoulder/down'}))

    def _visual_descent(self):
        timing = getattr(self, 'timings', {}).get('shoulder/down', {})
        if 'visualServo' not in timing:
            return False
        limit = timing.get('maxStartDeltaDeg')
        if (self.sequence_v2 is not True or self.sequence_mode or timing['visualServo'] is not True
                or not finite(limit) or limit != 1. or 'nextTargetDegrees' in timing
                or self.default_speed not in V2_M4_DESCENT_PERCENT or 'shoulder/down' not in self.profiles
                or self.profiles['shoulder/down'][0] != descent_profile(self.servo_min, self.default_speed)['command']):
            raise PoseRejected('visual_descent_profile_mismatch')
        return True

    def _check_delta(self, label, angle, target):
        from learning.postclose_cycle import M4_MIN_DELTA
        delta = ACTIONS[label][1] * (target-angle)
        if delta <= M4_MIN_DELTA:
            raise PoseRejected('insufficient_shoulder_motion')
        limit = getattr(self, 'timings', {}).get(label, {}).get('maxStartDeltaDeg')
        if limit is not None and delta > limit:
            raise PoseRejected('shoulder_reentry_outside_start_range')

    def _command_at(self, label, angle):
        timing = getattr(self, 'timings', {}).get(label, {})
        if label == 'shoulder/down' and self._visual_descent():
            template = super()._command_at(label, angle)
            # 한 번만 양자화한다. 이후 자세 확인에서는 등록된 목표를 그대로 대조한다.
            target = min(SERVO_MAX, max(self.servo_min, round((angle-.8)*8)/8))
            command = dict(template, targetDegrees=target)
        elif ('nextTargetDegrees' in timing and finite(angle)
                and angle <= timing['nextTargetDegrees'] + timing['maxStartDeltaDeg']):
            command = self._next_descent()._command_at(label, angle)
        else:
            command = super()._command_at(label, angle)
        if self.sequence_v2 and command['motor'] == 4:
            self._check_delta(label, angle, command['targetDegrees'])
        return command

    def request_at_pose(self, label, angle, boot, cid, request):
        """새 제안을 만들지 않고 기존 하강 목표의 방향과 여유를 다시 확인한다."""
        if label != 'shoulder/down' or not self._visual_descent():
            return self.request(label, angle, boot, cid)
        super()._command_at(label, angle)
        original = self.validate(request)
        if original['motor'] != 4 or original['bootId'] != boot or original['commandId'] != cid:
            raise PoseRejected('shoulder_request_changed')
        self._check_delta(label, angle, original['targetDegrees'])
        return original

    def command_id(self, label, nonce):
        if label == 'shoulder/down' and self._visual_descent():
            if not isinstance(nonce, str) or not re.fullmatch('[0-9a-f]{32}', nonce):
                raise PoseRejected('invalid_visual_descent_nonce')
            return V2_SERVO_PREFIX[self.default_speed] + nonce[8:]
        if ACTIONS[label][0] == 4 and self.default_speed is not None:
            cid = f'{AUTO_M4_PREFIX}{self.default_speed:03d}-{nonce}'
            if cid.startswith(V2_SERVO_IDS):
                raise PoseRejected('reserved_visual_descent_id')
            return cid
        if self.sequence_v2:
            return V2_PREFIX + nonce
        return super().command_id(label, nonce)

    def validate(self, request):
        if request.get('motor') == 4 and self._visual_descent():
            command = canonical_request(request)
            target = command['targetDegrees']
            if (not command['commandId'].startswith(V2_SERVO_IDS)
                    or not self.servo_min <= target <= SERVO_MAX or (target*8) % 1
                    or command != dict(self.profiles['shoulder/down'][0], targetDegrees=target,
                                       bootId=command['bootId'], commandId=command['commandId'])):
                raise PoseRejected('visual_descent_command_mismatch')
        else:
            second = self._next_descent()
            if second and request.get('targetDegrees') == second.profiles['shoulder/down'][0]['targetDegrees']:
                command = second.validate(request)
            else:
                command = super().validate(request)
            if command['commandId'].startswith(V2_SERVO_IDS):
                raise PoseRejected('reserved_visual_descent_id')
        # 정지 판단에는 여섯 방향 모두 남긴다. 제안·제출 시에만 축을 제한한다.
        if (getattr(self, 'timings', {}).get('elbow/up', {}).get('preemptiveClearance')
                and (command['motor'], command['pwm'], command['durationMs']) != (3, -178, 1000)):
            raise PoseRejected('preemptive_clearance_requires_elbow_up')
        if self.lateral_only_trial and command['motor'] != 5:
            raise PoseRejected('lateral_trial_requires_base')
        if self.left_edge_review and (command['motor'], command['pwm'], command['durationMs']) != (5, 178, 1500):
            raise PoseRejected('left_review_requires_base_left')
        if command['motor'] == 1 and command['pwm'] < 0:
            raise PoseRejected('return_path_unavailable')
        if self.sequence_v2 and not command['commandId'].startswith((V2_PREFIX, *V2_M4_IDS)):
            raise PoseRejected('sequence_v2_id_required')
        errors = output_check(command, self.default_speed, self.sequence_mode)['violations']
        if errors:
            raise PoseRejected(errors[0])
        if command['motor'] == 4 and not command['commandId'].startswith(
                f'{AUTO_M4_PREFIX}{self.default_speed:03d}-'):
            raise PoseRejected('shoulder_speed_binding_required')
        return command

    def validate_preflight_output(self, request, evidence):
        """이미 수집한 동일 요청의 HTTP 증거를 사용한다. 속도 설정이나 추가 조회는 없다."""
        self.validate(request)
        if request['motor'] == 4:
            limit = shoulder_drive_limit(request, evidence)
            shoulder = evidence['fullStatusReceipt']['json']['shoulderAngle']
            speed = shoulder['motorDefaultSpeed']
            if speed != self.default_speed or limit != planned_pwm(request['percent'], self.default_speed):
                raise PoseRejected('shoulder_default_speed_changed')
            if 'maxStartDeltaDeg' in getattr(self, 'timings', {}).get('shoulder/down', {}):
                current = evidence['collectionStatusReceipt']['json']['shoulderAngle']
                for sample in (shoulder, current):
                    selected = self.request_at_pose('shoulder/down', sample.get('angleDeg'),
                                                    request['bootId'], request['commandId'], request)
                    if selected['targetDegrees'] != request['targetDegrees']:
                        raise PoseRejected('shoulder_target_changed')

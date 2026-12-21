"""일반 양안 자율 명령의 출력·시간 검사. 관측과 과거 기록은 원래 후보를 보존한다."""
from learning.action_execution import AUTO_M4_PREFIX, V2_PREFIX, finite
from learning.attended_collection_profile import ordinary_output_limits, planned_pwm
from learning.dual_view_policy import ACTIONS, Catalog, PoseRejected, shoulder_drive_limit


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

    def __init__(self, profiles):
        super().__init__(profiles)
        self.sequence_mode = False
        self.sequence_v2 = False
        speeds = [profiles[label].get('motorDefaultSpeed')
                  for label, (cmd, _, _) in self.profiles.items() if cmd['motor'] == 4]
        self.default_speed = speeds[0] if speeds and all(
            type(v) is int and v == speeds[0] for v in speeds) else None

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
        return Catalog({'shoulder/down': profile})

    def _command_at(self, label, angle):
        timing = getattr(self, 'timings', {}).get(label, {})
        # 두 시작각 구간은 겹치지 않는다. 이번에 실제 측정한 각도로만 선택한다.
        if ('nextTargetDegrees' in timing and finite(angle)
                and angle <= timing['nextTargetDegrees'] + timing['maxStartDeltaDeg']):
            command = self._next_descent()._command_at(label, angle)
        else:
            command = super()._command_at(label, angle)
        if self.sequence_v2 and command['motor'] == 4:
            from learning.postclose_cycle import M4_MIN_DELTA
            delta = abs(command['targetDegrees']-angle)
            if delta <= M4_MIN_DELTA:
                raise PoseRejected('insufficient_shoulder_motion')
            limit = getattr(self, 'timings', {}).get(label, {}).get('maxStartDeltaDeg')
            if limit is not None and delta > limit:
                raise PoseRejected('shoulder_reentry_outside_start_range')
        return command

    def command_id(self, label, nonce):
        if ACTIONS[label][0] == 4 and self.default_speed is not None:
            return f'{AUTO_M4_PREFIX}{self.default_speed:03d}-{nonce}'
        if self.sequence_v2:
            return V2_PREFIX + nonce
        return super().command_id(label, nonce)

    def validate(self, request):
        second = self._next_descent()
        if second and request.get('targetDegrees') == second.profiles['shoulder/down'][0]['targetDegrees']:
            command = second.validate(request)
        else:
            command = super().validate(request)
        if command['motor'] == 1 and command['pwm'] < 0:
            raise PoseRejected('return_path_unavailable')
        if self.sequence_v2 and not command['commandId'].startswith((V2_PREFIX, 'auto-m4-204-')):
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
                    selected = self._command_at('shoulder/down', sample.get('angleDeg'))
                    if selected['targetDegrees'] != request['targetDegrees']:
                        raise PoseRejected('shoulder_target_changed')

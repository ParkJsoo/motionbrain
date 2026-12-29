"""Gazebo 전용 bounded 명령 포트와 동일 정책의 양안 입력 어댑터.

출력 기록은 가상 드라이버 이벤트다. 실제 장치 주소나 인증정보를 받지 않는다.
속도 계수와 어깨 영점은 실물 보정 전 명시적으로 지정하는 시뮬레이션 값이다.
"""
from __future__ import annotations

import copy
import math
import uuid

from learning.action_execution import canonical_request, simulated_m4_pwm
from learning.dual_view_capture import effective_vote, response_vote

JOINTS = {
    1: 'gripper_joint',
    2: 'wrist_pitch_joint',
    3: 'elbow_pitch_joint',
    4: 'shoulder_pitch_joint',
    5: 'base_yaw_joint',
}
# 표준 URDF의 pitch +각도는 상승이다. 실물 명령의 M3 down은 +PWM이므로
# M3만 반전한다. 속도 크기는 실측 동역학 보정값이 아니다.
STANDARD_MOTOR_POLARITIES = {1: 1, 2: 1, 3: -1, 4: 1, 5: 1}


def standard_motor_coefficients(magnitude=.001):
    """표준 URDF의 명령 방향에 양의 임시 rad/s/PWM 크기를 결합한다."""
    if type(magnitude) not in (float, int) or not math.isfinite(magnitude) or magnitude <= 0:
        raise ValueError('positive_finite_simulation_coefficient_required')
    return {motor: polarity * magnitude for motor, polarity in STANDARD_MOTOR_POLARITIES.items()}


class GazeboActionPort:
    """Use the host executor with one simulation epoch and finite virtual outputs."""
    def __init__(self, world, *, radians_per_pwm_second, shoulder_zero_degrees=180.):
        if set(radians_per_pwm_second) != set(JOINTS):
            raise ValueError('all_simulation_motor_coefficients_required')
        if any(type(v) not in (float, int) or not math.isfinite(v) or v == 0
               for v in radians_per_pwm_second.values()):
            raise ValueError('invalid_simulation_motor_coefficients')
        if not math.isfinite(shoulder_zero_degrees):
            raise ValueError('invalid_simulation_shoulder_zero')
        self.world = world
        self.coefficients = radians_per_pwm_second.copy()
        self.shoulder_zero = shoulder_zero_degrees
        self.boot = uuid.uuid4().hex
        self.host_clock_id = 'gazebo-simulation:' + self.boot
        self.records = {}
        self.entries = []
        self.active = None
        self.submit_count = 0
        self.cancel_count = 0
        self.hide_terminal = False
        self.world.on_step = self.tick

    def monotonic(self):
        return self.world.monotonic()

    def sleep(self, seconds):
        if self.active is not None:
            record = self.records[self.active['commandId']]
            remaining = (record['startedAtMs'] + self.active['durationMs']) / 1000 - self.monotonic()
            if 0 < remaining < seconds:
                self.world.step(remaining)
                seconds -= remaining
        if seconds > 1e-9:
            self.world.step(seconds)

    def shoulder_angle(self):
        return self.shoulder_zero + math.degrees(self.world.positions()[JOINTS[4]])

    def _check(self, request):
        request = canonical_request(request)
        if request['bootId'] != self.boot:
            raise ValueError('simulation_epoch_mismatch')
        return request

    def preflight(self, request):
        self._check(request)
        if self.active is not None:
            raise ValueError('simulation_output_active')
        return self.outputs()

    def _write(self, request, pwm, at_ms, reason):
        self.world.velocity(JOINTS[request['motor']], pwm * self.coefficients[request['motor']])
        at_ms = round(self.monotonic() * 1000)
        self.entries.append(dict(sequence=len(self.entries) + 1, atMs=at_ms,
                                 actionOrdinal=self.records[request['commandId']]['ordinal'],
                                 motor=request['motor'], pwm=pwm, reason=reason))

    def submit(self, request):
        request = self._check(request)
        cid = request['commandId']
        if cid in self.records:
            prior = self.records[cid]
            expected = {**{k: prior[k] for k in request if k != 'pwm'}, 'pwm': prior['requestedPwm']}
            if expected != request:
                raise ValueError('simulation_command_id_conflict')
            return dict(accepted=True, code='duplicate', record=copy.deepcopy(prior))
        if self.active is not None:
            raise ValueError('simulation_output_active')
        started = round(self.monotonic() * 1000)
        record = {k: v for k, v in request.items() if k != 'pwm'}
        record.update(requestedPwm=request['pwm'], ordinal=len(self.records) + 1,
                      startedAtMs=started, endedAtMs=0, elapsedMs=0, overrunMs=0,
                      outputOff=False, targetReached=False, state='running', reason='none')
        self.records[cid] = record
        self.active = request
        self.submit_count += 1
        pwm = request['pwm']
        if request['kind'] == 'shoulder':
            direction = 1 if request['targetDegrees'] > self.shoulder_angle() else -1
            direction *= 1 if self.coefficients[4] > 0 else -1
            pwm = direction * simulated_m4_pwm(request)
        self._write(request, pwm, started, 'driver_write')
        return dict(accepted=True, code='accepted', record=copy.deepcopy(record))

    def tick(self):
        if self.active is None:
            return
        request = self.active
        record = self.records[request['commandId']]
        elapsed = round(self.monotonic() * 1000) - record['startedAtMs']
        reached = False
        if request['kind'] == 'shoulder':
            driven = next(e['pwm'] for e in reversed(self.entries) if e['actionOrdinal'] == record['ordinal'])
            angle = self.shoulder_angle()
            increasing = driven * self.coefficients[4] > 0
            reached = angle >= request['targetDegrees'] if increasing else angle <= request['targetDegrees']
        if reached and elapsed <= request['durationMs']:
            self._finish('completed', 'target_reached', reached=True)
        elif elapsed >= request['durationMs']:
            exact_pulse = request['kind'] == 'pulse' and elapsed == request['durationMs']
            self._finish('completed' if exact_pulse else 'timed_out',
                         'duration_elapsed' if exact_pulse else 'deadline_exceeded')

    def _finish(self, state, reason, *, reached=False):
        request = self.active
        record = self.records[request['commandId']]
        ended = round(self.monotonic() * 1000)
        self._write(request, 0, ended, 'forced_off')
        ended = round(self.monotonic() * 1000)
        if state == 'completed' and ended - record['startedAtMs'] > request['durationMs']:
            state, reason = 'timed_out', 'deadline_exceeded'
        record.update(endedAtMs=ended, elapsedMs=ended-record['startedAtMs'],
                      overrunMs=max(0, ended-record['startedAtMs']-request['durationMs']),
                      outputOff=True, targetReached=reached, state=state, reason=reason)
        self.active = None

    def lookup(self, request):
        self._check(request)
        self.tick()
        record = copy.deepcopy(self.records[request['commandId']])
        if self.hide_terminal and record['state'] != 'running':
            raise TimeoutError('injected_simulation_terminal_loss')
        return record

    def cancel(self, request):
        self._check(request)
        self.cancel_count += 1
        applied = self.active is not None and self.active['commandId'] == request['commandId']
        if applied:
            self._finish('cancelled', 'cancelled')
        return dict(copy.deepcopy(self.records[request['commandId']]), cancelApplied=applied)

    def outputs(self):
        return dict(bootId=self.boot, clockDomain='controller_boot_millis', evidence='driver_write',
                    dropped=0, entries=copy.deepcopy(self.entries),
                    simulation=True, outputMeaning='gazebo_velocity_command_publication')

    def close(self):
        if self.active is not None:
            self._finish('cancelled', 'state_changed')


class GazeboPolicyObserver:
    """Keep Gazebo source timestamps while calling the existing image policy."""
    def __init__(self, policy, *, max_age, max_skew):
        self.policy = policy
        self.max_age = max_age
        self.max_skew = max_skew
        self.previous = None
        self.last_dissent = {}
        self.stops = {}
        self.last_source = {}

    def observe(self, side, near, *, now, active=None, close=None, candidates=None):
        for name, frame in (('external', side), ('gripper', near)):
            stamp = frame['sourceAt']
            if not math.isfinite(stamp) or stamp <= self.last_source.get(name, -1):
                raise ValueError('simulation_camera_duplicate_or_reordered')
            if not stamp <= frame['availableAt'] <= now:
                raise ValueError('simulation_camera_clock_invalid')
        earliest = min(side['sourceAt'], near['sourceAt'])
        vote = response_vote(self.policy, side['image'], near['image'], earliest, active, close,
                             candidates=candidates, require_candidates=True)
        vote.update(frameId=side['id'], nearFrameId=near['id'], decidedAt=now,
                    extClock=dict(sourceEarliest=side['sourceAt'], sourceLatest=side['sourceAt'],
                                  availableAt=side['availableAt']),
                    nearClock=dict(sourceEarliest=near['sourceAt'], sourceLatest=near['sourceAt'],
                                   availableAt=near['availableAt']),
                    simulation=True, previousPair=self.previous)
        effective_vote(vote, self.last_dissent, self.max_age, self.max_skew, stops=self.stops)
        self.previous = {k: vote.get(k) for k in ('action', 'extClock', 'nearClock', 'frameId', 'nearFrameId',
                          'activeCommandId', 'closeCommandId', 'candidateVerifiedOffAt',
                          'nearObservationMode', 'sideObservationMode')}
        self.last_source = {'external': side['sourceAt'], 'gripper': near['sourceAt']}
        return vote

"""기존 V2 접근 펄스의 시간 계획. 관측이 없을 때 구동을 계속할 권한을 주지 않는다."""
from dataclasses import dataclass
from typing import Optional

from learning.action_execution import PULSE_CUTOFF_LEAD_MS, SEQUENCE_V2, STOP_RESERVE_MS
from learning.attended_collection_profile import ordinary_output_limits
from learning.autonomous_output import SERVO_MIN, descent_profile

PROFILE = 'approach_onset_v1'
BRAKE_PROFILE = 'approach_m5_brake_v2'
NEAR_PROFILE = 'approach_near_brake_v3'
SIDE_PROFILE = 'approach_side_clearance_v4'
WRIST_PROFILE = 'approach_wrist_clearance_v5'
SHOULDER_PROFILE = 'approach_shoulder_reentry_v6'
SHOULDER_ONSET_PROFILE = 'approach_shoulder_onset_v7'
DEPTH_PROFILE = 'approach_shoulder_depth_v8'
CENTER_PROFILE = 'approach_centered_depth_v9'
PREEMPTIVE_PROFILE = 'approach_preemptive_clearance_v10'
VISUAL_SERVO = 'dual_view_visual_servo'


@dataclass(frozen=True)
class ApproachLimits:
    """등록된 접근이 허용하는 이격 축과 하강 범위. 거리나 후보 점수를 정하지 않는다."""
    clearance: str
    shoulder_target: Optional[float] = None
    quiet_review: bool = False
    depth_step: bool = False
    next_target: Optional[float] = None
    round_trip: bool = False

    @property
    def wrist(self):
        return self.clearance == 'wrist/up'


APPROACH_LIMITS = {
    SIDE_PROFILE: ApproachLimits('elbow/up'),
    WRIST_PROFILE: ApproachLimits('wrist/up'),
    SHOULDER_PROFILE: ApproachLimits('wrist/up', 218.5),
    SHOULDER_ONSET_PROFILE: ApproachLimits('wrist/up', 218.5, quiet_review=True),
    DEPTH_PROFILE: ApproachLimits('', 217.5, quiet_review=True, depth_step=True),
    CENTER_PROFILE: ApproachLimits('wrist/up', 216.875, quiet_review=True, depth_step=True, next_target=216.125),
    PREEMPTIVE_PROFILE: ApproachLimits('elbow/up', round_trip=True),
}
BRAKING_PROFILES = (BRAKE_PROFILE, NEAR_PROFILE, *APPROACH_LIMITS, VISUAL_SERVO)


@dataclass(frozen=True)
class ApproachGuards:
    """판단·구동 중 감시·정지 쌍 검증이 같은 명령표에서 읽는 관측 제약."""
    wrist: bool
    elbow: bool
    depth_step: bool
    servo: bool
    round_trip: bool

    @property
    def side(self):
        return self.wrist or self.elbow or self.depth_step

    @classmethod
    def read(cls, timings):
        shoulder = timings.get('shoulder/down', {})
        elbow = timings.get('elbow/up', {})
        return cls(bool(timings.get('wrist/up', {}).get('clearanceReviewMs')),
                   bool(elbow.get('clearanceReviewMs')), bool(shoulder.get('depthStep')),
                   bool(shoulder.get('visualServo')), bool(elbow.get('preemptiveClearance')))


# M2·M3는 첫 비영 쓰기부터 외부 턱끝이 2px 넘게 변한 첫 표본까지의
# 시각 상한을 10ms 단위로 올렸다. M5는 수동 왼쪽에서 두 영상에 움직임이
# 드러난 약 1초를 기준으로 잡았다. 오른쪽은 영상이 끊겨 같은 축의 임시값이다.
# 기계적 기동 시각이나 최소 통전 시간이 아니다.
ONSET_MS = {'wrist/up': 680, 'wrist/down': 510, 'elbow/up': 440, 'elbow/down': 590,
            'base/left': 1050, 'base/right': 1050}


def pulse_timing(label):
    """기동 여유와 약 200ms 간격 두 관측의 여유를 더해 명령 상한을 정한다."""
    if label not in ONSET_MS:
        raise ValueError('unsupported_joint_timing')
    onset = ONSET_MS[label]
    reserve = STOP_RESERVE_MS + PULSE_CUTOFF_LEAD_MS
    limits = ordinary_output_limits()
    rounded = ((onset + 400 + reserve + 49) // 50) * 50
    duration = min(limits['maximumDurationMs'], max(limits['minimumDurationMs'], rounded))
    return dict(onsetAllowanceMs=onset, durationMs=duration, cutoffMs=duration-reserve,
                borrowedDirection=label == 'base/right')


def servo_profiles(*, speed=255):
    """거리별로 명령을 다시 등록하지 않는다. M4 목표는 격자의 하한을 나타낸다."""
    profiles = {}
    for label, motor, pwm in (('base/left', 5, 178), ('base/right', 5, -204),
                              ('elbow/down', 3, 178), ('wrist/up', 2, 178)):
        profiles[label] = dict(command=dict(kind='pulse', motor=motor, pwm=pwm, percent=0,
                                            targetDegrees=0, durationMs=pulse_timing(label)['durationMs']))
    profiles['shoulder/down'] = descent_profile(SERVO_MIN, speed)
    return profiles


def descent_timing():
    return dict(durationMs=1500, cutoffMs=650, nearReviewMs=400,
                maxStartDeltaDeg=1., quietReviewMs=500,
                stopReserveMs=STOP_RESERVE_MS, visualServo=True)


def check_joint_timing(plan, profiles):
    """기존 계획의 시간을 조용히 바꾸지 않는다. 선택한 버전과 명시된 명령을 대조한다."""
    if 'jointTiming' not in plan:
        return {}
    if (plan['jointTiming'] not in (PROFILE, *BRAKING_PROFILES) or plan.get('controllerProfile') != SEQUENCE_V2
            or 'responsePolicy' not in plan or not profiles):
        raise ValueError('invalid_joint_timing_profile')
    if plan['jointTiming'] == VISUAL_SERVO:
        if (profiles not in (servo_profiles(), servo_profiles(speed=204)) or type(plan.get('maxActions')) is not int
                or not 1 <= plan['maxActions'] <= 8):
            raise ValueError('visual_servo_profile_mismatch')
        timings = {k: pulse_timing(k) for k in profiles if k != 'shoulder/down'}
        for k in ('base/left', 'base/right'):
            timings[k]['visualBrake'] = True
        timings['elbow/down']['nearReviewMs'] = ONSET_MS['elbow/down']
        timings['wrist/up'].update(clearanceReviewMs=ONSET_MS['wrist/up'], alignmentEdgeReviewMs=500)
        timings['shoulder/down'] = descent_timing()
        return timings
    limits = APPROACH_LIMITS.get(plan['jointTiming'], ApproachLimits(''))
    centered = limits.next_target is not None
    depth = limits.depth_step
    if centered:
        if (set(profiles) != {'shoulder/down', 'wrist/up'} or plan.get('maxActions') != 3
                or profiles['shoulder/down'].get('nextTargetDegrees') != limits.next_target
                or profiles['wrist/up']['command']['pwm'] != 178):
            raise ValueError('centered_depth_profile_mismatch')
    elif depth and (set(profiles) != {'shoulder/down'} or plan.get('maxActions') != 1):
        raise ValueError('single_shoulder_descent_required')
    shoulder = limits.shoulder_target is not None
    timings = {label: pulse_timing(label) for label in profiles if not (shoulder and label == 'shoulder/down')}
    if plan['jointTiming'] in BRAKING_PROFILES and not depth:
        for label, pwm in (('base/left', 178), ('base/right', -204)):
            if label not in profiles or profiles[label]['command']['pwm'] != pwm:
                raise ValueError('joint_timing_m5_profile_mismatch')
            timings[label]['visualBrake'] = True
    early = limits.round_trip
    if early and (set(profiles) != set(ONSET_MS) or type(plan.get('maxActions')) is not int
                  or plan['maxActions'] != 1 or profiles['wrist/up']['command']['pwm'] != 178
                  or any(k in plan for k in ('phase1M3Pilot', 'm3Agreement', 'tableGrip', 'lateralOnlyTrial'))):
        raise ValueError('invalid_preemptive_clearance_profile')
    if plan['jointTiming'] == NEAR_PROFILE or limits.clearance == 'elbow/up':
        for label, pwm in (('elbow/down', 178), ('wrist/down', -178)):
            if label not in profiles or profiles[label]['command']['pwm'] != pwm:
                raise ValueError('joint_timing_descent_profile_mismatch')
            # 근접 하강에서만 기동 여유를 정지 재검토 시점으로 쓴다. 최소 구동 시간이 아니다.
            timings[label]['nearReviewMs'] = ONSET_MS[label]
    if limits.clearance == 'elbow/up':
        if 'elbow/up' not in profiles or profiles['elbow/up']['command']['pwm'] != -178:
            raise ValueError('joint_timing_clearance_profile_mismatch')
        timings['elbow/up']['clearanceReviewMs'] = ONSET_MS['elbow/up']
        if early:
            timings['elbow/up']['preemptiveClearance'] = True
    if limits.wrist and not depth:
        descent = 'shoulder/down' if shoulder else 'wrist/down'
        if (set(profiles) != {'base/left', 'base/right', 'wrist/up', descent}
                or profiles['wrist/up']['command']['pwm'] != 178
                or not shoulder and profiles['wrist/down']['command']['pwm'] != -178):
            raise ValueError('joint_timing_wrist_profile_mismatch')
        timings['wrist/up']['clearanceReviewMs'] = ONSET_MS['wrist/up']
        # 근접 상승에서 첫 이동이 보인 외부 표본(수락 후 492ms)을 참고한
        # 정지 검토 시점이다. 기동 여유·펄스 상한과 실제 진행 판정은 유지한다.
        timings['wrist/up']['alignmentEdgeReviewMs'] = 500
        if not shoulder:
            timings['wrist/down']['nearReviewMs'] = ONSET_MS['wrist/down']
    if centered:
        timings['wrist/up'].update(clearanceReviewMs=ONSET_MS['wrist/up'], alignmentEdgeReviewMs=500)
    for label, timing in timings.items():
        command = profiles[label]['command']
        if command['kind'] != 'pulse' or command['durationMs'] != timing['durationMs']:
            raise ValueError('joint_timing_command_mismatch')
    if shoulder:
        profile = profiles['shoulder/down']
        target = limits.shoulder_target
        if dict(command=profile['command'], motorDefaultSpeed=profile.get('motorDefaultSpeed')) not in (
                descent_profile(target), descent_profile(target, 204)):
            raise ValueError('shoulder_reentry_profile_mismatch')
        # AS5600 목표 제어. 400ms는 유효한 관측 중 정지 요청 시점이며 기동 보장이 아니다.
        timings['shoulder/down'] = dict(durationMs=1500, cutoffMs=650, nearReviewMs=400,
                                        maxStartDeltaDeg=1.)
        if depth:
            timings['shoulder/down']['depthStep'] = True
        if centered:
            # 두 근접 하강에서 중심 오차가 각각 0.66px, 0.59px 커졌다.
            timings['shoulder/down'].update(centerReservePx=.7, nextTargetDegrees=limits.next_target)
        if limits.quiet_review:
            # M4의 50ms 갱신 간격 두 번만 추가로 검토한다. 실제 쓰기 횟수는 보장하지 않는다.
            timings['shoulder/down'].update(quietReviewMs=500, stopReserveMs=STOP_RESERVE_MS)
    return timings

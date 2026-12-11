"""근거가 기록된 가상 초기 자세를 한 번만 적용한다. 속도 출력은 작성하지 않는다."""
import math

from learning.gazebo_action_port import JOINTS

LAYOUT_SCHEMA = 'motionbrain.gazebo_layout.v1'
OPPOSING_JOINT = 'gripper_opposing_joint'


def finite_vector(value, size, name):
    if (not isinstance(value, list) or len(value) != size
            or any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError('invalid_layout_' + name)
    return value


def validate_initial_joints(positions, limits):
    names = set(JOINTS.values())
    if not isinstance(positions, dict) or set(positions) != names or set(limits) != names:
        raise ValueError('layout_requires_all_five_joints')
    for name, position in positions.items():
        finite_vector([position], 1, 'joint_' + name)
        bounds = finite_vector(limits[name], 2, 'limits_' + name)
        if bounds[0] > bounds[1] or not bounds[0] <= position <= bounds[1]:
            raise ValueError(f'layout_joint_outside_source_limit:{name}:{position}:{bounds}')


def validate_layout(layout, robot):
    if not isinstance(layout, dict) or layout.get('schemaVersion') != LAYOUT_SCHEMA:
        raise ValueError('invalid_layout_schema')
    if (layout.get('calibrationStatus') != 'uncalibrated'
            or any(layout.get(key) is not False for key in
                   ('calibrated', 'controlEligible', 'trainingEligible'))):
        raise ValueError('layout_must_remain_uncalibrated_and_ineligible')
    evidence = layout.get('evidence')
    if not isinstance(evidence, list) or not evidence or any(
            not isinstance(item, str) or not item.strip() for item in evidence):
        raise ValueError('layout_evidence_required')
    limits = {}
    for name in JOINTS.values():
        joint = robot.find(f"joint[@name='{name}']/axis/limit")
        if joint is None:
            raise ValueError('layout_source_joint_limit_missing:' + name)
        try:
            limits[name] = [float(joint.findtext(key)) for key in ('lower', 'upper')]
        except (ValueError, TypeError) as exc:
            raise ValueError('layout_source_joint_limit_invalid:' + name) from exc
    validate_initial_joints(layout.get('initialJoints'), limits)
    for name, frame in [('externalCamera', 'world'), ('nearCamera', 'gripper_link')]:
        item = layout.get(name)
        if not isinstance(item, dict) or item.get('frame') != frame:
            raise ValueError('invalid_layout_camera_frame:' + name)
        finite_vector(item.get('pose'), 6, name + '_pose')
        fov = finite_vector([item.get('horizontalFov')], 1, name + '_fov')[0]
        if not 0 < fov < math.pi:
            raise ValueError('invalid_layout_camera_fov:' + name)
        if 'alignVisuals' in item and type(item['alignVisuals']) is not bool:
            raise ValueError('invalid_layout_align_visuals_flag')
    obj = layout.get('object')
    if not isinstance(obj, dict) or obj.get('frame') != 'world':
        raise ValueError('invalid_layout_object_frame')
    finite_vector(obj.get('pose'), 6, 'object_pose')
    if any(v <= 0 for v in finite_vector(obj.get('size'), 3, 'object_size')):
        raise ValueError('invalid_layout_object_size')
    return limits


def initial_mimic(robot, positions):
    """현재 원본의 반대턱 관계만 지원한다. 독립 명령 축이나 영점을 추가하지 않는다."""
    axis = robot.find(f"joint[@name='{OPPOSING_JOINT}']/axis")
    mimic = None if axis is None else axis.find('mimic')
    if (mimic is None or mimic.get('joint') != 'gripper_joint' or mimic.get('axis') != 'axis'
            or [float(mimic.findtext(key, 'nan')) for key in ('multiplier', 'offset', 'reference')]
            != [-1., 0., 0.]):
        raise ValueError('layout_opposing_mimic_unsupported')
    bounds = [float(axis.findtext('limit/' + key, 'nan')) for key in ('lower', 'upper')]
    position = -positions['gripper_joint']
    finite_vector(bounds, 2, 'opposing_limits')
    if not bounds[0] <= position <= bounds[1]:
        raise ValueError('layout_opposing_joint_outside_source_limit')
    return dict(joint=OPPOSING_JOINT, leader='gripper_joint', multiplier=-1., offset=0.,
                reference=0., limits=bounds, position=position)


class InitialPoseGate:
    """같은 출력기의 초기화·첫 실제 readback을 묶는다. 실패 후 복구하지 않는다."""
    def __init__(self, payload):
        validate_initial_joints(payload['initialJoints'], payload['jointLimits'])
        self.expected = dict(payload['initialJoints'])
        self.mimic = payload['initialMimic']
        if (self.mimic.get('joint') != OPPOSING_JOINT or self.mimic.get('leader') != 'gripper_joint'
                or self.mimic.get('multiplier') != -1 or self.mimic.get('offset') != 0
                or self.mimic.get('reference') != 0
                or self.mimic.get('position') != -self.expected['gripper_joint']):
            raise ValueError('layout_opposing_mimic_invalid')
        bounds = finite_vector(self.mimic.get('limits'), 2, 'opposing_limits')
        if not bounds[0] <= self.mimic['position'] <= bounds[1]:
            raise ValueError('layout_opposing_joint_outside_source_limit')
        self.state = 'pending'
        self.applied = []
        self.readback = None
        self.error = None

    def apply(self, joints, ecm, opposing_joint):
        if self.state != 'pending':
            raise ValueError('layout_initial_pose_already_applied')
        self.state = 'failed'  # Partial writes can never authorize the owner.
        try:
            for motor, name in JOINTS.items():
                joints[motor].reset_position(ecm, [self.expected[name]])
                self.applied.append(name)
            opposing_joint.reset_position(ecm, [self.mimic['position']])
            self.applied.append(OPPOSING_JOINT)
        except Exception as exc:
            self.error = 'layout_initial_reset_failed:' + type(exc).__name__
            raise ValueError(self.error) from exc
        self.state = 'applied'

    def observe(self, positions, at_ns, opposing_position):
        if self.state != 'applied':
            return self.state == 'verified'
        self.readback = dict(atNs=at_ns, positions={JOINTS[m]: v if v is None or math.isfinite(v)
                                                   else repr(v) for m, v in positions.items()})
        valid = (set(positions) == set(JOINTS)
                 and all(type(v) in (int, float) and math.isfinite(v)
                         and abs(v-self.expected[JOINTS[m]]) <= 1e-5 for m, v in positions.items()))
        self.readback['opposingPosition'] = (opposing_position if opposing_position is None
                                            or math.isfinite(opposing_position) else repr(opposing_position))
        valid = (valid and type(opposing_position) in (int, float) and math.isfinite(opposing_position)
                 and abs(opposing_position-self.mimic['position']) <= 1e-5)
        self.state = 'verified' if valid else 'failed'
        if not valid:
            self.error = 'layout_initial_readback_mismatch'
        return valid

    def invalidate_reset(self):
        self.state, self.error = 'failed', 'layout_simulation_reset_requires_restart'

    def snapshot(self):
        return dict(state=self.state, expected=self.expected, applied=self.applied,
                    initialMimic=self.mimic, readback=self.readback, error=self.error, toleranceRadians=1e-5)

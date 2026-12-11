"""명시적인 가정으로 만든 Gazebo 충돌체와 시뮬레이션 접촉 지표.

실물 질량·마찰·구동 계수의 식별을 수행하지 않는다. 실제 평가 자료가 없는
모델의 상태는 항상 uncalibrated이며 실물 집기 허용 근거로 사용할 수 없다.
"""
from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET

ROBOT = 'MotionBrain_uncalibrated'
OBJECT = 'policy_pink_prism'
JAW_LINKS = {'left': 'gripper_jaw_link', 'right': 'gripper_opposing_jaw_link'}
# 주 구조와 양턱 패드만 복사한다. 장식용 핀·리브로 접촉을 중복시키지 않는다.
COLLISION_VISUALS = {
    'base_link': (0, 1, 2), 'shoulder_link': (0, 1),
    'upper_arm_link': (0, 2), 'forearm_link': (0, 2),
    'wrist_link': (0, 2), 'gripper_link': (0, 2),
    'gripper_jaw_link': (0, 2), 'gripper_opposing_jaw_link': (0, 2),
}


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _set(parent, tag, value, **attrs):
    element = parent.find(tag)
    if element is None:
        element = ET.SubElement(parent, tag, attrs)
    element.text = str(value)
    return element


def _surface(collision, friction):
    surface = ET.SubElement(collision, 'surface')
    ode = ET.SubElement(ET.SubElement(surface, 'friction'), 'ode')
    for name in ('mu', 'mu2'):
        _set(ode, name, friction)
    # Friction must be verified on the installed engine, not assumed from XML.


def _contact_sensor(link, collision, topic):
    sensor = ET.SubElement(link, 'sensor', name=collision + '_contact', type='contact')
    _set(sensor, 'always_on', 'true')
    _set(sensor, 'update_rate', '100')
    contact = ET.SubElement(sensor, 'contact')
    _set(contact, 'collision', collision)
    _set(contact, 'topic', topic)


def add_contact_model(tree, *, object_mass=.02, friction=.6):
    """Return a modified copy and an explicit assumptions manifest.

    Input is the policy world from gazebo_policy_world.build. Robot geometry,
    gravity compensation and actuator implementation remain the source model's
    approximations. Directly joined links are excluded from self-contact by the
    engine; other modeled links may collide when self_collide is supported.
    """
    if not _finite(object_mass) or not .001 <= object_mass <= .2:
        raise ValueError('simulation_object_mass_out_of_range')
    if not _finite(friction) or not 0 <= friction <= 2:
        raise ValueError('simulation_friction_out_of_range')
    tree = copy.deepcopy(tree)
    root = tree.getroot() if isinstance(tree, ET.ElementTree) else tree
    world = root.find('world')
    robot = world.find(f"model[@name='{ROBOT}']") if world is not None else None
    obj = world.find(f"model[@name='{OBJECT}']") if world is not None else None
    if robot is None or obj is None:
        raise ValueError('policy_robot_and_object_required')
    try:
        gravity = [float(value) for value in world.findtext('gravity', '').split()]
    except ValueError as exc:
        raise ValueError('contact_world_requires_downward_gravity') from exc
    if (len(gravity) != 3 or not all(math.isfinite(value) for value in gravity)
            or gravity[0] != 0 or gravity[1] != 0 or gravity[2] >= 0):
        raise ValueError('contact_world_requires_downward_gravity')
    if any(link.findall('collision') for link in robot.findall('link')):
        raise ValueError('robot_contact_model_already_present')
    if world.find("plugin[@name='gz::sim::systems::Contact']") is None:
        ET.SubElement(world, 'plugin', filename='gz-sim-contact-system', name='gz::sim::systems::Contact')
    _set(robot, 'self_collide', 'true')
    topics = {}
    count = 0
    for name, indexes in COLLISION_VISUALS.items():
        link = robot.find(f"link[@name='{name}']")
        if link is None:
            raise ValueError('contact_link_missing:' + name)
        visuals = link.findall('visual')
        for index in indexes:
            if index >= len(visuals):
                raise ValueError('contact_visual_missing:' + name)
            visual = visuals[index]
            collision_name = 'contact_visual_' + str(index)
            collision = ET.SubElement(link, 'collision', name=collision_name)
            for tag in ('pose', 'geometry'):
                value = visual.find(tag)
                if value is not None:
                    collision.append(copy.deepcopy(value))
            _surface(collision, friction)
            count += 1
            side = next((side for side, jaw in JAW_LINKS.items() if jaw == name), None)
            if side:
                topic = f'/motionbrain/contact/{side}_{index}'
                topics[topic] = dict(link=name, collision=collision_name)
                _contact_sensor(link, collision_name, topic)
    link = obj.find("link[@name='object']")
    visual = link.find('visual') if link is not None else None
    if visual is None or visual.find('geometry/box/size') is None or link.find('collision') is not None:
        raise ValueError('single_box_policy_object_required')
    size = [float(value) for value in visual.findtext('geometry/box/size').split()]
    if len(size) != 3 or any(not math.isfinite(v) or not 0 < v <= .5 for v in size):
        raise ValueError('invalid_simulation_object_size')
    _set(obj, 'static', 'false')
    _set(link, 'gravity', 'true')
    if link.find('inertial') is not None:
        raise ValueError('object_inertia_already_present')
    inertia = ET.SubElement(link, 'inertial')
    _set(inertia, 'mass', object_mass)
    tensor = ET.SubElement(inertia, 'inertia')
    for key, first, second in [('ixx', 1, 2), ('iyy', 0, 2), ('izz', 0, 1)]:
        _set(tensor, key, object_mass * (size[first]**2 + size[second]**2) / 12)
    for key in ('ixy', 'ixz', 'iyz'):
        _set(tensor, key, 0)
    collision = ET.SubElement(link, 'collision', name='object_contact')
    collision.append(copy.deepcopy(visual.find('geometry')))
    _surface(collision, friction)
    _contact_sensor(link, 'object_contact', '/motionbrain/contact/object')
    topics['/motionbrain/contact/object'] = dict(link='object', collision='object_contact')
    plugin = ET.SubElement(obj, 'plugin', filename='gz-sim-pose-publisher-system', name='gz::sim::systems::PosePublisher')
    _set(plugin, 'publish_link_pose', 'true')
    _set(plugin, 'publish_model_pose', 'true')
    _set(plugin, 'use_pose_vector_msg', 'true')
    _set(plugin, 'update_frequency', 100)
    ground = world.find("model[@name='ground']/link/collision")
    if ground is None:
        raise ValueError('existing_table_collision_required')
    if ground.find('surface') is None:
        _surface(ground, friction)
    manifest = dict(schema='motionbrain.gazebo_contact.v1', calibrationStatus='uncalibrated',
                    controlEligible=False, robot=ROBOT, object=OBJECT, robotCollisions=count,
                    objectSizeMeters=size, objectMassKg=object_mass, friction=friction,
                    gravityMetersPerSecondSquared=gravity,
                    assumedRanges=dict(objectMassKg=[.001, .2], friction=[0, 2]),
                    contactTopics=topics, objectPoseTopic=f'/model/{OBJECT}/pose',
                    physicalFitTrials=0, independentPhysicalValidationTrials=0,
                    limitations=['형상은 기존 외형 근사이며 턱끝·카메라 보정은 별도 필요',
                                 '로봇 질량·관성·중력 보상과 구동기는 원본 가정 유지',
                                 '마찰과 자기 충돌의 지원은 설치한 물리 엔진에서 별도 확인',
                                 '기하 충돌·센서 출력은 실물 접촉·집기 성공을 증명하지 않음'])
    return tree, manifest


def object_bottom(position, quaternion_xyzw, size):
    """World-z lower bound of an oriented box, not a camera depth estimate."""
    values = [*position, *quaternion_xyzw, *size]
    if len(position) != 3 or len(quaternion_xyzw) != 4 or len(size) != 3 or not all(_finite(v) for v in values):
        raise ValueError('invalid_object_pose')
    x, y, z, w = quaternion_xyzw
    norm = sum(v*v for v in quaternion_xyzw)
    if abs(norm-1) > 1e-5 or any(v <= 0 for v in size):
        raise ValueError('invalid_object_orientation_or_size')
    row_z = (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))
    return position[2] - sum(abs(r)*s/2 for r, s in zip(row_z, size))


class ContactMetrics:
    """Score only explicitly sampled simulator pose/contact, including gaps."""
    def __init__(self, *, baseline_bottom, min_rise=.01, hold_seconds=3., max_sample_gap=.15):
        if not all(_finite(v) for v in (baseline_bottom, min_rise, hold_seconds, max_sample_gap)) or min(min_rise, hold_seconds, max_sample_gap) <= 0:
            raise ValueError('invalid_contact_thresholds')
        self.baseline = baseline_bottom
        self.min_rise, self.hold_seconds, self.max_gap = min_rise, hold_seconds, max_sample_gap
        self.previous = None
        self.start = None
        self.longest = 0.
        self.samples = self.bilateral = self.table = 0
        self.max_rise = float('-inf')

    def add(self, *, at, bottom, left_object, right_object, table_object):
        if not _finite(at) or not _finite(bottom) or at < 0 or any(type(v) is not bool for v in (left_object, right_object, table_object)):
            raise ValueError('invalid_contact_sample')
        if self.previous is not None and at <= self.previous:
            raise ValueError('contact_time_not_increasing')
        rise = bottom-self.baseline
        qualified = left_object and right_object and not table_object and rise >= self.min_rise
        if self.previous is not None and at-self.previous > self.max_gap:
            self.start = None
        if qualified:
            if self.start is None:
                self.start = at
            self.longest = max(self.longest, at-self.start)
        else:
            self.start = None
        self.previous = at
        self.samples += 1
        self.bilateral += int(left_object and right_object)
        self.table += int(table_object)
        self.max_rise = max(self.max_rise, rise)

    def result(self):
        return dict(scope='simulation_contact_only', samples=self.samples, bilateralContactSamples=self.bilateral,
                    tableContactSamples=self.table, maximumBottomRiseMeters=self.max_rise if self.samples else None,
                    longestObservedHoldSeconds=self.longest, sampledHoldSatisfied=self.longest >= self.hold_seconds,
                    thresholds=dict(minRiseMeters=self.min_rise, holdSeconds=self.hold_seconds, maxSampleGapSeconds=self.max_gap),
                    physicalValidation='not_performed', controlEligible=False)


def score_contact_trace(poses, contacts, *, object_size, baseline_bottom=0., min_rise=.01, hold_seconds=3.):
    """Join only equal source timestamps; missing contact is never free space.

    The object collision sensor reports every pair touching that collision at a
    source update. Its absent message is unknown, not proof of absent contact.
    """
    objects = f'{OBJECT}::object::object_contact'
    ground = 'ground::ground::collision_ground'
    jaws = {side: {f'{ROBOT}::{link}::contact_visual_{index}' for index in (0, 2)}
            for side, link in JAW_LINKS.items()}
    by_time = {}
    for row in contacts:
        if not _finite(row['at']) or row['at'] < 0:
            raise ValueError('invalid_contact_timestamp')
        key = round(row['at'] * 1e9)
        if key in by_time:
            raise ValueError('duplicate_contact_timestamp')
        by_time[key] = row
    metrics = ContactMetrics(baseline_bottom=baseline_bottom, min_rise=min_rise, hold_seconds=hold_seconds)
    previous = -1.
    unmatched = 0
    for pose in poses:
        if not _finite(pose['at']) or pose['at'] <= previous:
            raise ValueError('pose_time_not_increasing')
        previous = pose['at']
        contact = by_time.get(round(pose['at'] * 1e9))
        if contact is None:
            unmatched += 1
            # Even a short data gap cannot join two holds across missing proof.
            metrics.start = None
            continue
        others = set()
        for pair in contact['pairs']:
            if not isinstance(pair, (list, tuple)) or len(pair) != 2 or objects not in pair:
                raise ValueError('contact_not_bound_to_object')
            others.update(value for value in pair if value != objects)
        metrics.add(at=pose['at'], bottom=object_bottom(pose['position'], pose['rotation'], object_size),
                    left_object=bool(others & jaws['left']), right_object=bool(others & jaws['right']),
                    table_object=ground in others)
    return dict(metrics.result(), poseSamples=len(poses), unmatchedContactPoseSamples=unmatched,
                contactSamples=len(contacts), sourceTimeJoin='exact_nanosecond')

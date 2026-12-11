#!/usr/bin/env python3
"""기존 SDF에서 정책 연결용 두 카메라와 가상 속도 입력을 구성한다."""
import argparse
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.gazebo_action_port import JOINTS


def child(parent, tag, value, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    node.text = str(value)
    return node


def camera(link, name, pose, width, height, fov):
    sensor = ET.SubElement(link, 'sensor', name=name, type='camera')
    child(sensor, 'pose', pose)
    child(sensor, 'always_on', 'true')
    child(sensor, 'update_rate', 20)
    child(sensor, 'topic', '/motionbrain/policy/' + name)
    lens = ET.SubElement(sensor, 'camera')
    child(lens, 'horizontal_fov', fov)
    image = ET.SubElement(lens, 'image')
    for key, value in [('width', width), ('height', height), ('format', 'R8G8B8')]:
        child(image, key, value)
    clip = ET.SubElement(lens, 'clip')
    child(clip, 'near', '.005')
    child(clip, 'far', '5')


def build(source, output):
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    world.set('name', 'motionbrain_policy')
    physics = world.find('physics')
    if physics is None:
        physics = ET.SubElement(world, 'physics', name='policy_physics', type='ignored')
    child(physics, 'max_step_size', '.001')
    child(physics, 'real_time_factor', '0')
    sensors = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system',
                            name='gz::sim::systems::Sensors')
    child(sensors, 'render_engine', 'ogre2')
    robot = world.find("model[@name='MotionBrain_uncalibrated']")
    if robot is None:
        raise ValueError('motionbrain_source_model_missing')
    for plugin in list(robot.findall('plugin')):
        if plugin.get('name') == 'gz::sim::systems::JointPositionController':
            robot.remove(plugin)
        elif plugin.get('name') == 'gz::sim::systems::JointStatePublisher':
            plugin.find('topic').text = '/motionbrain/policy/joint_states'
    for joint in JOINTS.values():
        controller = ET.SubElement(robot, 'plugin', filename='gz-sim-joint-controller-system',
                                   name='gz::sim::systems::JointController')
        child(controller, 'joint_name', joint)
        child(controller, 'topic', '/motionbrain/policy/' + joint + '/cmd_vel')
        child(controller, 'initial_velocity', '0')
    external = ET.SubElement(world, 'model', name='policy_external_camera')
    child(external, 'static', 'true')
    link = ET.SubElement(external, 'link', name='camera')
    camera(link, 'external', '.12 .65 .20 0 .08 -1.57079632679', 1920, 1080, .8)
    gripper = robot.find("link[@name='tool0']")
    if gripper is None:
        raise ValueError('tool0_link_missing')
    camera(gripper, 'gripper', '0 0 .07 0 1.57079632679 0', 320, 240, 1.05)
    # The object makes optical admission failures inspectable before any contact
    # calibration. Its dimensions and pose are explicit simulation assumptions.
    obj = ET.SubElement(world, 'model', name='policy_pink_prism')
    child(obj, 'static', 'true')
    child(obj, 'pose', '.22 0 .035 0 0 0')
    link = ET.SubElement(obj, 'link', name='object')
    visual = ET.SubElement(link, 'visual', name='pink')
    box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    child(box, 'size', '.02 .02 .07')
    material = ET.SubElement(visual, 'material')
    child(material, 'diffuse', '1 .03 .38 1')
    child(material, 'ambient', '1 .03 .38 1')
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(output)
    ET.indent(tree)
    tree.write(output, encoding='unicode')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not args.output.resolve().is_relative_to(ROOT / '.local'):
        parser.error('가상 장면은 .local 아래에 저장해야 합니다')
    build(args.source, args.output)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""기존 SDF에서 정책 연결용 두 카메라와 가상 속도 입력을 구성한다."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.gazebo_action_port import JOINTS
from learning.gazebo_initial_pose_system import initial_mimic, validate_layout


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


def visual_development_scene(world, robot):
    """영상 정책의 입출력 연결을 위한 명시적 가상 배치. 실물 보정값 없음."""
    # The Bullet display model drifts under zero velocity commands with gravity.
    # This opt-in visual development scene explicitly uses compensated dynamics.
    world.find('gravity').text = '0 0 0'
    external = world.find("model[@name='policy_external_camera']/link/sensor/pose")
    external.text = '.18 .65 .15 0 0 -1.57079632679'
    robot.find("link[@name='tool0']/sensor/pose").text = '0 0 .06 3.14159265359 1.57079632679 0'
    prism = world.find("model[@name='policy_pink_prism']")
    prism.find('pose').text = '.31 0 .035 0 0 0'
    material = prism.find('link/visual/material')
    material.find('diffuse').text = '0 0 0 1'
    material.find('ambient').text = '0 0 0 1'
    child(material, 'emissive', '1 .03 .38 1')
    forearm = robot.find("link[@name='forearm_link']")
    for index, (x, z) in enumerate([(.09, .01), (.07, .0125)]):
        visual = ET.SubElement(forearm, 'visual', name='policy_green_mark_' + str(index))
        child(visual, 'pose', f'{x} .027 {z} 0 0 0')
        box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        child(box, 'size', '.009 .001 .009')
        material = ET.SubElement(visual, 'material')
        child(material, 'diffuse', '0 0 0 1')
        child(material, 'ambient', '0 0 0 1')
        child(material, 'emissive', '.45 .68 .48 1')


def apply_layout(world, robot, layout, limits, source_hash):
    """원본 링크·중력을 보존하고 명시적 근사 배치와 출처를 SDF에 기록한다."""
    def values(items):
        return ' '.join(str(value) for value in items)

    external = world.find("model[@name='policy_external_camera']/link/sensor")
    external.find('pose').text = values(layout['externalCamera']['pose'])
    external.find('camera/horizontal_fov').text = str(layout['externalCamera']['horizontalFov'])
    tool = robot.find("link[@name='tool0']")
    near = tool.find("sensor[@name='gripper']")
    gripper = robot.find("link[@name='gripper_link']")
    if gripper is None:
        raise ValueError('layout_gripper_link_missing')
    tool.remove(near)
    gripper.append(near)
    near.find('pose').text = values(layout['nearCamera']['pose'])
    near.find('camera/horizontal_fov').text = str(layout['nearCamera']['horizontalFov'])
    visual_alignment = None
    if layout['nearCamera'].get('alignVisuals', False):
        visual_alignment = align_camera_visuals(robot, layout['nearCamera']['pose'])
    obj = world.find("model[@name='policy_pink_prism']")
    obj.find('pose').text = values(layout['object']['pose'])
    obj.find('link/visual/geometry/box/size').text = values(layout['object']['size'])
    plugin = next(p for p in robot.findall('plugin')
                  if p.findtext('module_name') == 'learning.gazebo_deadline_system')
    child(plugin, 'initial_pose_json', json.dumps(dict(
        initialJoints=layout['initialJoints'], jointLimits=limits,
        initialMimic=initial_mimic(robot, layout['initialJoints']),
        sourceSha256=source_hash, layout=layout, cameraVisualAlignment=visual_alignment),
        allow_nan=False, sort_keys=True))


def align_camera_visuals(robot, pose):
    """원본 URDF 이름·형상을 확인한 세 외형만 센서와 같은 프레임으로 옮긴다."""
    raw = (ROOT/'ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf').read_bytes()
    reference = ET.fromstring(raw).find("link[@name='gripper_link']")
    gripper = robot.find("link[@name='gripper_link']")
    names = {'owi_camera_board', 'owi_camera_white_wrap', 'owi_camera_lens'}
    matched = []
    for index, original in enumerate(reference.findall('visual')):
        if original.get('name') not in names:
            continue
        visual = gripper.find(f"visual[@name='visual{index}']")
        origin = original.find('origin')
        expected_pose = list(map(float, (origin.get('xyz')+' '+origin.get('rpy', '0 0 0')).split()))
        if visual is None or visual.find('pose').get('relative_to') is not None:
            raise ValueError('layout_camera_visual_source_mismatch')
        actual_pose = list(map(float, visual.findtext('pose').split()))
        geometry = original.find('geometry')[0]
        keys = ('size',) if geometry.tag == 'box' else ('radius', 'length')
        actual = visual.find('geometry/' + geometry.tag)
        if actual is None or len(actual_pose) != 6 or any(abs(a-b)>1e-10 for a,b in zip(actual_pose,expected_pose)):
            raise ValueError('layout_camera_visual_source_mismatch')
        for key in keys:
            expected = list(map(float, geometry.get(key).split()))
            observed = list(map(float, actual.findtext(key).split()))
            if observed != expected:
                raise ValueError('layout_camera_visual_geometry_mismatch')
        matched.append((visual, original.get('name'), expected_pose))
    if len(matched) != 3:
        raise ValueError('layout_camera_visual_reference_missing')
    frame_name = 'policy_near_camera_visual_frame'
    frame = ET.SubElement(robot, 'frame', name=frame_name, attached_to='gripper_link')
    child(frame, 'pose', ' '.join(map(str, pose)), relative_to='gripper_link')
    pivot = next(p[:3] for _, name, p in matched if name == 'owi_camera_lens')
    evidence = []
    for visual, name, original in matched:
        local = [a-b for a,b in zip(original[:3],pivot)] + original[3:]
        visual.find('pose').text = ' '.join(map(str, local))
        visual.find('pose').set('relative_to', frame_name)
        evidence.append(dict(urdfVisual=name, sdfVisual=visual.get('name'), sourcePose=original))
    return dict(urdfSha256=hashlib.sha256(raw).hexdigest(), referenceFrame=frame_name,
                method='sensor_frame_rigid_transform_about_original_lens_center', visuals=evidence)


def engine_deadline_driver(robot):
    """JointController를 제거해 엔진 내부 유한 출력 작성자 하나만 설치한다."""
    for plugin in list(robot.findall('plugin')):
        if plugin.get('name') in ('gz::sim::systems::JointController',
                                  'gz::sim::systems::JointPositionController'):
            robot.remove(plugin)
    plugin = ET.SubElement(robot, 'plugin', filename='gz-sim-python-system-loader-system',
                           name='gz::sim::systems::PythonSystemLoader')
    child(plugin, 'module_name', 'learning.gazebo_deadline_system')


def build(source, output, *, development_scene=False, engine_deadline=False, layout=None):
    if layout is not None and development_scene:
        raise ValueError('layout_cannot_mix_with_visual_development_scene')
    if layout is not None and not engine_deadline:
        raise ValueError('layout_requires_engine_deadline_startup_gate')
    if layout is not None and not isinstance(layout, dict):
        layout = json.loads(Path(layout).read_text())
    source_bytes = Path(source).read_bytes()
    tree = ET.ElementTree(ET.fromstring(source_bytes))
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
    limits = validate_layout(layout, robot) if layout is not None else None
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
    if engine_deadline:
        engine_deadline_driver(robot)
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
    if development_scene:
        visual_development_scene(world, robot)
    if layout is not None:
        apply_layout(world, robot, layout, limits, hashlib.sha256(source_bytes).hexdigest())
    output.parent.mkdir(parents=True, exist_ok=True)
    if output.exists():
        raise FileExistsError(output)
    ET.indent(tree)
    tree.write(output, encoding='unicode')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--visual-development-scene', action='store_true',
                        help='가상 표식·카메라 배치와 중력 0을 사용하는 이전 영상 정책 개발 장면')
    parser.add_argument('--layout', type=Path,
                        help='출처·미보정 표시가 있는 초기 5관절, 카메라, 물체 근사 배치 JSON')
    parser.add_argument('--engine-deadline', action='store_true',
                        help='엔진 내부 1ms 유한 출력과 실제 속도 OFF 영수증을 사용하는 실험 옵션')
    args = parser.parse_args()
    if not args.output.resolve().is_relative_to(ROOT / '.local'):
        parser.error('가상 장면은 .local 아래에 저장해야 합니다')
    build(args.source, args.output, development_scene=args.visual_development_scene,
          engine_deadline=args.engine_deadline, layout=args.layout)


if __name__ == '__main__':
    main()

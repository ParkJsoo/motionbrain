import hashlib
import importlib.util
import json
import math
from datetime import timedelta
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import xml.etree.ElementTree as ET

from learning.gazebo_action_port import JOINTS
from learning.gazebo_initial_pose_system import InitialPoseGate, LAYOUT_SCHEMA
from learning.robot_visualization import generate_models
from tools.visualization.gazebo_policy_world import build

ROOT = Path(__file__).resolve().parents[1]


def layout():
    return dict(schemaVersion=LAYOUT_SCHEMA, calibrationStatus='uncalibrated',
                calibrated=False, controlEligible=False, trainingEligible=False,
                evidence=['stored-side-photo:development-approximation'],
                initialJoints=json.loads((ROOT/'tools/visualization/display-pose.json').read_text())['joints'],
                externalCamera=dict(frame='world', pose=[.12, .65, .2, 0, .08, -math.pi/2],
                                    horizontalFov=.8),
                nearCamera=dict(frame='gripper_link', pose=[.02, 0, .111, 0, math.pi/2, 0],
                                horizontalFov=1.05, alignVisuals=True),
                object=dict(frame='world', pose=[.22, 0, .025, 0, 0, 0], size=[.015, .015, .05]))


class GazeboPolicyWorldTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        generate_models(ROOT/'ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf', self.folder)
        self.source = self.folder/'world.sdf'
        self.output = self.folder/'output'/'policy.sdf'

    def test_layout_preserves_source_robot_and_gravity_records_evidence_and_uses_gripper_frame(self):
        record = layout()
        build(self.source, self.output, engine_deadline=True, layout=record)
        tree = ET.parse(self.output)
        source = ET.parse(self.source)
        robot = tree.find("world/model[@name='MotionBrain_uncalibrated']")
        original = source.find("world/model[@name='MotionBrain_uncalibrated']")
        self.assertEqual(source.findtext('world/gravity'), tree.findtext('world/gravity'))
        self.assertEqual(original.findtext('pose'), robot.findtext('pose'))
        self.assertIsNone(tree.find("world/model[@name='policy_virtual_riser']"))
        self.assertIsNone(robot.find("link[@name='tool0']/sensor"))
        near = robot.find("link[@name='gripper_link']/sensor[@name='gripper']")
        self.assertEqual(record['nearCamera']['pose'], list(map(float, near.findtext('pose').split())))
        self.assertEqual(record['nearCamera']['horizontalFov'], float(near.findtext('camera/horizontal_fov')))
        external = tree.find("world/model[@name='policy_external_camera']/link/sensor")
        self.assertEqual(record['externalCamera']['pose'], list(map(float, external.findtext('pose').split())))
        obj = tree.find("world/model[@name='policy_pink_prism']")
        self.assertEqual(record['object']['size'], list(map(float, obj.findtext('link/visual/geometry/box/size').split())))
        plugins = robot.findall('plugin')
        self.assertFalse(any(p.get('name') in ('gz::sim::systems::JointController',
                                               'gz::sim::systems::JointPositionController') for p in plugins))
        initial = next(p for p in plugins if p.findtext('module_name') == 'learning.gazebo_deadline_system')
        payload = json.loads(initial.findtext('initial_pose_json'))
        self.assertEqual(record, payload['layout'])
        self.assertEqual(hashlib.sha256(self.source.read_bytes()).hexdigest(), payload['sourceSha256'])
        self.assertEqual(record['initialJoints'], payload['initialJoints'])
        self.assertEqual(-record['initialJoints']['gripper_joint'], payload['initialMimic']['position'])
        frame = robot.find("frame[@name='policy_near_camera_visual_frame']")
        self.assertEqual('gripper_link', frame.get('attached_to'))
        self.assertEqual(record['nearCamera']['pose'], list(map(float, frame.findtext('pose').split())))
        alignment = payload['cameraVisualAlignment']
        self.assertEqual(['owi_camera_board', 'owi_camera_white_wrap', 'owi_camera_lens'],
                         [item['urdfVisual'] for item in alignment['visuals']])
        for index in (10, 11, 12):
            self.assertEqual(frame.get('name'), robot.find(f"link[@name='gripper_link']/visual[@name='visual{index}']/pose").get('relative_to'))
        for name in JOINTS.values():
            self.assertEqual(ET.tostring(original.find(f"joint[@name='{name}']")),
                             ET.tostring(robot.find(f"joint[@name='{name}']")))

    def test_legacy_development_scene_no_longer_adds_riser_or_changes_robot_height(self):
        build(self.source, self.output, development_scene=True)
        tree = ET.parse(self.output)
        self.assertIsNone(tree.find("world/model[@name='policy_virtual_riser']"))
        self.assertIsNone(tree.find("world/model[@name='MotionBrain_uncalibrated']/pose"))

    def test_layout_requires_gated_engine_backend(self):
        with self.assertRaisesRegex(ValueError, 'requires_engine_deadline'):
            build(self.source, self.output, layout=layout())
        self.assertFalse(self.output.parent.exists())
        file = self.folder/'layout.json'
        file.write_text(json.dumps(layout()))
        build(self.source, self.output, engine_deadline=True, layout=file)
        robot = ET.parse(self.output).find("world/model[@name='MotionBrain_uncalibrated']")
        self.assertEqual(1, len(robot.findall("plugin[@name='gz::sim::systems::PythonSystemLoader']")))

    def test_changed_source_mimic_is_rejected_without_clamping(self):
        tree = ET.parse(self.source)
        tree.find("world/model/joint[@name='gripper_opposing_joint']/axis/mimic/multiplier").text = '1'
        tree.write(self.source)
        with self.assertRaisesRegex(ValueError, 'opposing_mimic_unsupported'):
            build(self.source, self.output, engine_deadline=True, layout=layout())
        self.assertFalse(self.output.parent.exists())

    def test_invalid_layout_rejected_before_creating_output_directory(self):
        changes = [lambda p: p.update(calibrated=True), lambda p: p.update(controlEligible=0),
                   lambda p: p.update(trainingEligible=True), lambda p: p.update(evidence=[]),
                   lambda p: p['initialJoints'].pop('gripper_joint'),
                   lambda p: p['initialJoints'].update(wrist_pitch_joint=2),
                   lambda p: p['initialJoints'].update(base_yaw_joint=float('nan')),
                   lambda p: p['nearCamera'].update(frame='tool0'),
                   lambda p: p['externalCamera'].update(horizontalFov=math.pi),
                   lambda p: p['externalCamera'].update(pose=[0]*5),
                   lambda p: p['object'].update(size=[0, .1, .1])]
        for change in changes:
            with self.subTest(change=change):
                record = layout()
                change(record)
                with self.assertRaises(ValueError):
                    build(self.source, self.output, engine_deadline=True, layout=record)
                self.assertFalse(self.output.parent.exists())
        with self.assertRaisesRegex(ValueError, 'cannot_mix'):
            build(self.source, self.output, engine_deadline=True, layout=layout(), development_scene=True)
        self.assertFalse(self.output.parent.exists())

    def test_initialization_gate_latches_partial_failure_and_missing_or_wrong_readback(self):
        build(self.source, self.output, engine_deadline=True, layout=layout())
        plugin = next(p for p in ET.parse(self.output).findall('world/model/plugin')
                      if p.findtext('module_name') == 'learning.gazebo_deadline_system')
        payload = json.loads(plugin.findtext('initial_pose_json'))
        actual = {m: payload['initialJoints'][name] for m, name in JOINTS.items()}
        calls = []
        joints = {m: SimpleNamespace(reset_position=lambda ecm, pos, m=m: calls.append((m,pos))) for m in JOINTS}
        opposing = SimpleNamespace(reset_position=lambda ecm, pos: calls.append(('opposing',pos)))
        opposing_position = payload['initialMimic']['position']
        gate = InitialPoseGate(payload)
        gate.apply(joints, None, opposing)
        self.assertEqual(6, len(calls))
        self.assertEqual('applied', gate.state)
        self.assertTrue(gate.observe(actual, 1_000_000, opposing_position))
        self.assertEqual('verified', gate.state)
        with self.assertRaisesRegex(ValueError, 'already_applied'):
            gate.apply(joints, None, opposing)
        gate.invalidate_reset()
        self.assertFalse(gate.observe(actual, 2_000_000, opposing_position))
        gate = InitialPoseGate(payload)
        gate.apply(joints, None, opposing)
        self.assertFalse(gate.observe(actual, 1_000_000, 0.))
        for bad in [{**actual, 3: None}, {**actual, 4: actual[4]+.001}, {**actual, 5: float('nan')}]:
            gate = InitialPoseGate(payload)
            gate.apply(joints, None, opposing)
            self.assertFalse(gate.observe(bad, 1_000_000, opposing_position))
            self.assertFalse(gate.observe(actual, 2_000_000, opposing_position))
        def fail(ecm, pos): raise RuntimeError('reset_failed')
        joints[3].reset_position = fail
        gate = InitialPoseGate(payload)
        with self.assertRaisesRegex(ValueError, 'reset_failed'):
            gate.apply(joints, None, opposing)
        self.assertEqual(2, len(gate.applied))
        self.assertFalse(gate.observe(actual, 1_000_000, opposing_position))

    def test_real_deadline_callback_gates_start_on_reset_and_actual_pose(self):
        build(self.source, self.output, engine_deadline=True, layout=layout())
        plugin = next(p for p in ET.parse(self.output).findall('world/model/plugin')
                      if p.findtext('module_name') == 'learning.gazebo_deadline_system')
        xml = ET.tostring(plugin, encoding='unicode')
        for failure in (None, 'partial_reset', 'opposing_reset', 'readback'):
            with self.subTest(failure=failure), tempfile.TemporaryDirectory() as logs:
                class Joint:
                    def __init__(self, name): self.name, self.q, self.v = name, 0., 0.
                    def valid(self, ecm): return True
                    def enable_position_check(self, ecm): pass
                    def enable_velocity_check(self, ecm): pass
                    def reset_position(self, ecm, q):
                        if failure == 'partial_reset' and self.name == JOINTS[3]:
                            raise RuntimeError('sdk_reset_failed')
                        if failure == 'opposing_reset' and self.name == 'gripper_opposing_joint':
                            raise RuntimeError('sdk_opposing_reset_failed')
                        if failure != 'readback': self.q = q[0]
                    def position(self, ecm): return [self.q]
                    def velocity(self, ecm): return [self.v]
                    def set_velocity(self, ecm, v): self.v = v[0]
                sdk = {name: MagicMock() for name in ('gz', 'gz.sim8', 'gz.transport13',
                                                       'gz.msgs10', 'gz.msgs10.stringmsg_pb2')}
                sdk['gz.sim8'].Joint = Joint
                sdk['gz.sim8'].Model = lambda entity: SimpleNamespace(joint_by_name=lambda ecm, name: name)
                sdk['gz.msgs10.stringmsg_pb2'].StringMsg = lambda **kw: SimpleNamespace(**kw)
                with patch.dict(sys.modules, sdk), patch.dict('os.environ', {'MOTIONBRAIN_GAZEBO_SERVER_LOGS': logs}):
                    spec = importlib.util.spec_from_file_location('test_layout_deadline', ROOT/'learning/gazebo_deadline_system.py')
                    module = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(module)
                    system = module.DeadlineSystem()
                    system.configure(1, SimpleNamespace(to_string=lambda prefix: xml), None, None)
                    self.addCleanup(system.trace.close)
                    def request(cid):
                        command = dict(bootId=system.driver.epoch, commandId=cid, kind='pulse', motor=3,
                                       pwm=95, durationMs=550, targetDegrees=0, percent=0)
                        return dict(epoch=system.driver.epoch, owner='a'*32, request=command,
                                    issuedAtNs=0, validUntilNs=50_000_000)
                    system.queue = [dict(token='b'*32, op='start', payload=request('before'))]
                    info = SimpleNamespace(paused=False, sim_time=timedelta(milliseconds=1), dt=timedelta(milliseconds=1))
                    system.pre_update(info, None)
                    self.assertFalse(system.responses['b'*32]['ok'])
                    self.assertTrue(all(j.v == 0 for j in system.joints.values()))
                    system.post_update(info, None)
                    self.assertEqual(failure is None, system.driver.ready)
                    system.queue = [dict(token='c'*32, op='start', payload=request('after'))]
                    info.sim_time = timedelta(milliseconds=2)
                    system.pre_update(info, None)
                    self.assertEqual(failure is None, system.responses['c'*32]['ok'])
                    if failure is not None:
                        self.assertTrue(system.driver.failed)
                        self.assertTrue(all(j.v == 0 for j in system.joints.values()))
                    system.reset(info, None)
                    self.assertFalse(system.driver.ready)
                    self.assertTrue(system.driver.failed)
                    self.assertTrue(all(j.v == 0 for j in system.joints.values()))


if __name__ == '__main__':
    unittest.main()

import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from learning.gazebo_contact import add_contact_model, ContactMetrics, object_bottom, score_contact_trace, OBJECT, ROBOT
from learning.robot_visualization import generate_models
from tools.visualization.gazebo_policy_world import build

ROOT = Path(__file__).resolve().parents[1]


class GazeboContactTest(unittest.TestCase):
    def test_models_have_dynamic_object_jaw_sensors_and_explicit_uncalibrated_status(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            generate_models(ROOT/'ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf', folder)
            build(folder/'world.sdf', folder/'policy.sdf')
            original = ET.parse(folder/'policy.sdf')
            updated, manifest = add_contact_model(original)
            self.assertIsNone(original.find('.//collision[@name="object_contact"]'))
            self.assertEqual('uncalibrated', manifest['calibrationStatus'])
            self.assertFalse(manifest['controlEligible'])
            self.assertEqual(17, manifest['robotCollisions'])
            self.assertEqual(5, len(manifest['contactTopics']))
            self.assertEqual([0., 0., -9.81], manifest['gravityMetersPerSecondSquared'])
            self.assertEqual(original.findtext('world/gravity'), updated.findtext('world/gravity'))
            self.assertEqual('/motionbrain/contact/object', updated.findtext("world/model[@name='policy_pink_prism']/link/sensor/contact/topic"))
            obj = updated.find("world/model[@name='policy_pink_prism']")
            self.assertEqual('false', obj.findtext('static'))
            self.assertAlmostEqual(.02, float(obj.findtext('link/inertial/mass')))
            with self.assertRaisesRegex(ValueError, 'already_present'):
                add_contact_model(updated)
            with self.assertRaises(ValueError):
                add_contact_model(original, friction=float('nan'))

    def test_contact_world_requires_finite_downward_gravity(self):
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            generate_models(ROOT/'ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf', folder)
            build(folder/'world.sdf', folder/'development.sdf', development_scene=True)
            original = ET.parse(folder/'development.sdf')
            for gravity in ['0 0 0', '0 0 9.8', '.1 0 -9.8', '0 .1 -9.8',
                            '0 0 nan', '0 0 -inf', '0 -9.8', '0 0 -9.8 1', '', 'invalid']:
                with self.subTest(gravity=gravity):
                    original.find('world/gravity').text = gravity
                    with self.assertRaisesRegex(ValueError, 'requires_downward_gravity'):
                        add_contact_model(original)
            original.find('world/gravity').text = '0 0 -9.8'
            updated, manifest = add_contact_model(original)
            self.assertEqual('0 0 -9.8', updated.findtext('world/gravity'))
            self.assertEqual([0., 0., -9.8], manifest['gravityMetersPerSecondSquared'])
            original.find('world').remove(original.find('world/gravity'))
            with self.assertRaisesRegex(ValueError, 'requires_downward_gravity'):
                add_contact_model(original)

    def test_bottom_accounts_for_tilt(self):
        self.assertAlmostEqual(.065, object_bottom([0, 0, .1], [0, 0, 0, 1], [.02, .02, .07]))
        self.assertAlmostEqual(.09, object_bottom([0, 0, .1], [0, math.sqrt(.5), 0, math.sqrt(.5)], [.02, .02, .07]))
        with self.assertRaises(ValueError):
            object_bottom([0, 0, 0], [0, 0, 0, 0], [.02, .02, .07])

    def test_hold_requires_bilateral_contact_clear_table_and_contiguous_time(self):
        metric = ContactMetrics(baseline_bottom=0)
        for i in range(31):
            metric.add(at=i/10, bottom=.02, left_object=True, right_object=True, table_object=False)
        self.assertTrue(metric.result()['sampledHoldSatisfied'])
        gap = ContactMetrics(baseline_bottom=0)
        for at in [0., .1, 3., 3.1]:
            gap.add(at=at, bottom=.02, left_object=True, right_object=True, table_object=False)
        self.assertFalse(gap.result()['sampledHoldSatisfied'])
        self.assertAlmostEqual(.1, gap.result()['longestObservedHoldSeconds'])
        for kwargs in [dict(right_object=False, table_object=False), dict(right_object=True, table_object=True)]:
            missing = ContactMetrics(baseline_bottom=0)
            for i in range(41):
                missing.add(at=i/10, bottom=.02, left_object=True, **kwargs)
            self.assertFalse(missing.result()['sampledHoldSatisfied'])
        with self.assertRaisesRegex(ValueError, 'time_not_increasing'):
            metric.add(at=3., bottom=.02, left_object=True, right_object=True, table_object=False)

    def test_trace_requires_equal_source_time_and_never_bridges_missing_contact(self):
        obj = f'{OBJECT}::object::object_contact'
        pairs = [[obj, f'{ROBOT}::{link}::contact_visual_2'] for link in ('gripper_jaw_link', 'gripper_opposing_jaw_link')]
        poses = [dict(at=i/10, position=[0, 0, .1], rotation=[0, 0, 0, 1]) for i in range(41)]
        contacts = [dict(at=p['at'], pairs=pairs) for p in poses]
        self.assertTrue(score_contact_trace(poses, contacts, object_size=[.02, .02, .07])['sampledHoldSatisfied'])
        contacts.pop(20)
        result = score_contact_trace(poses, contacts, object_size=[.02, .02, .07])
        self.assertFalse(result['sampledHoldSatisfied'])
        self.assertEqual(1, result['unmatchedContactPoseSamples'])
        empty = [dict(at=p['at'], pairs=[]) for p in poses]
        result = score_contact_trace(poses, empty, object_size=[.02, .02, .07])
        self.assertEqual(len(poses), result['samples'])
        self.assertEqual(0, result['unmatchedContactPoseSamples'])
        self.assertFalse(result['sampledHoldSatisfied'])
        with self.assertRaisesRegex(ValueError, 'duplicate_contact_timestamp'):
            score_contact_trace(poses, contacts + [contacts[-1]], object_size=[.02, .02, .07])
        contacts[0]['pairs'] = [['foreign', 'ground::ground::collision_ground']]
        with self.assertRaisesRegex(ValueError, 'not_bound_to_object'):
            score_contact_trace(poses, contacts, object_size=[.02, .02, .07])


if __name__ == '__main__':
    unittest.main()

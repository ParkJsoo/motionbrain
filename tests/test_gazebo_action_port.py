"""Gazebo 포트의 재전송·종료 불명확·영상 시각 계약 회귀 검증."""
import tempfile
import threading
from io import StringIO
from pathlib import Path
import unittest
from unittest.mock import patch

from PIL import Image

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.dual_view_policy import VisualControl
from learning.gazebo_action_port import GazeboActionPort, GazeboPolicyObserver, JOINTS, standard_motor_coefficients
from learning.gazebo_transport import GazeboWorld, velocity_confirmed
from learning.supervised_transport import JOINTS as SEMANTIC_JOINTS
from tools.run_gazebo_policy import main, policy_run


class SteppedWorld:
    def __init__(self):
        self.now = 1.
        self.on_step = None
        self.speeds = {joint: 0. for joint in JOINTS.values()}
        self.angles = self.speeds.copy()

    def monotonic(self):
        return self.now

    def velocity(self, joint, value):
        self.speeds[joint] = value

    def positions(self):
        return self.angles.copy()

    def step(self, seconds):
        for joint, speed in self.speeds.items():
            self.angles[joint] += speed * seconds
        self.now = round(self.now + seconds, 9)
        if self.on_step:
            self.on_step()


class ImagePolicy:
    def predict(self, side, near, **kwargs):
        return dict(action='elbow/down', reason='test_image_vote', features={})


class GazeboMotorDirectionTest(unittest.TestCase):
    def test_standard_coefficients_separate_semantic_direction_from_speed_magnitude(self):
        self.assertEqual({1: .001, 2: .001, 3: -.001, 4: .001, 5: .001}, standard_motor_coefficients())
        self.assertEqual({1: .002, 2: .002, 3: -.002, 4: .002, 5: .002}, standard_motor_coefficients(.002))
        for invalid in (0, -.001, float('nan'), float('inf'), True, '.001'):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, 'positive_finite'):
                standard_motor_coefficients(invalid)

    def test_invalid_cli_magnitude_is_rejected_before_world_or_output_creation(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'never-created'
            for invalid in ('0', '-.001', 'nan', 'inf'):
                with self.subTest(invalid=invalid), \
                        patch('sys.argv', ['run_gazebo_policy.py', '--output', str(output), '--coefficient='+invalid]), \
                        patch('sys.stderr', new=StringIO()), patch('tools.run_gazebo_policy.GazeboWorld') as world:
                    with self.assertRaises(SystemExit) as raised:
                        main()
                    self.assertEqual(2, raised.exception.code)
                    world.assert_not_called()
                    self.assertFalse(output.exists())

    def test_semantic_pitch_up_down_moves_standard_joint_in_expected_direction(self):
        for joint in ('wrist', 'elbow'):
            motor, signs = SEMANTIC_JOINTS[joint]
            for direction, expected_sign in [('up', 1), ('down', -1)]:
                with self.subTest(joint=joint, direction=direction):
                    world = SteppedWorld()
                    port = GazeboActionPort(world, radians_per_pwm_second=standard_motor_coefficients())
                    request = dict(bootId=port.boot, commandId=joint+'-'+direction,
                                   kind='pulse', motor=motor, pwm=95*signs[direction],
                                   durationMs=200, targetDegrees=0, percent=0)
                    port.submit(request)
                    self.assertAlmostEqual(expected_sign*.095, world.speeds[JOINTS[motor]])
                    port.sleep(.1)
                    self.assertAlmostEqual(expected_sign*.0095, world.positions()[JOINTS[motor]])
                    port.sleep(.1)
                    self.assertEqual('completed', port.lookup(request)['state'])
                    self.assertEqual(0, world.speeds[JOINTS[motor]])


class PostOffCameraWorld(SteppedWorld):
    """Render source frames independently of their later arrival at the receiver."""
    def __init__(self, *, delayed=None, invalid_first=None):
        super().__init__()
        self.condition = threading.Condition()
        self.timeout = 1.
        self.frames = {}
        self.off = False
        self.post_off_steps = 0
        self.delayed, self.invalid_first = delayed, invalid_first
        self.renderer = None

    def publish_pair(self, sources):
        with self.condition:
            self.frames = {
                name: dict(id=f'{name}:{at}', sourceAt=at, availableAt=self.now,
                           image=Image.new('RGB', (32, 24)))
                for name, at in zip(('external', 'gripper'), sources)}
            self.condition.notify_all()

    def step(self, seconds):
        super().step(seconds)
        sources = (self.now-.02, self.now-.01)
        if self.off:
            self.post_off_steps += 1
            if self.post_off_steps == 1 and self.delayed:
                self.publish_pair(self.delayed)
                self.renderer = threading.Timer(.03, self.publish_pair, args=(sources,))
                self.renderer.start()
                return
            if self.post_off_steps == 1 and self.invalid_first:
                sources = self.invalid_first
        self.publish_pair(sources)

    pair = GazeboWorld.pair


class GazeboPostOffObservationTest(unittest.TestCase):
    def run_policy(self, world, output, *, age=.5, skew=.2):
        command = dict(kind='pulse', motor=3, pwm=95, durationMs=200, targetDegrees=0, percent=0)
        plan = dict(profiles={'elbow/down': dict(command=command)}, maxAge=age, maxSkew=skew)

        def finish_action(control, catalog, executor, boot, off_pose, max_actions, record, **kwargs):
            world.now = 2.
            world.off = True
            record(dict(actionLabel='elbow/down', executionState='known_terminal'))
            return 'action_budget'

        with patch('tools.run_gazebo_policy.load_policy', return_value=ImagePolicy()), \
                patch('tools.run_gazebo_policy.run_actions', side_effect=finish_action):
            try:
                return policy_run(world, plan, output, {motor: .001 for motor in JOINTS}, 2, 1)
            finally:
                if world.renderer:
                    world.renderer.join()

    def test_delayed_pre_off_frame_from_either_camera_is_not_one_of_two_post_off_pairs(self):
        for delayed in [(1.8, 2.02), (2.02, 1.9)]:
            with self.subTest(delayed=delayed), tempfile.TemporaryDirectory() as directory:
                world = PostOffCameraWorld(delayed=delayed)
                result = self.run_policy(world, Path(directory))
                self.assertEqual(4, len(result['decisions']))
                self.assertEqual(2, world.post_off_steps)
                for vote in result['decisions'][-2:]:
                    self.assertGreater(vote['extClock']['sourceEarliest'], 2.)
                    self.assertGreater(vote['nearClock']['sourceEarliest'], 2.)

    def test_invalid_first_post_off_pair_fails_before_a_second_pair_can_hide_it(self):
        for sources, age, skew in [((2.01, 2.02), .05, .2), ((2.01, 2.08), .5, .02)]:
            with self.subTest(sources=sources), tempfile.TemporaryDirectory() as directory:
                world = PostOffCameraWorld(invalid_first=sources)
                with self.assertRaisesRegex(ValueError, 'post_off_observation_invalid'):
                    self.run_policy(world, Path(directory), age=age, skew=skew)
                self.assertEqual(1, world.post_off_steps)
                self.assertEqual(3, len((Path(directory)/'decisions.jsonl').read_text().splitlines()))
                self.assertEqual(1, len((Path(directory)/'actions.jsonl').read_text().splitlines()))


class GazeboActionPortTest(unittest.TestCase):
    def test_nonzero_solver_tolerance_keeps_off_threshold_strict(self):
        self.assertTrue(velocity_confirmed(-.12, -.1199534609913826))
        self.assertTrue(velocity_confirmed(-.12, -.1199001))
        self.assertFalse(velocity_confirmed(-.12, -.1198999))
        self.assertTrue(velocity_confirmed(0., .00000999))
        self.assertFalse(velocity_confirmed(0., .00001001))
        self.assertFalse(velocity_confirmed(-.12, float('nan')))
        self.assertFalse(velocity_confirmed(1e-6, 0.))
        self.assertFalse(velocity_confirmed(-1e-6, 1e-6))
        self.assertTrue(velocity_confirmed(1e-6, 1.005e-6))
        self.assertFalse(velocity_confirmed(1e-6, 1.011e-6))

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.world = SteppedWorld()
        self.port = GazeboActionPort(self.world, radians_per_pwm_second={motor: .001 for motor in JOINTS})
        limits = ActionLimits(motor=3, max_duration_ms=200, max_pwm=95, max_percent=0,
                              min_degrees=0, max_degrees=0)
        self.executor = BoundedActionExecutor(Path(directory.name)/'actions.sqlite', self.port, limits,
                                              clock=self.port, poll_interval=.05)
        self.addCleanup(self.executor.close)
        self.request = dict(bootId=self.port.boot, commandId='sim-one', kind='pulse', motor=3,
                            pwm=95, durationMs=200, targetDegrees=0, percent=0)

    def execute(self, **kwargs):
        self.executor.propose(self.request)
        return self.executor.confirm(self.request['commandId'], confirmed_request=self.request,
                                     dispatch_guard=lambda _: None, **kwargs)

    def test_real_executor_records_one_finite_output_and_duplicate_confirmation_is_inert(self):
        result = self.execute()
        self.assertEqual('known_terminal', result['executionState'])
        self.assertEqual('completed', result['action']['record']['state'])
        self.assertAlmostEqual(.019, self.world.positions()[JOINTS[3]])
        self.assertEqual(0, self.world.speeds[JOINTS[3]])
        again = self.executor.confirm(self.request['commandId'], confirmed_request=self.request,
                                      dispatch_guard=lambda _: None)
        self.assertTrue(again['replayed'])
        self.assertEqual(1, self.port.submit_count)

    def test_visual_cancel_is_one_targeted_stop(self):
        result = self.execute(motion_feedback=lambda request, start: 'cancel')
        self.assertTrue(result['cancelConfirmed'])
        self.assertEqual('cancelled', result['action']['record']['state'])
        self.assertEqual(1, self.port.cancel_count)
        self.assertEqual(0, self.world.speeds[JOINTS[3]])

    def test_lost_terminal_stays_unknown_and_blocks_next_action(self):
        self.port.hide_terminal = True
        result = self.execute()
        self.assertEqual('outcome_unknown', result['executionState'])
        self.assertEqual(0, self.world.speeds[JOINTS[3]])
        second = {**self.request, 'commandId': 'sim-two'}
        self.executor.propose(second)
        result = self.executor.confirm('sim-two', confirmed_request=second, dispatch_guard=lambda _: None)
        self.assertEqual('not_sent', result['executionState'])
        self.assertEqual(1, self.port.submit_count)

    def test_foreign_epoch_is_rejected_before_output(self):
        request = {**self.request, 'bootId': 'f'*32}
        with self.assertRaisesRegex(ValueError, 'epoch'):
            self.port.preflight(request)
        self.assertEqual([], self.port.entries)

    def test_shoulder_target_uses_declared_motor_axis_sign(self):
        coefficients = {motor: .001 for motor in JOINTS}
        coefficients[4] = -.001
        port = GazeboActionPort(self.world, radians_per_pwm_second=coefficients)
        request = dict(bootId=port.boot, commandId='shoulder-axis', kind='shoulder', motor=4,
                       pwm=0, durationMs=1000, targetDegrees=185., percent=75)
        port.submit(request)
        self.assertLess(port.entries[0]['pwm'], 0)
        port.sleep(.5)
        record = port.lookup(request)
        self.assertEqual('completed', record['state'])
        self.assertTrue(record['targetReached'])
        self.assertEqual(0, self.world.speeds[JOINTS[4]])

    @staticmethod
    def frames(at):
        image = Image.new('RGB', (32, 24))
        return [dict(id=f'{name}:{at}', sourceAt=at, availableAt=at+.01, image=image)
                for name in ('external', 'gripper')]

    def test_source_delay_drop_duplicate_and_reorder_never_admit(self):
        observer = GazeboPolicyObserver(ImagePolicy(), max_age=.5, max_skew=.2)
        candidates = dict(after=.5, labels=['elbow/down'])
        vote = observer.observe(*self.frames(1.), now=1.02, candidates=candidates)
        vote = observer.observe(*self.frames(1.1), now=1.12, candidates=candidates)
        control = VisualControl(lambda: vote, .5, .2, clock=lambda: 1.12)
        self.assertIsNotNone(control.admission(vote, .5, candidate_boundary=.5))
        for at in (1.1, 1.05):
            with self.assertRaisesRegex(ValueError, 'duplicate_or_reordered'):
                observer.observe(*self.frames(at), now=1.2, candidates=candidates)
        vote = observer.observe(*self.frames(1.2), now=2., candidates=candidates)
        self.assertEqual('hold', vote['action'])
        self.assertEqual('elbow/down', vote['modelAction'])
        control = VisualControl(lambda: vote, .5, .2, clock=lambda: 3.)
        self.assertEqual('hold', control.decision(.5))
        self.assertIsNone(control.admission(vote, .5, candidate_boundary=.5))


if __name__ == '__main__':
    unittest.main()

"""Gazebo 포트의 재전송·종료 불명확·영상 시각 계약 회귀 검증."""
import tempfile
from pathlib import Path
import unittest

from PIL import Image

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.dual_view_policy import VisualControl
from learning.gazebo_action_port import GazeboActionPort, GazeboPolicyObserver, JOINTS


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


class GazeboActionPortTest(unittest.TestCase):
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

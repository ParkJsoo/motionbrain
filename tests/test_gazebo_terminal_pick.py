"""엔진 없이 실제 정책·관측·실행 경로의 명시적 닫기→들기 연결을 검증한다."""
import copy
import hashlib
from io import StringIO
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from learning.gazebo_action_port import GazeboActionPort, GazeboPolicyObserver, JOINTS, standard_motor_coefficients
from learning.gazebo_transport import GazeboWorld
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.relative_response_policy import RelativeResponsePolicy
from learning.wide_pick import WidePickDevelopment, WIDE_SIDE_VIEW
from tests.test_gazebo_action_port import SteppedWorld
from tests.test_relative_response_policy import artifact, features
from tools.run_gazebo_policy import main, policy_run, prepare_policy_plan


class TerminalCameraWorld(SteppedWorld):
    def __init__(self, *, readback_ms=0, camera_fault=None):
        super().__init__()
        self.readback_ms, self.camera_fault = readback_ms, camera_fault
        self.close_off = None
        self.writes = []
        self.frames = {}
        self.condition = threading.Condition()
        self.timeout = .02

    def velocity(self, joint, value):
        self.writes.append((joint, value, self.now))
        super().velocity(joint, value)
        self.now = round(self.now + self.readback_ms / 1000, 9)
        if joint == JOINTS[1] and value == 0:
            self.close_off = self.now

    def step(self, seconds):
        super().step(seconds)
        at = self.now - .001
        sources = [at, at]
        if self.close_off is not None:
            if self.camera_fault == 'pre_off_near':
                sources[1] = self.close_off - .001
            elif self.camera_fault == 'skew':
                sources[0] -= .02
        with self.condition:
            self.frames = {name: dict(id=f'{name}:{source}', sourceAt=source, availableAt=self.now,
                                     image=Image.new('RGB', (32, 24)))
                           for name, source in zip(('external', 'gripper'), sources)}
            self.condition.notify_all()

    def pair(self, *, after):
        frames = GazeboWorld.pair(self, after=after)
        if self.close_off is not None and self.camera_fault == 'stale':
            # The source frame is new, but delayed processing makes it expire.
            self.now = round(self.now + .2, 9)
        return frames

    def features(self):
        f = dict(features(sx=6, sy=32, ny=18), distalDepth=[55, 55, 55], sideBox=[0, 0, 60, 180])
        if self.close_off is not None:
            f.update(sx=0, sy=54, ny=6, gap=60, leftMargin=0, rightMargin=0)
        return f


class ApproachCameraWorld(TerminalCameraWorld):
    """정지한 뒤에만 다음 단계의 관측으로 바꾸고 지정한 축에서 한 번만 판독을 실패시킨다."""
    def __init__(self, *, unreadable=None):
        super().__init__()
        self.unreadable = unreadable
        self.approached = False

    def velocity(self, joint, value):
        super().velocity(joint, value)
        if joint == JOINTS[3] and value == 0:
            self.approached = True

    def features(self):
        if self.unreadable and self.speeds[JOINTS[self.unreadable]]:
            self.unreadable = None
            raise ValueError('missing_landmarks')
        return super().features() if self.approached else features()


class GazeboTerminalPickTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        close = dict(kind='pulse', motor=1, pwm=-95, durationMs=200, targetDegrees=0, percent=0)
        lift = dict(kind='shoulder', motor=4, pwm=0, durationMs=1000, targetDegrees=181, percent=100)
        self.plan = dict(terminalPickVerification=True, maxActions=2,
                         profiles={'gripper/close': dict(command=close), 'shoulder/up': dict(command=lift)},
                         external=dict(viewConfigurationId=LEGACY_SIDE_VIEW), maxAge=.5, maxSkew=.2)
        model = artifact()
        for label, profile in self.plan['profiles'].items():
            model['responses'][label]['command'] = profile['command']
        self.approach = dict(kind='pulse', motor=2, pwm=-95, durationMs=200, targetDegrees=0, percent=0)
        model['responses']['wrist/down']['command'] = self.approach
        model_path = self.root/'model.json'
        raw = json.dumps(model).encode()
        model_path.write_bytes(raw)
        self.plan['responsePolicy'] = dict(artifact=str(model_path), sha256=hashlib.sha256(raw).hexdigest())

    def run_policy(self, world, *, plan=None, port_fault=None, wrong_close_id=False):
        output = self.root/'run'
        output.mkdir()
        ports = []

        def make_port(*args, **kwargs):
            port = GazeboActionPort(*args, **kwargs)
            ports.append(port)
            if port_fault == 'missing_terminal':
                port.hide_terminal = True
            if port_fault == 'off_unverified':
                original = port.lookup

                def lookup(request):
                    record = original(request)
                    if record['state'] != 'running':
                        record['outputOff'] = False
                    return record

                port.lookup = lookup
            return port

        original_observe = GazeboPolicyObserver.observe

        def observe(observer, *args, **kwargs):
            vote = original_observe(observer, *args, **kwargs)
            if wrong_close_id and vote.get('closeCommandId'):
                vote['closeCommandId'] = 'different-close-command'
            return vote

        with patch.object(RelativeResponsePolicy, 'observe', side_effect=lambda side, near: world.features()), \
                patch('tools.run_gazebo_policy.GazeboActionPort', side_effect=make_port), \
                patch.object(GazeboPolicyObserver, 'observe', new=observe):
            plan = plan or self.plan
            result = policy_run(world, plan, output, standard_motor_coefficients(), 2, plan['maxActions'])
        return result, ports[0]

    def ordinary_plan(self):
        plan = copy.deepcopy(self.plan)
        plan.update(terminalPickVerification=False, maxActions=4)
        elbow = dict(self.approach, motor=3, pwm=95, durationMs=550)
        plan['profiles']['elbow/down'] = dict(command=elbow)
        path = Path(plan['responsePolicy']['artifact'])
        model = json.loads(path.read_bytes())
        model['responses']['elbow/down'].update(command=elbow, delta=[0, 50, 0, 14, 0], progressChannels=[1, 3])
        raw = json.dumps(model).encode()
        path.write_bytes(raw)
        plan['responsePolicy']['sha256'] = hashlib.sha256(raw).hexdigest()
        return plan

    def test_ordinary_approach_uses_bound_close_and_stops_after_one_lift(self):
        for wrong, outcome, expected in (
            (False, 'observe_after_lift', [3, 1, 4]),
            (True, 'terminal_pick_context_mismatch', [3, 1]),
        ):
            with self.subTest(wrong=wrong):
                result, port = self.run_policy(ApproachCameraWorld(), plan=self.ordinary_plan(), wrong_close_id=wrong)
                (self.root/'run').rename(self.root/outcome)
                self.assertEqual(outcome, result['outcome'])
                self.assertEqual(expected, [a['action']['request']['motor'] for a in result['actions']])
                self.assertEqual(len(expected), port.submit_count)
                self.assertFalse(result['completedAutonomousPick'])
                decisions = {v['frameId']: v for v in result['decisions']}
                for before, after in zip(result['actions'], result['actions'][1:]):
                    off = before['action']['outputOffHostBounds']['latest']
                    self.assertEqual(2, len(after['admissionPairs']))
                    for side, near in after['admissionPairs']:
                        vote = decisions[side]
                        self.assertEqual(near, vote['nearFrameId'])
                        self.assertGreaterEqual(vote['candidateVerifiedOffAt'], off)
                        for key in ('extClock', 'nearClock'):
                            self.assertGreater(vote[key]['sourceEarliest'], off)

    def test_completed_record_does_not_override_absent_reversed_or_excess_drive(self):
        original = GazeboActionPort.outputs
        for motor, pwm, count in ((3, 0, 1), (3, -95, 1), (3, 255, 1), (1, 0, 2), (4, 0, 3), (4, -95, 3)):
            def changed(port):
                log = original(port)
                for entry in log['entries']:
                    if entry['motor'] == motor and entry['pwm']:
                        entry['pwm'] = pwm
                return log

            with self.subTest(motor=motor, pwm=pwm), patch.object(GazeboActionPort, 'outputs', changed):
                result, port = self.run_policy(ApproachCameraWorld(), plan=self.ordinary_plan())
                (self.root/'run').rename(self.root/f'motor-{motor}-{pwm}')
                self.assertEqual('terminal_pick_close_unverified' if motor == 1 else 'action_output_unverified',
                                 result['outcome'])
                self.assertEqual(count, port.submit_count)
                self.assertEqual('completed', result['actions'][-1]['action']['record']['state'])
                self.assertEqual('unverified_action_drive', result['actions'][-1]['transitionOutputError'])

    def test_zero_shoulder_output_does_not_complete_terminal_lift(self):
        original = GazeboActionPort.outputs
        def changed(port):
            log = original(port)
            for e in log['entries']:
                if e['motor'] == 4:
                    e['pwm'] = 0
            return log
        with patch.object(GazeboActionPort, 'outputs', changed):
            result, port = self.run_policy(TerminalCameraWorld())
        self.assertEqual(2, port.submit_count)
        self.assertEqual('action_output_unverified', result['outcome'])

    def test_confirmed_cancel_after_deadline_does_not_enter_close(self):
        world = ApproachCameraWorld()
        original_cancel = GazeboActionPort.cancel
        def delayed(port, request):
            # Simulate a delayed callback without the normal deadline tick.
            world.now += 1.
            return original_cancel(port, request)
        world.features = lambda: (features(sy=-40, ny=12) if world.speeds[JOINTS[3]]
                                  else ApproachCameraWorld.features(world))
        with patch.object(GazeboActionPort, 'cancel', delayed):
            result, port = self.run_policy(world, plan=self.ordinary_plan())
        self.assertEqual('action_output_unverified', result['outcome'])
        self.assertEqual(1, port.submit_count)
        action, = result['actions']
        self.assertTrue(action['cancelConfirmed'])
        self.assertGreater(action['action']['record']['overrunMs'], 0)
        self.assertEqual('action_cutoff_late', action['transitionOutputError'])

    def test_single_camera_failure_ends_ordinary_episode_without_retry_or_later_stage(self):
        for motor, outcome, count in ((3, 'action_cancelled', 1), (1, 'terminal_pick_close_unverified', 2),
                                     (4, 'lift_cancelled', 3)):
            with self.subTest(motor=motor):
                world = ApproachCameraWorld(unreadable=motor)
                result, port = self.run_policy(world, plan=self.ordinary_plan())
                (self.root/'run').rename(self.root/outcome)
                self.assertEqual(outcome, result['outcome'])
                self.assertEqual(count, port.submit_count)
                last = result['actions'][-1]
                self.assertEqual(motor, last['action']['request']['motor'])
                self.assertTrue(last['cancelConfirmed'])
                self.assertEqual('two_view_landmarks_unavailable', last['motionFeedback'][-1]['modelReason'])
                self.assertEqual(0, world.speeds[JOINTS[motor]])

    def test_cancelled_approach_is_not_submitted_under_a_new_id(self):
        world = TerminalCameraWorld()
        plan = self.ordinary_plan()
        world.features = lambda: features(sy=-40, ny=12) if world.speeds[JOINTS[3]] else features()
        result, port = self.run_policy(world, plan=plan)
        self.assertEqual('cancelled_action_reselected', result['outcome'])
        self.assertTrue(result['actions'][0]['cancelConfirmed'])
        self.assertEqual('elbow/down', result['decisions'][-1]['action'])
        self.assertEqual(1, port.submit_count)

    def test_development_pick_preserves_the_registered_elbow_lift(self):
        plan = self.ordinary_plan()
        plan['developmentPick'] = 'pink-prism-pick-and-lift-v1'
        del plan['profiles']['shoulder/up']
        plan['profiles']['elbow/up'] = dict(command=dict(self.approach, motor=3))
        plan.update(external=dict(viewConfigurationId=WIDE_SIDE_VIEW),
                    scene=dict(physicalView=WIDE_SIDE_VIEW, object='pink-prism'))
        world = TerminalCameraWorld()
        proposal = Mock(labels=['gripper/close', 'elbow/down', 'shoulder/down', 'elbow/up'])
        proposal.predict.side_effect = lambda *_: dict(
            action='elbow/up' if world.close_off is not None else 'gripper/close')
        policy = WidePickDevelopment(proposal, plan)
        near = dict(state=[0, 0, 49], nearClosingVisibilityGate=dict(passed=True),
                    components=dict(left=dict(bbox=[0,0,10,25]), right=dict(bbox=[40,0,10,25])),
                    object=dict(bbox=[11,10,28,20]))
        with patch('tools.run_gazebo_policy.load_policy', return_value=policy), \
                patch('learning.wide_pick.observe_open_side', return_value=dict(box=[20,40,40,100], sideOffsetPx=[0,12])), \
                patch.object(policy.near, 'observe', return_value=near):
            result, port = self.run_policy(world, plan=plan)
        self.assertEqual('observe_after_lift', result['outcome'])
        self.assertEqual(['gripper/close', 'elbow/up'], [a['actionLabel'] for a in result['actions']])
        self.assertEqual(2, port.submit_count)

    def test_only_intentional_held_stop_permits_rechecking_after_cancelled_close(self):
        for fault, reason in (('alignment', 'close_stop_alignment_or_direction_changed'),
                              ('movement', 'close_stop_object_moved'), ('held', 'close_stop_held_geometry_observed')):
            with self.subTest(fault=fault):
                world = TerminalCameraWorld()
                def observe():
                    f = TerminalCameraWorld.features(world)
                    if world.speeds[JOINTS[1]]:
                        if fault == 'alignment':
                            f.update(nx=9)
                        elif fault == 'movement':
                            f.update(sideBox=[10, 0, 60, 180])
                        else:
                            f.update(sx=0, sy=54, ny=6, gap=60, leftMargin=0, rightMargin=0)
                    return f
                world.features = observe
                result, port = self.run_policy(world)
                (self.root/'run').rename(self.root/fault)
                close = result['actions'][0]
                self.assertTrue(close['cancelConfirmed'])
                self.assertEqual(reason, close['motionFeedback'][-1]['modelReason'])
                self.assertEqual(2 if fault == 'held' else 1, port.submit_count)
                self.assertEqual('observe_after_lift' if fault == 'held' else 'terminal_pick_close_unverified',
                                 result['outcome'])

    def test_explicit_mode_uses_actual_policy_close_receipt_and_two_new_pairs_before_lift(self):
        world = TerminalCameraWorld(readback_ms=1)
        result, port = self.run_policy(world)
        self.assertTrue(result['terminalPickVerification'])
        self.assertEqual('observe_after_lift', result['outcome'])
        self.assertEqual(['gripper/close', 'shoulder/up'], [r['actionLabel'] for r in result['actions']])
        close, lift = result['actions']
        self.assertEqual('timed_out', close['action']['record']['state'])
        self.assertEqual(201, close['action']['record']['elapsedMs'])
        self.assertTrue(close['action']['record']['outputOff'])
        self.assertEqual('completed', lift['action']['record']['state'])
        self.assertEqual(2, port.submit_count)
        self.assertFalse(result['completedAutonomousPick'])
        decisions = {v['frameId']: v for v in result['decisions']}
        off = close['action']['outputOffHostBounds']['latest']
        self.assertEqual(2, len(lift['admissionPairs']))
        self.assertEqual(2, len({tuple(pair) for pair in lift['admissionPairs']}))
        for side_id, near_id in lift['admissionPairs']:
            vote = decisions[side_id]
            self.assertEqual(near_id, vote['nearFrameId'])
            self.assertEqual(close['commandId'], vote['closeCommandId'])
            self.assertGreater(vote['extClock']['sourceEarliest'], off)
            self.assertGreater(vote['nearClock']['sourceEarliest'], off)
        self.assertEqual(0, world.speeds[JOINTS[1]])
        self.assertEqual(0, world.speeds[JOINTS[4]])

    def test_wrong_close_command_id_cannot_dispatch_lift(self):
        result, port = self.run_policy(TerminalCameraWorld(), wrong_close_id=True)
        self.assertEqual('terminal_pick_context_mismatch', result['outcome'])
        self.assertEqual(1, port.submit_count)

    def test_interrupted_close_cannot_dispatch_lift_even_with_fresh_images(self):
        original = GazeboActionPort._finish
        for cause in ('state_changed', 'operator_override', 'cancelled'):
            def interrupt_close(port, state, reason, *, reached=False):
                if port.active['motor'] == 1:
                    state, reason = 'cancelled', cause
                return original(port, state, reason, reached=reached)

            with self.subTest(cause=cause), patch.object(GazeboActionPort, '_finish', new=interrupt_close):
                result, port = self.run_policy(TerminalCameraWorld())
                (self.root/'run').rename(self.root/cause)
                self.assertEqual('terminal_pick_close_unverified', result['outcome'])
                self.assertEqual(1, port.submit_count)
                self.assertEqual(cause, result['actions'][0]['action']['record']['reason'])
                self.assertFalse(any(e['motor'] == 4 for e in port.entries))

    def test_late_close_zero_cannot_dispatch_lift(self):
        result, port = self.run_policy(TerminalCameraWorld(readback_ms=2))
        self.assertEqual(result['actions'][0]['action']['record']['elapsedMs'], 202)
        self.assertEqual(result['outcome'], 'terminal_pick_close_unverified')
        self.assertEqual(port.submit_count, 1)

    def test_lift_target_below_current_shoulder_is_not_replaced_or_executed(self):
        world = TerminalCameraWorld()
        world.angles[JOINTS[4]] = .1  # Above the plan's 181 degree lift target.
        result, port = self.run_policy(world)
        self.assertEqual('hold_or_uncommissioned', result['outcome'])
        self.assertEqual(1, port.submit_count)
        self.assertEqual('no_executable_lift', result['decisions'][-1]['reason'])
        self.assertFalse(any(e['motor'] == 4 for e in port.entries))

    def test_unknown_terminal_or_unverified_off_cannot_dispatch_lift(self):
        for fault in ('missing_terminal', 'off_unverified'):
            with self.subTest(fault=fault):
                if (self.root/'run').exists():
                    (self.root/'run').rename(self.root/('previous-'+fault))
                result, port = self.run_policy(TerminalCameraWorld(), port_fault=fault)
                self.assertEqual('outcome_unknown', result['outcome'])
                self.assertEqual(1, port.submit_count)
                self.assertFalse(any(e['motor'] == 4 for e in port.entries))

    def test_pre_off_stale_and_skewed_images_cannot_dispatch_lift(self):
        for fault, expected in [('pre_off_near', 'gazebo_camera_pair_missing'),
                                ('stale', 'post_off_observation_invalid'),
                                ('skew', 'post_off_observation_invalid')]:
            with self.subTest(fault=fault):
                if (self.root/'run').exists():
                    (self.root/'run').rename(self.root/('previous-'+fault))
                plan = copy.deepcopy(self.plan)
                plan.update(maxAge=.1 if fault == 'stale' else .5,
                            maxSkew=.01 if fault == 'skew' else .2)
                world = TerminalCameraWorld(camera_fault=fault)
                with self.assertRaisesRegex((ValueError, TimeoutError), expected):
                    self.run_policy(world, plan=plan)
                self.assertFalse(any(joint == JOINTS[4] for joint, _, _ in world.writes))

    def test_ordinary_mode_still_stops_on_timed_out_close(self):
        plan = copy.deepcopy(self.plan)
        plan['terminalPickVerification'] = False
        result, port = self.run_policy(TerminalCameraWorld(readback_ms=1), plan=plan)
        self.assertFalse(result['terminalPickVerification'])
        self.assertEqual('device_stopped', result['outcome'])
        self.assertEqual(1, port.submit_count)

    def test_ordinary_approach_timeout_still_stops_without_another_command(self):
        plan = copy.deepcopy(self.plan)
        del plan['terminalPickVerification']
        plan['profiles'] = {'wrist/down': dict(command=self.approach)}
        world = TerminalCameraWorld(readback_ms=1)
        world.features = lambda: features(sy=-120, ny=-18)
        result, port = self.run_policy(world, plan=plan)
        self.assertEqual('device_stopped', result['outcome'])
        self.assertEqual('wrist/down', result['actions'][0]['actionLabel'])
        self.assertEqual('timed_out', result['actions'][0]['action']['record']['state'])
        self.assertEqual(1, port.submit_count)

    def test_invalid_plan_is_rejected_before_output_directory_and_world(self):
        cases = []
        for invalid in (1, 'true', None):
            p = copy.deepcopy(self.plan)
            p['terminalPickVerification'] = invalid
            cases.append((p, 2))
        for budget in (0, 1, 3):
            cases.append((copy.deepcopy(self.plan), budget))
            p = copy.deepcopy(self.plan)
            p['maxActions'] = budget
            cases.append((p, 2))
        for missing in ('maxActions', 'responsePolicy'):
            p = copy.deepcopy(self.plan)
            del p[missing]
            cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['profiles'].pop('shoulder/up')
        cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['profiles']['gripper/open'] = dict(command={**p['profiles']['gripper/close']['command'], 'pwm': 95})
        cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['responsePolicy'].update(openStartApproach=True, approachEvaluation='close_coordinates')
        cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['responsePolicy']['sha256'] = '0'*64
        cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['maxAge'] = 1.
        cases.append((p, 2))
        p = copy.deepcopy(self.plan)
        p['profiles']['gripper/close']['command']['pwm'] = -94
        cases.append((p, 2))
        cases.append(([], 2))
        for index, (plan, budget) in enumerate(cases):
            with self.subTest(index=index):
                source, output = self.root/'plan.json', self.root/'never-created'
                source.write_text(json.dumps(plan))
                with patch('sys.argv', ['run_gazebo_policy.py', '--plan', str(source), '--output', str(output),
                                        '--max-actions', str(budget)]), patch('sys.stderr', new=StringIO()), \
                        patch('tools.run_gazebo_policy.GazeboWorld') as world:
                    with self.assertRaises(SystemExit) as raised:
                        main()
                    self.assertEqual(2, raised.exception.code)
                    self.assertFalse(output.exists())
                    world.assert_not_called()

    def test_missing_mode_is_ordinary_and_true_mode_enables_existing_optical_verification(self):
        policy, _, terminal = prepare_policy_plan(self.plan, 2)
        self.assertTrue(terminal)
        self.assertTrue(policy.check_shallow_color_core)
        del self.plan['terminalPickVerification']
        policy, _, terminal = prepare_policy_plan(self.plan, 1)
        self.assertFalse(terminal)
        self.assertFalse(policy.check_shallow_color_core)


if __name__ == '__main__':
    unittest.main()

"""실제 공통 실행기와 엔진 유한 출력 포트의 소프트웨어 통합 회귀."""
import copy
from contextlib import closing
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch
import uuid
import xml.etree.ElementTree as ET

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.gazebo_action_port import JOINTS, standard_motor_coefficients
from learning.gazebo_deadline import DeadlineDriver, MS
from learning.gazebo_engine_port import GazeboEnginePort
from learning.gazebo_engine_transport import GazeboEngineWorld
from tools.run_gazebo_policy import contract_checks
from learning.robot_visualization import generate_models
from tools.visualization.gazebo_policy_world import build


class EngineWorld:
    engine_deadline = True

    def __init__(self):
        self.owner = uuid.uuid4().hex
        self.driver = DeadlineDriver(uuid.uuid4().hex)
        self.positions_by_motor = {motor: 0. for motor in JOINTS}
        self.on_step = None
        self.events = []
        self.motor_checks = []
        self.exchanges = []
        self.queue = []
        self.responses = {}
        self.integral = {motor: 0. for motor in JOINTS}
        self.bad_off = False
        self.off_settle_ms = 0
        self.missing_off_motor = None
        self.step_calls = []
        self.step(.2)

    def monotonic(self):
        return self.driver.now/1e9

    def positions(self):
        return {JOINTS[motor]: value for motor, value in self.positions_by_motor.items()}

    def step(self, seconds, *, notify=True):
        self.step_calls.append((seconds, notify))
        for _ in range(math.ceil(seconds*1000-1e-9)):
            start, end = self.driver.now, self.driver.now+MS
            self.driver.pre_update(start, end, self.positions_by_motor)
            queue, self.queue = self.queue, []
            for token, op, payload in queue:
                if op == 'start':
                    result = dict(code=self.driver.start(payload, start, self.positions_by_motor))
                else:
                    result = dict(cancelApplied=self.driver.cancel(payload, start))
                self.responses[token] = result
            speeds = self.driver.outputs(self.positions_by_motor)
            for motor, speed in speeds.items():
                self.positions_by_motor[motor] += speed*.001
                self.integral[motor] += speed*.001
            if self.driver.active:
                row = self.driver.rows[self.driver.active]
                if row['offAppliedAtNs'] is not None:
                    if self.bad_off or end-row['offAppliedAtNs'] < self.off_settle_ms*MS:
                        speeds[3] = .000011
                    if self.missing_off_motor is not None:
                        speeds.pop(self.missing_off_motor)
            self.driver.post_update(start, end, speeds)
        if notify and self.on_step:
            self.on_step()

    def engine_snapshot(self):
        return self.driver.snapshot()

    def engine_exchange(self, op, payload):
        self.exchanges.append((op, copy.deepcopy(payload)))
        token = uuid.uuid4().hex
        self.queue.append((token, op, payload))
        self.step(.001, notify=False)
        if op == 'cancel':
            for _ in range(59):
                if self.driver.rows[payload['request']['commandId']]['record']['state'] != 'running':
                    break
                self.step(.001, notify=False)
        return self.responses[token]


class EnginePortTest(unittest.TestCase):
    def request(self, port, cid='pulse'):
        return dict(bootId=port.boot, commandId=cid, kind='pulse', motor=3, pwm=95,
                    durationMs=550, targetDegrees=0, percent=0)

    def executor(self, folder, port):
        limits = ActionLimits(motor=3, max_duration_ms=550, max_pwm=95, max_percent=0,
                              min_degrees=0, max_degrees=0)
        return BoundedActionExecutor(Path(folder)/'actions.sqlite', port, limits,
                                     clock=port, poll_interval=.05)

    def test_full_pulse_completed_with_exact_interval_and_later_off_readback(self):
        world = EngineWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        with tempfile.TemporaryDirectory() as folder, closing(self.executor(folder, port)) as executor:
            executor.propose(request)
            result = executor.confirm('pulse', confirmed_request=request, dispatch_guard=lambda _: None)
            self.assertEqual('known_terminal', result['executionState'])
            record = result['action']['record']
            self.assertEqual(('completed', 550, 0), (record['state'], record['elapsedMs'], record['overrunMs']))
            row = world.driver.rows['pulse']
            self.assertEqual(550*MS, row['offAppliedAtNs']-row['startAppliedAtNs'])
            self.assertEqual(MS, row['offVerifiedAtNs']-row['offAppliedAtNs'])
            self.assertGreaterEqual(result['action']['outputOffHostBounds']['latest'], row['offVerifiedAtNs']/1e9)
            self.assertAlmostEqual(-.095*.550, world.integral[3])
            before = world.positions()
            world.step(.05)
            self.assertEqual(before, world.positions())
            replay = executor.confirm('pulse', confirmed_request=request, dispatch_guard=lambda _: None)
            self.assertTrue(replay['replayed'])
            self.assertEqual(1, len(world.exchanges))

    def test_common_contract_probes_keep_missing_terminal_and_cancel_separate(self):
        with tempfile.TemporaryDirectory() as folder:
            rows = contract_checks(EngineWorld(), Path(folder), standard_motor_coefficients())
        self.assertEqual([True, True, True], [row['passed'] for row in rows])
        self.assertEqual('completed', rows[0]['result']['action']['record']['state'])
        self.assertTrue(rows[1]['result']['cancelConfirmed'])
        self.assertEqual('outcome_unknown', rows[2]['result']['executionState'])

    def test_failed_actual_readback_is_saved_and_stops_remaining_probes(self):
        world = EngineWorld()
        world.bad_off = True
        with tempfile.TemporaryDirectory() as folder:
            rows = contract_checks(world, Path(folder), standard_motor_coefficients())
            self.assertTrue((Path(folder)/'contract-checks.json').exists())
        self.assertEqual(1, len(rows))
        self.assertFalse(rows[0]['passed'])
        self.assertEqual('outcome_unknown', rows[0]['result']['executionState'])
        self.assertIn('readback', rows[0]['engineReceipt']['fault'])
        self.assertEqual(1, len(world.exchanges))

    def test_world_option_replaces_all_joint_writers_without_changing_default(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            generate_models(root/'ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf', folder)
            build(folder/'world.sdf', folder/'default.sdf')
            build(folder/'world.sdf', folder/'engine.sdf', engine_deadline=True)
            default = ET.parse(folder/'default.sdf')
            engine = ET.parse(folder/'engine.sdf')
        self.assertEqual(5, len(default.findall(".//plugin[@name='gz::sim::systems::JointController']")))
        self.assertEqual([], engine.findall(".//plugin[@name='gz::sim::systems::JointController']"))
        self.assertEqual([], engine.findall(".//plugin[@name='gz::sim::systems::JointPositionController']"))
        self.assertEqual(['learning.gazebo_deadline_system'],
                         [p.findtext('module_name') for p in engine.findall(
                             ".//plugin[@name='gz::sim::systems::PythonSystemLoader']")])

    def test_off_mismatch_blocks_followup_without_a_start_retry(self):
        world = EngineWorld()
        world.bad_off = True
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        with tempfile.TemporaryDirectory() as folder, closing(self.executor(folder, port)) as executor:
            executor.propose(request)
            result = executor.confirm('pulse', confirmed_request=request, dispatch_guard=lambda _: None)
            self.assertEqual('outcome_unknown', result['executionState'])
            other = self.request(port, 'second')
            executor.propose(other)
            self.assertEqual('not_sent', executor.confirm('second', confirmed_request=other,
                                                        dispatch_guard=lambda _: None)['executionState'])
            self.assertEqual(['start'], [op for op, _ in world.exchanges])
            before = copy.deepcopy(world.driver.rows['pulse'])
            world.step(.1)
            self.assertEqual(before, world.driver.rows['pulse'])

    def test_epoch_change_rejects_old_port_without_new_request(self):
        world = EngineWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        world.driver.epoch = uuid.uuid4().hex
        with self.assertRaisesRegex(ValueError, 'epoch_changed'):
            port.preflight(request)
        self.assertEqual([], world.exchanges)

    def test_second_owner_and_changed_coefficients_are_rejected(self):
        world = EngineWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        port.submit(self.request(port))
        world.owner = uuid.uuid4().hex
        with self.assertRaisesRegex(ValueError, 'owner_mismatch'):
            port.lookup(self.request(port))
        with self.assertRaisesRegex(ValueError, 'coefficient_mismatch'):
            GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients(.002))

    def stopping_world(self, *, settle_ms=9, missing_motor=None):
        world = EngineWorld()
        world.off_settle_ms = settle_ms
        world.missing_off_motor = missing_motor
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        port.submit(request)
        world.step(.55)
        return world, port, request

    def test_off_in_progress_is_confirmed_before_executor_calls_late_visual_cancel(self):
        world = EngineWorld()
        world.off_settle_ms = 9
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        feedback_times = []

        def feedback(request, acknowledged):
            feedback_times.append(world.monotonic())
            return 'cancel' if world.monotonic() >= .75 else 'continue'

        with tempfile.TemporaryDirectory() as folder, closing(self.executor(folder, port)) as executor:
            executor.propose(request)
            result = executor.confirm('pulse', confirmed_request=request, dispatch_guard=lambda _: None,
                                      motion_feedback=feedback)
        self.assertEqual('known_terminal', result['executionState'])
        self.assertEqual('completed', result['action']['record']['state'])
        self.assertEqual(550, result['action']['record']['elapsedMs'])
        self.assertEqual(0, result['action']['record']['overrunMs'])
        self.assertNotIn('cancelAttempted', result)
        self.assertLess(max(feedback_times), .75)
        self.assertEqual(['start'], [op for op, _ in world.exchanges])
        self.assertEqual(.759, result['action']['outputOffHostBounds']['latest'])
        self.assertEqual(759*MS, world.driver.rows['pulse']['offVerifiedAtNs'])

    def test_lookup_waits_only_the_remaining_original_off_window(self):
        for settle_ms, state, expected_time in [(2, 'completed', .752), (9, 'completed', .759),
                                                 (50, 'completed', .800), (51, 'outcome_unknown', .800)]:
            with self.subTest(settle_ms=settle_ms):
                world, port, request = self.stopping_world(settle_ms=settle_ms)
                before = len(world.step_calls)
                self.assertEqual(state, port.lookup(request)['state'])
                self.assertAlmostEqual(expected_time, world.monotonic())
                self.assertEqual([(0.001, False)]*round((expected_time-.751)*1000),
                                 world.step_calls[before:])
                self.assertEqual(['start'], [op for op, _ in world.exchanges])
                if state == 'outcome_unknown':
                    frozen = copy.deepcopy(world.driver.rows['pulse'])
                    world.step(.05)
                    self.assertEqual('outcome_unknown', port.lookup(request)['state'])
                    self.assertEqual(frozen, world.driver.rows['pulse'])

    def test_running_lookup_does_not_wait_and_existing_cancel_stays_available(self):
        world = EngineWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        port.submit(request)
        before = list(world.step_calls)
        self.assertEqual('running', port.lookup(request)['state'])
        self.assertEqual(before, world.step_calls)
        result = port.cancel(request)
        self.assertEqual('cancelled', result['state'])
        self.assertTrue(result['cancelApplied'])
        self.assertEqual(['start', 'cancel'], [op for op, _ in world.exchanges])

    def test_wait_does_not_change_shoulder_timeout_or_hide_missing_terminal(self):
        world = EngineWorld()
        world.off_settle_ms = 9
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = dict(self.request(port), kind='shoulder', motor=4, pwm=0, percent=100, targetDegrees=360)
        port.submit(request)
        world.step(.55)
        result = port.lookup(request)
        self.assertEqual(('timed_out', 'deadline_exceeded', 550),
                         (result['state'], result['reason'], result['elapsedMs']))
        world, port, request = self.stopping_world()
        port.hide_terminal = True
        with self.assertRaisesRegex(TimeoutError, 'terminal_loss'):
            port.lookup(request)
        self.assertEqual(759*MS, world.driver.rows['pulse']['offVerifiedAtNs'])

    def test_missing_axis_is_unknown_without_wait_or_rehabilitation(self):
        world, port, request = self.stopping_world(missing_motor=2)
        before = list(world.step_calls)
        self.assertEqual('outcome_unknown', port.lookup(request)['state'])
        self.assertEqual(before, world.step_calls)
        self.assertEqual(['start'], [op for op, _ in world.exchanges])

    def test_missing_off_evidence_is_rejected_before_any_extra_step(self):
        for change in ('missing_off', 'missing_entry', 'nonzero_entry', 'missing_readback'):
            with self.subTest(change=change):
                world, port, request = self.stopping_world()
                row = world.driver.rows['pulse']
                if change == 'missing_off':
                    row['offAppliedAtNs'] = None
                elif change == 'missing_entry':
                    world.driver.entries.pop()
                elif change == 'nonzero_entry':
                    world.driver.entries[-1]['pwm'] = 95
                else:
                    row['offChecks'] = []
                before = list(world.step_calls)
                with self.assertRaises(ValueError):
                    port.lookup(request)
                self.assertEqual(before, world.step_calls)

    def test_clock_identity_or_epoch_change_during_wait_fails_after_one_step(self):
        for fault in ('stalled', 'backwards', 'jumped', 'off_changed', 'ordinal_changed',
                      'epoch_changed', 'owner_changed'):
            with self.subTest(fault=fault):
                world, port, request = self.stopping_world()
                original_step = world.step

                def changed_step(seconds, *, notify=True):
                    if fault == 'stalled':
                        return
                    original_step(seconds, notify=notify)
                    if fault == 'backwards':
                        world.driver.now -= 2*MS
                    elif fault == 'jumped':
                        world.driver.now += MS
                    elif fault == 'off_changed':
                        world.driver.rows['pulse']['offAppliedAtNs'] += MS
                    elif fault == 'ordinal_changed':
                        world.driver.rows['pulse']['record']['ordinal'] += 1
                    elif fault == 'epoch_changed':
                        world.driver.epoch = uuid.uuid4().hex
                    elif fault == 'owner_changed':
                        world.driver.owner = uuid.uuid4().hex

                with patch.object(world, 'step', side_effect=changed_step) as stepping:
                    with self.assertRaises(ValueError):
                        port.lookup(request)
                self.assertEqual(1, stepping.call_count)
                self.assertEqual(['start'], [op for op, _ in world.exchanges])

    def test_late_clock_never_makes_verified_output_bounds_older_than_receipt(self):
        class DelayedClockWorld(EngineWorld):
            engine_snapshot = GazeboEngineWorld.engine_snapshot
            _engine_state = GazeboEngineWorld._engine_state

            def __init__(self):
                self.delayed = False
                super().__init__()
                self.condition = threading.Condition()
                self.time = self.driver.now/1e9
                self.timeout = .5
                self.engine = None
                self.engine_epoch = None
                self.engine_failure = None
                self.engine_checks = set()
                self.timers = []
                self._engine_state(SimpleNamespace(data=json.dumps(self.driver.snapshot())))
                self.delayed = True

            def monotonic(self):
                return self.time

            def step(self, seconds, *, notify=True):
                super().step(seconds, notify=False)
                if not self.delayed:
                    return
                self._engine_state(SimpleNamespace(data=json.dumps(self.driver.snapshot())))
                new_time = self.driver.now/1e9

                def deliver_clock():
                    with self.condition:
                        self.time = new_time
                        self.condition.notify_all()

                timer = threading.Timer(.005, deliver_clock)
                self.timers.append(timer)
                timer.start()
                if notify and self.on_step:
                    self.on_step()

        world = DelayedClockWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        with tempfile.TemporaryDirectory() as folder, closing(self.executor(folder, port)) as executor:
            executor.propose(request)
            result = executor.confirm('pulse', confirmed_request=request, dispatch_guard=lambda _: None)
            self.assertEqual('known_terminal', result['executionState'])
            row = world.driver.rows['pulse']
            self.assertGreaterEqual(result['action']['startHostBounds']['latest'], row['startVerifiedAtNs']/1e9)
            self.assertGreaterEqual(result['action']['outputOffHostBounds']['latest'], row['offVerifiedAtNs']/1e9)
        for timer in world.timers:
            timer.join()

    def test_step_journal_failure_prevents_terminal_publication(self):
        # Exercise the real Python system callback while substituting only SDK IO.
        sdk = {'gz': MagicMock(), 'gz.sim8': MagicMock(), 'gz.transport13': MagicMock(),
               'gz.msgs10': MagicMock(), 'gz.msgs10.stringmsg_pb2': MagicMock()}
        sdk['gz.msgs10.stringmsg_pb2'].StringMsg = lambda **kwargs: SimpleNamespace(**kwargs)
        source = Path(__file__).resolve().parents[1]/'learning/gazebo_deadline_system.py'
        with patch.dict('sys.modules', sdk):
            spec = importlib.util.spec_from_file_location('deadline_system_test', source)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
        world = EngineWorld()
        port = GazeboEnginePort(world, radians_per_pwm_second=standard_motor_coefficients())
        request = self.request(port)
        port.submit(request)
        world.step(.549)
        start, end = world.driver.now, world.driver.now+MS
        output = world.driver.pre_update(start, end, world.positions_by_motor)
        system = module.DeadlineSystem()
        system.driver, system.pending = world.driver, (start, end, output)
        system.joints = {m: SimpleNamespace(velocity=lambda ecm: [0.], position=lambda ecm: [0.]) for m in JOINTS}
        system.trace = MagicMock()
        system.trace.write.side_effect = OSError('disk_full')
        system.trace_path = Path('/private-test/engine-steps.jsonl')
        system.responses, system.fatal = {}, None
        system.publisher = MagicMock()
        system.post_update(SimpleNamespace(paused=False), None)
        state = json.loads(system.publisher.publish.call_args.args[0].data)
        self.assertTrue(state['failed'])
        self.assertEqual('outcome_unknown', state['rows']['pulse']['record']['state'])
        self.assertFalse(state['rows']['pulse']['record']['outputOff'])


if __name__ == '__main__':
    unittest.main()

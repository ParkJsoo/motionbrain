from contextlib import nullcontext, redirect_stderr, redirect_stdout
import hashlib
import io
import json
import multiprocessing
from pathlib import Path
import signal
import tempfile
from threading import Thread
import time
import unittest
from unittest.mock import Mock, call, patch

from learning.instruction_guard import APPROACH
from tools import run_dual_view_policy as runner


def _capture_waiter(stop, reply):
    with reply:
        reply.send(stop.wait(.005))
        reply.send(stop.wait(30))


class CaptureStopTests(unittest.TestCase):
    def test_stop_after_live_or_killed_waiter(self):
        for kill_waiter in (False, True):
            with self.subTest(kill_waiter=kill_waiter):
                ctx = multiprocessing.get_context('spawn')
                stop = runner._CaptureStop(ctx)
                receive, send = ctx.Pipe(duplex=False)
                child = ctx.Process(target=_capture_waiter, args=(stop, send))
                child.start()
                send.close()
                try:
                    self.assertTrue(receive.poll(5))
                    self.assertIs(receive.recv(), False)
                    if kill_waiter:
                        # Kill while the next wait is outstanding.
                        time.sleep(.05)
                        child.kill()
                        child.join(timeout=3)
                        self.assertFalse(child.is_alive())
                    # Even a broken stop signal cannot hang the regression suite.
                    setter = Thread(target=stop.set, daemon=True)
                    setter.start()
                    setter.join(timeout=2)
                    self.assertFalse(setter.is_alive())
                    self.assertTrue(stop.is_set())
                    if kill_waiter:
                        self.assertEqual(runner._stop_capture(child), 'capture_process_failed')
                    else:
                        self.assertTrue(receive.poll(2))
                        self.assertIs(receive.recv(), True)
                        self.assertIsNone(runner._stop_capture(child))
                finally:
                    receive.close()
                    if child.is_alive():
                        child.kill()
                        child.join(timeout=3)
                    child.close()


class CaptureShutdownTests(unittest.TestCase):
    def test_shutdown_escalates_only_as_needed_and_always_bounds_join(self):
        cases = [
            ([False], 0, None, []),
            ([False], 1, 'capture_process_failed', []),
            ([True, False], 0, 'capture_terminated', [call.terminate(), call.join(timeout=1), call.is_alive()]),
            ([True, True, False], -9, 'capture_killed', [
                call.terminate(), call.join(timeout=1), call.is_alive(), call.kill(), call.join(timeout=1), call.is_alive()]),
            ([True, True, True], None, 'capture_unreaped', [
                call.terminate(), call.join(timeout=1), call.is_alive(), call.kill(), call.join(timeout=1), call.is_alive()]),
        ]
        for alive, exitcode, expected, escalation in cases:
            with self.subTest(expected=expected):
                child = Mock(pid=5, exitcode=exitcode)
                child.is_alive.side_effect = alive
                self.assertEqual(runner._stop_capture(child), expected)
                self.assertEqual(child.method_calls, [call.join(timeout=10), call.is_alive(), *escalation])
        unstarted = Mock(pid=None)
        self.assertIsNone(runner._stop_capture(unstarted))
        self.assertEqual(unstarted.method_calls, [])

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        helper = self.root / 'helper'
        helper.write_bytes(b'test')
        self.plan = self.root / 'plan.json'
        self.plan.write_text(json.dumps(dict(
            profiles={}, helper=str(helper), helperSha256=hashlib.sha256(b'test').hexdigest(),
            seconds=75, maxActions=1, maxAge=.69, maxSkew=.69,
            controllerUrl='http://localhost', controllerBootId='0' * 32,
            external={'viewConfigurationId': 'test'})))
        self.ctx = Mock()
        self.child = self.ctx.Process.return_value
        self.child.pid = 5
        self.child.exitcode = 0
        self.output = io.StringIO()
        self.enterContext(patch.object(runner.multiprocessing, 'get_context', return_value=self.ctx))
        self.enterContext(patch.object(runner, 'load_policy', return_value=Mock(labels=[])))
        self.enterContext(patch.object(runner, 'capture_parent', return_value=nullcontext(self.root)))
        self.enterContext(redirect_stdout(self.output))

    def test_observation_waits_for_full_plan_and_finishes(self):
        self.child.is_alive.side_effect = [False, False]
        self.assertEqual(runner.main(['--plan', str(self.plan), '--observe']), 0)
        self.assertEqual(self.child.join.call_args_list, [call(timeout=105), call(timeout=10)])
        self.ctx.RawValue.assert_called_once_with('B', 0)
        self.assertEqual(self.ctx.RawValue.return_value.value, 1)
        self.child.terminate.assert_not_called()
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'observation_finished')

    def test_observation_timeout_is_failure_even_if_stop_succeeds(self):
        self.child.is_alive.side_effect = [True, False]
        self.assertEqual(runner.main(['--plan', str(self.plan), '--observe']), 1)
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'observation_timeout')

    def test_yolo_is_only_available_in_disk_observation(self):
        for mode in ([], ['--execute'], ['--observe', '--live-observation'], ['--replay-approach']):
            with self.subTest(mode=mode), patch('sys.stderr', io.StringIO()), self.assertRaises(SystemExit):
                runner.main(['--plan', str(self.plan), '--yolo-observer', 'config', *mode])
        self.ctx.Process.assert_not_called()

    def test_observer_compares_only_after_successful_capture(self):
        self.child.is_alive.return_value = False
        finish = Mock(return_value=False)
        with patch('tools.observe_policy_yolo.observer', return_value=nullcontext(finish)), \
                patch.object(runner, 'BoundedActionExecutor') as executor:
            argv = ['--plan', str(self.plan), '--observe', '--yolo-observer', 'config']
            self.child.exitcode = 1
            self.assertEqual(runner.main(argv), 1)
            finish.assert_not_called()
            self.child.exitcode = 0
            self.assertEqual(runner.main(argv), 1)
            self.assertEqual(self.output.getvalue().splitlines()[-1], 'yolo_observer_failed')
            finish.return_value = True
            self.assertEqual(runner.main(argv), 0)
            self.assertEqual(self.output.getvalue().splitlines()[-1], 'observation_finished')
            executor.assert_not_called()
            self.assertNotIn('yolo', str(self.ctx.Process.call_args.kwargs['kwargs']))

    def test_nonzero_capture_exit_is_observation_failure_without_stop_file(self):
        self.child.is_alive.side_effect = [False, False]
        self.child.exitcode = 1
        self.assertEqual(runner.main(['--plan', str(self.plan), '--observe']), 1)
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'observation_failed')

    def _wrist_plan(self):
        from tests.test_autonomous_output import profile
        from tests.test_v2_execution import PLAN
        plan = dict(json.loads(self.plan.read_bytes()), **PLAN)
        plan['profiles'] = {'wrist/up': profile('wrist/up', 178, 1200)}
        plan['taskInstruction'] = APPROACH
        return plan

    def test_v2_missing_instruction_stops_before_capture(self):
        plan = self._wrist_plan()
        del plan['taskInstruction']
        self.plan.write_text(json.dumps(plan))
        self.assertEqual(runner.main(['--plan', str(self.plan), '--observe']), 1)
        self.assertEqual(json.loads(self.output.getvalue())['reason'], 'instruction_missing')
        self.ctx.Process.assert_not_called()

    def test_close_check_is_disk_observation_only(self):
        for mode in ([], ['--execute'], ['--observe', '--live-observation'],
                     ['--observe', '--yolo-observer', 'file'], ['--observe']):
            with self.subTest(mode=mode), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                runner.main(['--plan', str(self.plan), '--check-close', *mode])
        self.ctx.Process.assert_not_called()

    def test_close_check_after_capture_never_dispatches_or_overrides_failure(self):
        from types import SimpleNamespace
        from tests.test_close_observation import approach
        self.plan.write_text(json.dumps(self._wrist_plan()))
        self.ctx.RawValue.side_effect = lambda *args: SimpleNamespace(value=0)
        self.ctx.RawArray.return_value.value = b'f'*64
        self.child.start.side_effect = lambda: self.ctx.Process.call_args.kwargs['kwargs']['side_ready'].set()
        args = ['--plan', str(self.plan), '--observe', '--check-close']
        hold = dict(state='hold', controlEligible=False)
        with patch.object(runner, 'load_policy', return_value=approach()), \
                patch.object(runner, 'BoundedActionHTTP'), patch.object(runner, 'IdlePose') as pose, \
                patch.object(runner, 'publish_candidates'), patch.object(runner, 'BoundedActionExecutor') as executor, \
                patch('learning.close_transition_replay.audit_observed_approach', side_effect=[hold, ValueError()]) as audit:
            pose.return_value.return_value = (219., time.monotonic())
            for child_exit, expected in ((1, 1), (0, 0), (0, 1)):
                self.child.exitcode = child_exit
                self.child.is_alive.side_effect = [True, False, False]
                self.assertEqual(runner.main(args), expected)
                if child_exit:
                    audit.assert_not_called()
            executor.assert_not_called()
            self.assertEqual(audit.call_args.kwargs, dict(
                plan_sha256=hashlib.sha256(self.plan.read_bytes()).hexdigest(), decisions_sha256='f'*64))
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'close_observation_failed')
        self.assertEqual([json.loads(f.read_bytes()) for f in self.root.glob('*/close-window.json')], [hold])

    def test_v2_early_camera_exit_preserves_failure_without_publishing_candidates(self):
        self.plan.write_text(json.dumps(self._wrist_plan()))
        self.child.exitcode = 1
        self.child.is_alive.return_value = False
        with patch.object(runner, 'BoundedActionHTTP'), patch.object(runner, 'IdlePose') as pose, \
                patch.object(runner, 'publish_candidates') as publish:
            pose.return_value.return_value = (219., time.monotonic())
            self.assertEqual(runner.main(['--plan', str(self.plan), '--observe']), 1)
            publish.assert_not_called()
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'observation_failed')

    def test_v2_initial_pose_does_not_depend_on_an_unused_gripper_vote(self):
        from types import SimpleNamespace
        plan = self._wrist_plan()
        self.plan.write_text(json.dumps(plan))
        digest = hashlib.sha256(self.plan.read_bytes()).hexdigest()
        self.ctx.RawValue.side_effect = lambda *args: SimpleNamespace(value=0)
        self.ctx.Array.return_value.get_lock.side_effect = AssertionError('no initial gripper vote')
        self.child.is_alive.side_effect = [True, False, False]
        def start():
            self.ctx.Process.call_args.kwargs['kwargs']['side_ready'].set()
        self.child.start.side_effect = start
        with patch.dict('os.environ', MOTIONBRAIN_HTTP_TOKEN='test'), \
                patch.object(runner, 'BoundedActionHTTP') as transport, patch.object(runner, 'IdlePose'), \
                patch.object(runner, 'BoundedActionExecutor'), patch.object(runner, 'ActionLookupWorker'), \
                patch('learning.m3_sequence_maintenance.check_entry'), \
                patch.object(runner, 'run_actions', return_value='preclose_ready') as run:
            transport.return_value.reader.capability.return_value = dict(
                bootId=plan['controllerBootId'], enabled=True, active=False, profile=runner.SEQUENCE_V2)
            self.assertEqual(runner.main(['--plan', str(self.plan), '--execute',
                                          '--confirm-plan-sha256', digest]), 0)
        self.assertTrue(callable(run.call_args.kwargs['on_off_pose']))

    def test_vlm_start_hold_prevents_execution_even_with_confirmed_plan(self):
        from tests.test_vlm_start import screened_plan
        plan = self._wrist_plan()
        screened = screened_plan()
        plan.update(external=screened['external'], vlmStart=screened['vlmStart'])
        self.plan.write_text(json.dumps(plan))
        digest = hashlib.sha256(self.plan.read_bytes()).hexdigest()
        self.child.is_alive.return_value = False
        def denied():
            root = self.ctx.Process.call_args.kwargs['args'][1]
            (root/'vlm-start.json').write_text('{"reason":"hand_detected"}')
        self.child.start.side_effect = denied
        with patch.dict('os.environ', MOTIONBRAIN_HTTP_TOKEN='test'), \
                patch.object(runner, 'BoundedActionHTTP') as transport, patch.object(runner, 'IdlePose'), \
                patch.object(runner, 'BoundedActionExecutor'), patch.object(runner, 'ActionLookupWorker'), \
                patch('learning.m3_sequence_maintenance.check_entry'), patch.object(runner, 'run_actions') as run:
            transport.return_value.reader.capability.return_value = dict(
                bootId=plan['controllerBootId'], enabled=True, active=False, profile=runner.SEQUENCE_V2)
            self.assertEqual(runner.main(['--plan', str(self.plan), '--execute',
                                          '--confirm-plan-sha256', digest]), 1)
            run.assert_not_called()
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'vlm_start_held')

    def test_mixed_plan_blocks_before_first_pulse_on_incompatible_shoulder(self):
        plan = json.loads(self.plan.read_bytes())
        plan['profiles'] = {
            'wrist/down': dict(command=dict(kind='pulse', motor=2, pwm=-153, durationMs=1000,
                                            targetDegrees=0, percent=0)),
            'shoulder/up': dict(motorDefaultSpeed=204, command=dict(
                kind='shoulder', motor=4, pwm=0, durationMs=1000, targetDegrees=230, percent=75))}
        self.plan.write_text(json.dumps(plan))
        digest = hashlib.sha256(self.plan.read_bytes()).hexdigest()
        with patch.dict('os.environ', MOTIONBRAIN_HTTP_TOKEN='test'), \
                patch.object(runner, 'BoundedActionHTTP') as transport, \
                patch.object(runner, 'BoundedActionExecutor') as executor:
            reader = transport.return_value.reader
            cap = reader.capability.return_value = dict(
                bootId='0' * 32, enabled=True, active=False, profile='dual_view_timer_v1')
            for reason in ('shoulder_speed_binding_unavailable', 'shoulder_default_speed_changed'):
                with self.assertRaisesRegex(ValueError, reason):
                    runner.main(['--plan', str(self.plan), '--execute', '--confirm-plan-sha256', digest])
                self.child.start.assert_not_called()
                executor.assert_not_called()
                cap['shoulderSpeedBinding'] = True
                reader.status.return_value = dict(shoulderAngle=dict(motorDefaultSpeed=205))

    def execute_with_outcome(self, outcome):
        plan = json.loads(self.plan.read_bytes())
        pulse = dict(kind='pulse', motor=2, pwm=-153, durationMs=1000, targetDegrees=0, percent=0)
        plan['profiles'] = {'wrist/down': dict(command=pulse),
                            'gripper/close': dict(command=dict(pulse, motor=1, pwm=-153))}
        self.plan.write_text(json.dumps(plan))
        digest = hashlib.sha256(self.plan.read_bytes()).hexdigest()
        handler = signal.getsignal(signal.SIGTERM)
        with patch.dict('os.environ', MOTIONBRAIN_HTTP_TOKEN='test'), \
                patch.object(runner, 'BoundedActionHTTP') as transport, \
                patch.object(runner, 'IdlePose'), patch.object(runner, 'BoundedActionExecutor') as executor, \
                patch.object(runner, 'run_actions', return_value=outcome) as run:
            transport.return_value.reader.capability.return_value = dict(
                bootId='0' * 32, enabled=True, active=False, profile='dual_view_timer_v1')
            exitcode = runner.main(['--plan', str(self.plan), '--execute', '--confirm-plan-sha256', digest])
        catalog = run.call_args.args[1]
        self.assertIs(catalog, executor.call_args.args[2])
        with self.assertRaisesRegex(runner.PoseRejected, 'return_path_unavailable'):
            catalog.request('gripper/close', 200, plan['controllerBootId'], 'check')
        self.assertEqual(self.ctx.RawValue.return_value.value, 1)
        executor.return_value.close.assert_called_once_with()
        self.assertIs(signal.getsignal(signal.SIGTERM), handler)
        return exitcode

    def test_blocked_close_exits_unsuccessfully_without_lift_wait(self):
        self.child.is_alive.side_effect = [False, False]
        self.assertEqual(self.execute_with_outcome('return_path_unavailable'), 1)
        self.assertEqual(self.child.join.call_args_list, [call(timeout=10)])
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'return_path_unavailable')

    def test_forced_capture_overrides_action_success_and_releases_executor(self):
        self.child.is_alive.side_effect = [False, True, False]
        self.assertEqual(self.execute_with_outcome('action_budget'), 1)
        self.child.terminate.assert_called_once_with()
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'capture_terminated')

    def test_cancelled_lift_keeps_off_capture_but_exits_unsuccessfully(self):
        self.child.is_alive.side_effect = [False, False]
        self.assertEqual(self.execute_with_outcome('lift_cancelled'), 1)
        self.assertEqual(self.child.join.call_args_list, [call(timeout=3), call(timeout=10)])
        self.assertEqual(self.output.getvalue().splitlines()[-1], 'lift_cancelled')

    def test_completed_lift_keeps_off_capture(self):
        self.child.is_alive.side_effect = [False, False]
        self.assertEqual(self.execute_with_outcome('observe_after_lift'), 0)
        self.assertEqual(self.child.join.call_args_list, [call(timeout=3), call(timeout=10)])


if __name__ == '__main__':
    unittest.main()

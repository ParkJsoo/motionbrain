import argparse
import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import patch
from tests.test_supervised_collection import plan, Clock, Camera, Port
from learning.supervised_collection import SupervisedCollection, plan_digest
from learning.supervised_transport import SequencePort
from tests.test_supervised_transport import Controller

spec=importlib.util.spec_from_file_location('supervised_cli',Path(__file__).resolve().parents[1]/'tools/collect_supervised_actions.py')
cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)

class CliTests(unittest.TestCase):
    def run_guarded_block(self, armed, send, *, intent_delay=0):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/'.local').mkdir()
            p = plan(durations=(550,))
            helper = root/'helper'
            helper.write_bytes(b'simulated')
            p['helperSha256'] = hashlib.sha256(helper.read_bytes()).hexdigest()
            path = root/'plan.json'
            path.write_text(json.dumps(p))
            clock = Clock()
            camera = Camera(clock)
            device = Controller(clock)
            device.boot = p['controllerBootId']
            phases = []
            def port_factory(*args):
                port = SequencePort(*args, clock=clock)
                port.opener = device
                persist = port.store.write_json
                def write_json(name, value):
                    descriptor = persist(name, value)
                    if name.endswith('-intent.json') and value.get('payload') == {'action':'run'}:
                        clock.sleep(intent_delay)
                        phases.append('intent_saved')
                    return descriptor
                port.store.write_json = write_json
                return port
            prepared = []
            def verify(phase, decision, active_camera, pulse):
                phases.append(phase)
                self.assertIs(active_camera, camera)
                self.assertTrue(camera.started and not camera.closed)
                self.assertEqual(device.state, 'ARMED')
                self.assertFalse(any(device.speeds.values()))
                self.assertEqual(pulse, p['pulses'][0])
                pulse['expectedPwm'] = 0  # Must not modify the registered command.
                if isinstance(decision, Exception):
                    raise decision
                return decision
            def guard(active_camera, pulse):
                prepared.append(clock.monotonic())
                return verify('armed', armed, active_camera, pulse)
            def final_guard(active_camera, pulse):
                if send == 'check_age':
                    decision = clock.monotonic() - prepared[-1] <= .69
                else:
                    decision = send
                return verify('before_send', decision, active_camera, pulse)
            out = root/'.local/run'
            argv = ['run', '--onsite', '--plan', str(path), '--helper', str(helper),
                    '--confirm-plan-sha256', plan_digest(p), '--output-dir', str(out)]
            with patch.object(cli, 'ROOT', root), patch.dict('os.environ', {'MOTIONBRAIN_HTTP_TOKEN':'test'}), \
                 patch('learning.action_recorder.ActionRecorder', return_value=camera), \
                 patch('learning.supervised_transport.SequencePort', side_effect=port_factory), \
                 patch.object(cli, 'SupervisedCollection', side_effect=lambda *a, **kw:
                              SupervisedCollection(*a, **kw, clock=clock)), contextlib.redirect_stdout(io.StringIO()):
                rc = cli.main(argv, verify_before_run=guard, verify_before_send=final_guard)
            report = json.loads((out/'report.json').read_bytes())
            ran = armed is True and (send is True or (send == 'check_age' and intent_delay <= .69))
            self.assertEqual(phases, ['armed', 'intent_saved', 'before_send'] if armed is True else ['armed'])
            self.assertEqual(rc, 0 if ran else 2)
            self.assertEqual(report['trials'][0]['status'], 'executed' if ran else 'not_dispatched')
            self.assertEqual(sum(body == {'action':'run'} for _, body in device.requests), int(ran))
            self.assertIn(('/command', {'cmd':'stop'}), device.requests)
            self.assertFalse(device.queue or any(device.speeds.values()))
            self.assertTrue(report['finalIdleOffVerified'])
            self.assertEqual(report['plan'], p)

    def test_in_process_verifier_vetoes_before_run_and_keeps_native_cleanup(self):
        for decision in (True, False, None, 1, ValueError('camera_changed')):
            with self.subTest(phase='armed', decision=decision):
                self.run_guarded_block(decision, True)
            with self.subTest(phase='before_send', decision=decision):
                self.run_guarded_block(True, decision)

    def test_expired_observation_after_durable_intent_never_sends_run(self):
        self.run_guarded_block(True, 'check_age', intent_delay=2)
        self.run_guarded_block(True, 'check_age', intent_delay=.25)

    def test_validation_has_no_capture_or_http(self):
        with tempfile.TemporaryDirectory() as t:
            helper=Path(t)/'helper';helper.write_bytes(b'test helper');p=plan();p['helperSha256']=hashlib.sha256(helper.read_bytes()).hexdigest()
            path=Path(t)/'plan.json';path.write_text(json.dumps(p))
            with patch('subprocess.Popen') as capture,patch('urllib.request.OpenerDirector.open') as http,contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(cli.main(['validate','--plan',str(path),'--helper',str(helper)]),0)
            capture.assert_not_called();http.assert_not_called()
    def test_single_use_session_and_pending_blocked_before_device(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t);(root/'.local').mkdir();p=plan();clock=Clock();camera=Camera(clock);port=Port(clock)
            args=argparse.Namespace(onsite=True,confirm_plan_sha256=plan_digest(p),output_dir=root/'.local/run1',helper=root/'helper')
            factory=lambda p,c,port,s:SupervisedCollection(p,c,port,s,clock=clock)
            with patch.object(cli,'ROOT',root),patch.dict('os.environ',{'MOTIONBRAIN_HTTP_TOKEN':'test-token'}),patch('learning.action_recorder.ActionRecorder',return_value=camera) as ctor,patch('learning.supervised_transport.SequencePort',return_value=port),patch.object(cli,'SupervisedCollection',side_effect=factory),contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(cli.run(args,p),0);self.assertEqual(port.executions,3)
                args.output_dir=root/'.local/run2'
                with self.assertRaisesRegex(ValueError,'session_already_consumed'):cli.run(args,p)
                self.assertEqual(ctor.call_count,1)
                db=sqlite3.connect(root/'.local/visual-actions/controller-commands.sqlite')
                db.execute("INSERT INTO supervised_blocks VALUES ('crashed','hash','path','pending',NULL)");db.commit();db.close()
                p['sessionId']='next';p['camera']['sessionId']='next';args.confirm_plan_sha256=plan_digest(p)
                with self.assertRaisesRegex(ValueError,'interrupted_block'):cli.run(args,p)
                self.assertEqual(ctor.call_count,1)
    def test_execute_confirmation_and_private_destination(self):
        p=plan();args=argparse.Namespace(onsite=False,confirm_plan_sha256=plan_digest(p))
        with self.assertRaisesRegex(ValueError,'attended_plan'):cli.run(args,p)
        with self.assertRaisesRegex(ValueError,'private_artifact'):cli.private_path(Path('/tmp/not-private'))

if __name__=='__main__':unittest.main()

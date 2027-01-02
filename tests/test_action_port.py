"""Loopback HTTP contract checks, never a controller or deployed service."""
import http.client
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from learning.action_port import BoundedActionHTTP, _ActionConnection
from learning.action_execution import BoundedActionExecutor
from learning.device_adapter import DeviceReadError
from tests.test_action_execution import FakeClock, FakePort, limits, request

TOKEN="local-fixture-not-a-device-token"


def status():
    return dict(state="ARMED",sensor=dict(connected=True,imuOk=True,faultLatched=False,blocked=False,simulated=False),
                teleop=dict(controlActive=False,deadman=False),
                motors={f'M{i}':dict(speed=0,enabled=False) for i in range(1,6)},
                shoulderAngle=dict(available=True,sensorConnected=True,sensorFresh=True,sensorReady=True,
                                   active=False,ageMs=5,angleDeg=234,softMinDeg=230,softMaxDeg=245))


class ClosePreflightTest(unittest.TestCase):
    def test_last_slot_is_reserved_unless_firmware_rules_out_a_pending_release(self):
        from learning.action_execution import SEQUENCE_V2
        from tests.test_m3_sequence_maintenance import evidence, proposal

        port = BoundedActionHTTP('http://unused.invalid', token_provider=lambda: TOKEN, writes_enabled=True,
                                 required_profile=SEQUENCE_V2, allow_rolled_history=True)
        data = evidence()
        port.reader = Mock()
        port.reader.status.return_value = status()
        port.reader.outputs.return_value = data['outputs']
        port.transport.get = Mock(return_value=(dict(status=200, json=dict(data['initialStatus'], state='ARMED')), None))
        port.opener.open = Mock(side_effect=AssertionError('no HTTP submission'))
        move = proposal()['action']
        release = dict(move, motor=1, pwm=153, durationMs=1500)
        cap = dict(data['capability'], recordCount=31)
        for change in ({}, dict(releasePending=True), dict(releasePending=0), dict(releasePending=None)):
            port.reader.capability.return_value = dict(cap, **change)
            for action in (move, dict(release, durationMs=1000), dict(release, pwm=178)):
                with self.assertRaisesRegex(DeviceReadError, 'gripper_release_slot_reserved'):
                    port.preflight(action)
                with self.assertRaises(DeviceReadError):
                    port.submit(action)
        port.reader.status.assert_not_called()
        port.reader.capability.return_value = dict(cap, releasePending=True)
        self.assertEqual(port.preflight(release)['verifiedOffSequence'], 5)
        port.reader.capability.return_value = dict(cap, releasePending=False)
        self.assertEqual(port.preflight(move)['verifiedOffSequence'], 5)
        port.opener.open.assert_not_called()

    def test_only_v2_close_requires_the_advertised_marker(self):
        from learning.action_execution import SEQUENCE_V2, V2_CLOSE_PREFIX
        from tests.test_m3_sequence_maintenance import BOOT, evidence

        action = dict(request(V2_CLOSE_PREFIX+'a'*24), bootId=BOOT, pwm=-153, durationMs=1500)
        port = BoundedActionHTTP('http://unused.invalid', token_provider=lambda: TOKEN, writes_enabled=True,
                                 required_profile=SEQUENCE_V2, allow_rolled_history=True)
        data = evidence()
        port.reader = Mock()
        port.reader.status.return_value = status()
        port.reader.outputs.return_value = data['outputs']
        port.transport.get = Mock(return_value=(dict(status=200, json=dict(data['initialStatus'], state='ARMED')), None))
        port.opener.open = Mock(side_effect=AssertionError('no HTTP submission'))
        for changes in ({}, dict(graspClose='c105e002'), dict(graspClose=True),
                        dict(graspClose='c105e001', profile='dual_view_sequence_v1')):
            port.reader.capability.return_value = dict(data['capability'], **changes)
            with self.subTest(changes=changes), self.assertRaisesRegex(DeviceReadError, 'grasp_close_unavailable'):
                port.preflight(action)
            with self.assertRaises(DeviceReadError):
                port.submit(action)
        port.reader.status.assert_not_called()
        port.reader.capability.return_value = dict(data['capability'], graspClose='c105e001', recordCount=31)
        with self.assertRaisesRegex(DeviceReadError, 'no_gripper_release_slot'):
            port.preflight(action)
        for pending in (True, 0, None):
            port.reader.capability.return_value.update(recordCount=30, releasePending=pending)
            with self.assertRaisesRegex(DeviceReadError, 'previous_gripper_release_pending'):
                port.preflight(action)
        port.reader.status.assert_not_called()
        port.reader.capability.return_value = dict(data['capability'], graspClose='c105e001')
        self.assertEqual(port.preflight(action)['verifiedOffSequence'], 5)
        full = dict(action, commandId='seq-v2-c105e0ff'+'c'*24, pwm=-255)
        with self.assertRaisesRegex(DeviceReadError, 'grasp_pwm_unavailable'):
            port.preflight(full)
        port.reader.capability.return_value.update(graspPwm='c105e0ff')
        with self.assertRaisesRegex(DeviceReadError, 'full_scale_pwm_unavailable'):
            port.preflight(full)
        port.reader.capability.return_value.update(fullScalePwm=255)
        self.assertEqual(port.preflight(full)['verifiedOffSequence'], 5)
        ramp = dict(action, commandId='seq-v2-c105e002'+'a'*24)
        with self.assertRaisesRegex(DeviceReadError, 'grasp_ramp_unavailable'):
            port.preflight(ramp)
        port.reader.capability.return_value.update(graspRamp='c105e002')
        self.assertEqual(port.preflight(ramp)['verifiedOffSequence'], 5)
        port.reader.capability.return_value.update(recordCount=31)
        with self.assertRaisesRegex(DeviceReadError, 'no_gripper_release_slot'):
            port.preflight(ramp)
        port.reader.capability.return_value = data['capability']
        with self.assertRaises(DeviceReadError):
            port.preflight(action)
        with self.assertRaises(DeviceReadError):
            port.submit(action)
        opened = dict(action, commandId='seq-v2-'+'b'*32, pwm=153)
        self.assertEqual(port.preflight(opened)['verifiedOffSequence'], 5)
        port.opener.open.assert_not_called()


class ActionWriteTest(unittest.TestCase):
    @staticmethod
    def writes(connection, path, body, **options):
        client = connection('unused.invalid')
        client.sock = Mock()
        client.request('POST', path, body=body, headers={'Content-Type': 'application/x-www-form-urlencoded'},
                       **options)
        return [call.args[0] for call in client.sock.sendall.call_args_list]

    def test_single_write_matches_stdlib_wire_including_form_boundaries(self):
        for path in ('/actions', '/actions/stop', '/actions/cancel', '/command'):
            for body in (b'cmd=disarm', b'bootId=a&commandId=b%2Fc', b'x' * 1024):
                with self.subTest(path=path, size=len(body)):
                    expected = self.writes(http.client.HTTPConnection, path, body)
                    self.assertEqual(self.writes(_ActionConnection, path, body), [b''.join(expected)])
        for body, opts in [(b'x' * 1025, {}), ([b'a', b'b'], {'encode_chunked': True})]:
            self.assertEqual(self.writes(_ActionConnection, '/actions', body, **opts),
                             self.writes(http.client.HTTPConnection, '/actions', body, **opts))

    def test_failed_write_never_replayed(self):
        port = BoundedActionHTTP('http://unused.invalid', writes_enabled=True)
        with patch.object(_ActionConnection, 'send', side_effect=OSError('partial')) as send:
            with self.assertRaisesRegex(DeviceReadError, 'bounded_post_unverified'):
                port._post(port._request('/actions/cancel', {'commandId': 'test'}, TOKEN))
            self.assertEqual(send.call_count, 1)
            self.assertTrue(send.call_args.args[0].endswith(b'\r\n\r\ncommandId=test'))


class ActionHTTPTest(unittest.TestCase):
    def setUp(self):
        self.clock=FakeClock();self.fake=FakePort(self.clock)
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.requests=[];self.redirect=False;self.bad_json=False;self.enabled=True;self.state=status()
        self.baseline = self.fake.log('a'*32, [])
        self.collection = dict(schemaVersion='collection.v1',state='ARMED',motorEnabled=False,
            motors=self.state['motors'],outputProof=dict(schemaVersion='driver_cursor.v1',
                bootId='a'*32,stable=True,sequenceBefore=0,sequenceAfter=0))
        outer=self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self,*args):pass
            def send(self,value,code=200):
                data=(b'{"accepted":true,"accepted":false}' if outer.bad_json else json.dumps(value).encode())
                self.send_response(code);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)))
                self.end_headers();self.wfile.write(data)
            def do_GET(self):
                path=urllib.parse.urlsplit(self.path);q=dict(urllib.parse.parse_qsl(path.query))
                outer.requests.append(('GET',self.path,{}))
                if path.path=='/status':self.send(outer.state)
                elif path.path=='/collection_status':self.send(outer.collection)
                elif path.path=='/actions' and not q:
                    self.send(dict(schemaVersion='motionbrain.bounded_action.v1',clockDomain='controller_boot_millis',
                                   bootId='a'*32,enabled=outer.enabled,active=False,recordCount=0,recordCapacity=32))
                elif path.path=='/actions':
                    self.send(outer.fake.lookup(request(q['commandId'])))
                elif path.path=='/action_outputs':
                    self.send(outer.fake.outputs() if outer.fake.last_record else outer.baseline)
                else:self.send({},404)
            def do_POST(self):
                payload=dict(urllib.parse.parse_qsl(self.rfile.read(int(self.headers.get('Content-Length',0))).decode()))
                outer.requests.append(('POST',self.path,dict(self.headers)))
                if outer.redirect:
                    self.send_response(307);self.send_header('Location','/other');self.end_headers();return
                if self.headers.get('X-MotionBrain-Token')!=TOKEN or self.headers.get('X-MotionBrain')!='1':self.send({},403);return
                if self.path=='/actions':
                    r={k:(int(v) if k in ('motor','pwm','durationMs','percent') else float(v) if k=='targetDegrees' else v) for k,v in payload.items()}
                    self.send(outer.fake.submit(r))
                elif self.path=='/actions/cancel':self.send(outer.fake.cancel(request(payload['commandId'])))
                else:self.send({},404)
        self.server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.addCleanup(self.server.server_close);self.addCleanup(lambda:self.thread.join(timeout=2));self.addCleanup(self.server.shutdown)
        self.url=f'http://127.0.0.1:{self.server.server_port}'
    def port(self,enabled=True,**kwargs):
        return BoundedActionHTTP(self.url,clock=self.clock,writes_enabled=enabled,token_provider=lambda:TOKEN,**kwargs)
    def test_pilot_requires_advertised_firmware_profile_before_post(self):
        port=self.port(required_profile='m2_up_pwm180_ms1500')
        with self.assertRaises(DeviceReadError):port.preflight(request())
        self.assertFalse(any(m=='POST' for m,_,_ in self.requests))

    def test_total_deadline_interrupts_dripping_post_and_all_read_paths(self):
        port=self.port(timeout=.05,total_deadline=True)
        def drip(*args,**kwargs):
            for _ in range(100):time.sleep(.01)
            return {}
        response=Mock();response.__enter__=Mock(return_value=response);response.__exit__=Mock(return_value=False)
        response.read.side_effect=drip;port.opener.open=Mock(return_value=response)
        started=time.monotonic()
        with self.assertRaises(DeviceReadError):port._post(port._request('/actions',request(),TOKEN))
        self.assertLess(time.monotonic()-started,.4)
        for name,call in [('lookup_action',lambda:port.lookup(request())),('outputs',port.outputs),('capability',lambda:port.preflight(request()))]:
            setattr(port.reader,name,drip);started=time.monotonic()
            with self.subTest(name=name),self.assertRaises(TimeoutError):call()
            self.assertLess(time.monotonic()-started,.4)

    def test_default_disabled_rejects_all_writes_without_http(self):
        port=BoundedActionHTTP(self.url,token_provider=lambda:TOKEN)
        for call in (port.preflight,port.submit,port.cancel):
            with self.assertRaises(DeviceReadError):call(request())
        self.assertEqual(self.requests,[])
    def test_controller_disabled_idle_and_missing_safety_refuse(self):
        port=self.port()
        self.enabled=False
        with self.assertRaises(DeviceReadError):port.preflight(request())
        self.enabled=True
        for mutation in [lambda s:s.update(state='IDLE'),lambda s:s['sensor'].pop('blocked'),
                         lambda s:s['motors']['M1'].update(speed=1),lambda s:s['teleop'].update(deadman=True)]:
            self.state=status();mutation(self.state)
            with self.assertRaises(DeviceReadError):port.preflight(request())
        self.assertFalse(any(m=='POST' for m,_,_ in self.requests))
    def test_depth_grid_refuses_legacy_v2_before_any_output(self):
        from learning.action_execution import SEQUENCE_V2
        port = self.port(required_profile=SEQUENCE_V2, allow_rolled_history=True)
        port.reader.capability = Mock(return_value=dict(profile=SEQUENCE_V2, shoulderSpeedBinding=True))
        action = dict(request(), commandId='auto-m4-204-d3e970a1'+'a'*24, kind='shoulder',
                      motor=4, pwm=0, targetDegrees=216, percent=75, durationMs=1500)
        with self.assertRaisesRegex(DeviceReadError, 'depth_descent_grid_unavailable'):
            port.preflight(action)
        self.assertEqual(self.requests, [])

    def test_lower_grid_refuses_legacy_capability_and_off_grid_before_post(self):
        from learning.action_execution import SEQUENCE_V2
        port = self.port(required_profile=SEQUENCE_V2, allow_rolled_history=True)
        action = dict(request(), commandId='auto-m4-204-d3e970a1'+'a'*24, kind='shoulder',
                      motor=4, pwm=0, percent=75, durationMs=1500)
        cap = dict(profile=SEQUENCE_V2, shoulderSpeedBinding=True, depthDescentGrid='d3e970a1')
        port.reader.capability = Mock(return_value=cap)
        for target, minimum in [(213.625,None),(214.375,1716),(210.375,1684),(213.5625,1684)]:
            cap['depthDescentMinEighths'] = minimum
            with self.assertRaisesRegex(DeviceReadError, 'depth_descent_grid_unavailable'):
                port.preflight(dict(action,targetDegrees=target))
        self.assertEqual(self.requests, [])

    def test_pre_v2_firmware_rejects_new_shoulder_range_before_post(self):
        from learning.action_execution import SEQUENCE_PROFILE
        for profile in ('dual_view_timer_v1', SEQUENCE_PROFILE):
            port = self.port(required_profile=profile, allow_rolled_history=True)
            port.reader.capability = Mock(return_value=dict(profile=profile, shoulderSpeedBinding=True))
            for cid, percent in [('generic', 1), ('auto-m4-255-'+'f'*32, 60)]:
                action = dict(request(), commandId=cid, kind='shoulder', motor=4, pwm=0,
                              targetDegrees=213.25, percent=percent, durationMs=1500)
                with self.assertRaisesRegex(DeviceReadError, 'legacy_shoulder_percent_unavailable'):
                    port.preflight(action)
                with self.assertRaisesRegex(DeviceReadError, 'matching_preflight_required'):
                    port.submit(action)
        self.assertFalse(self.requests)

    def test_v2_m4_preflight_requires_matching_grid_and_device_speed_before_post(self):
        from learning.action_execution import SEQUENCE_V2
        port = self.port(required_profile=SEQUENCE_V2, allow_rolled_history=True)
        cap = dict(port.reader.capability(), profile=SEQUENCE_V2, shoulderSpeedBinding=True,
                   depthDescentGrid='d3e970a1', depthDescentMinEighths=1684, stopOverrun=False,
                   sequenceLocked=False, stopReserveMs=100, shoulderDownCutoffMs=650)
        port.reader.capability = Mock(return_value=cap)
        self.state['shoulderAngle'].update(softMinDeg=121., angleDeg=214.)
        self.collection['shoulderAngle'] = self.state['shoulderAngle'].copy()
        for speed, percent, wrong in [(255, 60, 204), (204, 75, 255)]:
            action = dict(request(), commandId=f'auto-m4-{speed}-d3e970a1'+'a'*24, kind='shoulder',
                          motor=4, pwm=0, targetDegrees=213.25, percent=percent, durationMs=1500)
            self.state['shoulderAngle']['motorDefaultSpeed'] = speed
            cap.pop('fullScalePwm', None)
            if speed == 204:
                cap['fullScalePwm'] = 255
            with self.assertRaisesRegex(DeviceReadError, 'shoulder_scale_unavailable'):
                port.preflight(action)
            cap.pop('fullScalePwm', None)
            if speed == 255:
                cap['fullScalePwm'] = 255
            port.preflight(action)
            self.assertTrue(port.m4_preflight_evidence['verified'])
            self.state['shoulderAngle']['motorDefaultSpeed'] = wrong
            with self.assertRaisesRegex(DeviceReadError, 'shoulder_default_speed_changed'):
                port.preflight(action)
            with self.assertRaisesRegex(DeviceReadError, 'matching_preflight_required'):
                port.submit(action)
            with self.assertRaisesRegex(DeviceReadError, 'depth_descent_grid_unavailable'):
                port.preflight(dict(action, targetDegrees=213.3125))
        self.assertFalse(any(method=='POST' for method, _, _ in self.requests))

    def test_m4_age_and_soft_range_require_verified_status(self):
        port=self.port();r={**request(), 'kind':'shoulder','motor':4,'pwm':0,'targetDegrees':234.25,'percent':75}
        port.preflight(r)
        self.state['shoulderAngle']['ageMs']=21
        with self.assertRaises(DeviceReadError):port.preflight(r)
        self.state=status()
        with self.assertRaises(DeviceReadError):port.preflight({**r,'targetDegrees':250})
        self.state['shoulderAngle']['angleDeg']=229.9
        with self.assertRaisesRegex(DeviceReadError, 'm4_state_unverified'):
            port.preflight(r)
    def test_exact_post_then_result_and_output_collection_no_token_in_journal(self):
        port=self.port();path=Path(self.temp.name)/'journal.sqlite'
        core=BoundedActionExecutor(path,port,limits(),clock=self.clock);self.addCleanup(core.close)
        core.propose(request());result=core.confirm('first',confirmed_request=request(),dispatch_guard=lambda r:None)
        self.assertEqual(result['executionState'],'known_terminal',result)
        posts=[r for r in self.requests if r[0]=='POST']
        self.assertEqual(len(posts),1);self.assertEqual(posts[0][1],'/actions')
        self.assertEqual(posts[0][2]['X-Motionbrain-Token'],TOKEN)
        self.assertNotIn(TOKEN,json.dumps(core.journal.records()))
        self.assertNotIn(TOKEN,path.read_bytes().decode(errors='replace'))

    def prepare_rolled_history(self):
        entries = [dict(sequence=seq, actionOrdinal=0, motor=1, pwm=0, atMs=0, reason='driver_write')
                   for seq in range(188, 316)]
        self.baseline.update(dropped=187, entries=entries)
        self.collection['outputProof'].update(sequenceBefore=315, sequenceAfter=315)
        self.fake.first_sequence = 316
        action_outputs = self.fake.outputs

        def rolled_outputs():
            result = action_outputs()
            result['dropped'] = 189
            result['entries'] = entries[2:] + result['entries']
            return result

        self.fake.outputs = rolled_outputs

    def test_rolled_history_still_proves_the_entire_new_action(self):
        self.prepare_rolled_history()
        with self.assertRaisesRegex(DeviceReadError, 'output_history_dropped'):
            self.port().preflight(request())
        port = self.port(allow_rolled_history=True)
        core = BoundedActionExecutor(Path(self.temp.name)/'rolled.sqlite',port,limits(),clock=self.clock)
        self.addCleanup(core.close)
        core.propose(request())
        result = core.confirm('first',confirmed_request=request(),dispatch_guard=lambda _:None)
        self.assertEqual(result['executionState'],'known_terminal',result)
        log = result['action']['outputLog']
        self.assertEqual([e['sequence'] for e in log['entries']], [316, 317])
        self.assertEqual((log['dropped'], log['historicalDropped']), (0, 189))

    def test_rolled_history_needs_a_matching_stable_off_cursor(self):
        self.prepare_rolled_history()
        port = self.port(allow_rolled_history=True)
        for mutation in ({'sequenceAfter':316}, {'stable':False}, {'bootId':'b'*32}):
            with self.subTest(mutation=mutation):
                proof = self.collection['outputProof']
                prior = proof.copy()
                proof.update(mutation)
                with self.assertRaisesRegex(DeviceReadError, 'off_output_cursor_unverified'):
                    port.preflight(request())
                proof.update(prior)
        self.assertFalse(any(method=='POST' for method,_,_ in self.requests))

    def test_rolled_history_does_not_accept_a_missing_action_write(self):
        self.prepare_rolled_history()
        exact_outputs = self.fake.outputs
        def overwritten_outputs():
            result = exact_outputs()
            result.update(dropped=316, entries=result['entries'][-1:])
            return result
        self.fake.outputs = overwritten_outputs
        port = self.port(allow_rolled_history=True)
        core = BoundedActionExecutor(Path(self.temp.name)/'gap.sqlite',port,limits(),clock=self.clock)
        self.addCleanup(core.close)
        core.propose(request())
        result = core.confirm('first',confirmed_request=request(),dispatch_guard=lambda _:None)
        self.assertEqual(result['executionState'],'outcome_unknown',result)
        self.assertEqual(result['outputBaseline'], {'verifiedOffSequence':315,'dropped':187})
    def test_redirect_never_forwards_credentials_or_request(self):
        port=self.port();port.preflight(request());self.redirect=True
        with self.assertRaises(DeviceReadError):port.submit(request())
        self.assertEqual([p for m,p,_ in self.requests if m=='POST'],['/actions'])
    def test_malformed_json_and_missing_token_fail_without_retry(self):
        port=self.port();port.preflight(request());self.requests.clear();self.bad_json=True
        with self.assertRaises(DeviceReadError):port.submit(request())
        self.assertEqual(len(self.requests),1)
        port.token_provider=lambda:None
        with self.assertRaises(DeviceReadError):port.preflight(request())
        self.assertEqual(len(self.requests),1)
    def test_slow_credentials_expire_before_guard_without_any_post(self):
        port=self.port()
        def slow_token():
            self.clock.sleep(21)
            return TOKEN
        port.token_provider=slow_token
        core=BoundedActionExecutor(Path(self.temp.name)/'slow.sqlite',port,limits(),clock=self.clock)
        self.addCleanup(core.close)
        core.propose(request());guards=[]
        result=core.confirm('first',confirmed_request=request(),dispatch_guard=lambda r:guards.append(r))
        self.assertEqual(result['executionState'],'not_sent')
        self.assertFalse(guards)
        self.assertFalse(any(m=='POST' for m,_,_ in self.requests))
    def test_submit_and_cancel_reuse_prepared_auth_and_submit_is_single_use(self):
        port=self.port();calls=[]
        def token():
            calls.append(1)
            return TOKEN
        port.token_provider=token;port.preflight(request())
        port.submit(request());port.cancel(request())
        with self.assertRaises(DeviceReadError):port.submit(request())
        self.assertEqual(calls,[1])
        self.assertEqual([p for m,p,_ in self.requests if m=='POST'],['/actions','/actions/cancel'])
    def test_wrong_controller_boot_never_posts(self):
        with self.assertRaises(DeviceReadError):self.port().preflight({**request(),'bootId':'b'*32})
        self.assertFalse(any(m=='POST' for m,_,_ in self.requests))


if __name__=='__main__':unittest.main()

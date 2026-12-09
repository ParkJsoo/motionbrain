"""원본 파일과 가상 HTTP를 사용하는 감독 단발 검사. 네트워크 연결은 차단한다."""
from copy import deepcopy
from hashlib import sha256
import json
from threading import RLock
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from learning import wrist_a550_dispatch as r1
from learning.artifacts import ArtifactStore
from learning.supervised_collection import SupervisedCollection, plan_digest
from learning.supervised_transport import SequencePort
from tests import test_wrist_idle_observation as fixtures
from tests.test_supervised_collection import Camera
from tests.test_supervised_transport import pulse


class Recorder(Camera):
    def __init__(self, clock, plan, root):
        super().__init__(clock)
        self.plan, self.host_clock_id = deepcopy(plan), plan['sessionId']
        self.root, self.lock = root, RLock()
        self.ingress = ArtifactStore(root/'host-ingress')
        self.change = 0

    def push(self, ext):
        i = len(self.frames)
        stamp = self.clock.monotonic()
        self.clock.sleep(.03)
        stem = f'frame-{i:04d}'
        sid = f'{self.host_clock_id}:{i}'
        raw = bytes([50, 50, 3+i+self.change, 255])
        image = sha256(raw).hexdigest()
        pixels = sha256(raw*(1920*1080)).hexdigest()
        meta = json.dumps(dict(ext, sourceFrameId=sid, sessionId=self.host_clock_id,
                               imageSha256=image, pixelSha256=pixels)).encode()
        f = dict(frameIndex=i, frameId=sid, metadataFile=stem+'.json', imageFile=stem+'.bgra.lzbitmap',
                 metadataSha256=sha256(meta).hexdigest(), imageSha256=image, pixelSha256=pixels,
                 width=1920, height=1080, rawByteLength=1920*1080*4, qualityFlags=[],
                 sourceEarliest=stamp, sourceLatest=stamp+.01, stdoutReadAt=stamp+.02)
        (self.root/f['metadataFile']).write_bytes(meta)
        (self.root/f['imageFile']).write_bytes(raw)
        self.ingress.write_json(f'{i:04d}.json', f)
        self.frames.append(f)

    def close(self):
        summary = dict(super().close(), reason=None, terminalStatus='partial', frames=deepcopy(self.frames),
                       recordedFrames=len(self.frames), clockBridge=dict(hostClockId=self.host_clock_id))
        self.ingress.write_json('recording-summary.json', summary)
        return summary


class DispatchTests(unittest.TestCase):
    def setUp(self):
        f = self.f = fixtures.IdleTimingTests()
        self.addCleanup(f.doCleanups)
        f.setUp()
        self.clock, self.device = f.clock, f.device
        self.clock.now = 300.
        self.anchor = f.root/'off-proof.json'
        self.anchor.write_text(json.dumps(dict(boot=self.device.boot, cameraBoot=f.camera.boot, error=None,
                                      before=dict(cursor=5, t=291.), after=dict(cursor=5, t=292.))))
        f.ref['sceneSha256'] = sha256(self.anchor.read_bytes()).hexdigest()
        f.policy.observe.return_value.update(sy=-35.)
        self.enterContext(patch.object(r1.WristRegistration, '__init__',
            new=lambda obj, ref, bg: setattr(obj, 'digest', plan_digest(ref))))
        self.enterContext(patch.object(r1.WristRegistration, 'align', side_effect=lambda rgb:
            (rgb, dict(matrix=[[1., 0., 0.], [0., 1., 0.]]))))
        self.geometry = Mock(return_value=dict(sideGap=20, nx=2, nearMargins=[30, 25]))
        self.clear = Mock(return_value=True)
        self.gate = self.build()
        self.plan = self.gate.plan
        self.store = ArtifactStore(f.root/'output')
        self.rec = Recorder(self.clock, self.plan['camera'], self.store.root/'native-camera')
        self.port = SequencePort(self.plan['controllerUrl'], 'test-only', self.device.boot,
                                 self.store, clock=self.clock)
        self.port.opener = self.device
        factory = r1.GripperObservationSource

        def source(*args, **kwargs):
            return factory(*args, opener=self, **kwargs)

        self.enterContext(patch.object(r1, 'GripperObservationSource', side_effect=source))
        self.on_frame = lambda: None

    def build(self, previous=(('c'*32, 'd'*32),)):
        return r1.R1Dispatch(self.f.observer(), registration_proof=self.anchor, previous_boots=previous,
                             geometry=self.geometry, scene_clear=self.clear)

    def open(self, request, timeout):
        self.clock.sleep(.02)
        self.rec.push(self.f.ref['external'])
        self.on_frame()
        pixel = 125+len(self.rec.frames)*10
        self.f.camera.body = cv2.imencode('.jpg', np.full((240, 320, 3), pixel, np.uint8))[1].tobytes()
        return self.f.camera.open(request, timeout)

    def collect(self):
        self.gate.prepare()
        options = self.gate.callbacks(self.plan)
        self.block = SupervisedCollection(self.plan, self.rec, self.port, self.store, clock=self.clock, **options)
        self.report = self.block.run(plan_digest(self.plan))
        self.runs = self.device.requests.count(('/sequence', {'action': 'run'}))
        self.assertTrue(self.report['finalIdleOffVerified'])
        self.assertEqual(self.device.state, 'IDLE')
        self.assertFalse(any(self.device.speeds.values()))

    def held(self):
        self.collect()
        self.assertEqual(self.runs, 0)
        self.assertEqual(self.report['summary']['not_dispatched'], 1)
        self.assertFalse(self.port.may_have_run)
        self.assertEqual(self.gate.stage, 'held')
        with self.assertRaises(ValueError):
            self.gate._send(self.rec, self.plan['pulses'][0])

    def build_raise(self, sy=7):
        self.f.policy.observe.return_value.update(sx=47, sy=sy)
        anchor = self.f.observer()
        anchor._open()
        proof = anchor._capture_window()['proof']
        path = self.f.store.root/'off-proof.json'
        path.write_text(json.dumps(proof))
        self.f.ref['sceneSha256'] = sha256(path.read_bytes()).hexdigest()
        self.gate = r1.AStartRaise(self.f.observer(), registration_proof=path,
                                  previous_boots=[('c'*32, 'd'*32)], geometry=self.geometry, scene_clear=self.clear)
        self.f.pixel_offset = 9
        self.plan = self.gate.plan
        self.rec.plan = deepcopy(self.plan['camera'])
        self.rec.host_clock_id = self.plan['sessionId']

    def test_single_preparation_is_not_an_a550_trial(self):
        self.build_raise()
        self.assertEqual(self.plan['pulses'], [pulse(direction='up', percent=47, ms=740)])
        self.assertNotEqual(self.plan['sessionId'], 'R1-A550')
        self.collect()
        self.assertEqual(self.runs, 1, self.report['errors'])
        self.clock.sleep(.1)
        obs = self.f.observer()
        ring = obs._open()
        self.f.pixel_offset = 17
        original = self.f.policy.observe.return_value
        self.f.policy.observe.side_effect = lambda side, near: dict(
            original, sy=-20. if side.getpixel((0, 0))[0] > 15 else 7.)
        post = obs._capture_window()
        with patch.object(r1.AStartRaise, '_verify', wraps=r1.verify_raise_output) as verify:
            self.gate.verify_result(ring, obs, post)
        with self.assertRaisesRegex(ValueError, 'invalid_output_chain'):
            r1.verify_output(verify.call_args.args[0])
        with self.assertRaisesRegex(ValueError, 'wrong_start_pose'):
            r1.coordinates(post, self.f.ref, 'A')
        with self.assertRaisesRegex(ValueError, 'already_checked'):
            self.gate.prepare()

    def test_raise_wrong_origin(self):
        with self.assertRaisesRegex(ValueError, 'wrong_raise_origin'):
            self.build_raise(sy=-35)
        self.assertFalse(self.device.requests)

    def test_raise_changed_before_arm(self):
        self.build_raise()
        self.f.policy.observe.return_value.update(sy=3.)
        with self.assertRaisesRegex(ValueError, 'pose_changed'):
            self.gate.prepare()
        self.assertFalse(self.device.requests)

    def test_raise_changed_clearance_before_run(self):
        self.build_raise()
        self.on_frame = lambda: self.geometry.return_value.update(sideGap=14)
        self.held()

    def test_raise_freshness_at_send(self):
        self.build_raise()
        self.test_first_pair_expires_during_durable_run_intent()

    def test_single_run_and_separate_post_window(self):
        self.collect()
        self.assertEqual(self.runs, 1, self.report['errors'])
        # 첫 요청 하한은 OFF 경계와 같아 제외되고 다음 두 쌍이 사용된다.
        self.assertEqual(len(self.rec.frames), 3)
        self.assertEqual(self.report['summary']['measurementCandidates'], 1)
        self.assertFalse((self.store.root/'after-a550').exists())
        with self.assertRaises(ValueError):
            self.gate._send(self.rec, self.plan['pulses'][0])
        with self.assertRaises(ValueError):
            self.gate._guard(self.rec, self.plan['pulses'][0])
        with self.assertRaises(ValueError):
            self.gate.callbacks(self.plan)
        self.clock.sleep(.1)
        obs = self.f.observer()
        obs._open()
        original = self.f.policy.observe.return_value
        self.f.policy.observe.side_effect = lambda side, near: dict(original,
            sy=-12. if side.getpixel((0, 0))[0] > 15 else -35.)
        self.f.pixel_offset = 17
        post = obs._capture_window()
        ring = obs.states['ring']
        self.gate.verify_result(ring, obs, post)
        self.assertEqual(self.gate.stage, 'closed')
        self.assertTrue((self.f.store.root/'r1/after.json').is_file())

    def test_post_off_proof_must_match_sampled_time(self):
        self.collect()
        self.clock.sleep(.1)
        obs = self.f.observer()
        ring = obs._open()
        self.f.pixel_offset = 17
        post = obs._capture_window()
        post['proof']['after']['t'] += 1
        with self.assertRaisesRegex(ValueError, 'changed_post_state'):
            self.gate.verify_result(ring, obs, post)

    def test_post_cannot_hide_later_output(self):
        self.collect()
        self.clock.sleep(.1)
        self.device.append(2, 1)
        self.device.append(2, 0)
        obs = self.f.observer()
        ring = obs._open()
        self.f.pixel_offset = 17
        post = obs._capture_window()
        for key in ('before', 'after'):
            post['proof'][key]['cursor'] -= 2
        with self.assertRaisesRegex(ValueError, 'changed_post_state'):
            self.gate.verify_result(ring, obs, post)

    def test_post_window_cannot_reuse_originals(self):
        self.collect()
        self.clock.sleep(.1)
        obs = self.f.observer()
        ring = obs._open()
        post = obs._capture_window()
        with self.assertRaisesRegex(ValueError, 'reused_frame'):
            self.gate.verify_result(ring, obs, post)

    def test_dispatch_original_changed_after_recording(self):
        self.collect()
        self.assertEqual(self.runs, 1)
        (self.rec.root/self.rec.frames[-1]['imageFile']).write_bytes(b'changed')
        with self.assertRaisesRegex(ValueError, 'camera_asset_digest_changed'):
            self.gate.verify_result(None, None, None)

    def test_post_features_changed_after_capture(self):
        self.collect()
        self.clock.sleep(.1)
        obs = self.f.observer()
        ring = obs._open()
        self.f.pixel_offset = 17
        post = obs._capture_window()
        for row in post['rows']:
            row['features']['sy'] += 1
        with self.assertRaisesRegex(ValueError, 'changed_window'):
            self.gate.verify_result(ring, obs, post)

    def test_shared_boot_or_changed_registration_before_capture(self):
        for old in ((self.device.boot, 'c'*32), ('b'*32, self.f.camera.boot)):
            with self.assertRaisesRegex(ValueError, 'shared_boot'):
                self.build([old])
        self.anchor.write_bytes(b'{}')
        with self.assertRaisesRegex(ValueError, 'camera_asset_digest_changed'):
            self.build()
        self.f.capture.assert_not_called()

    def test_missing_previous_boot_evidence(self):
        for invalid in (iter(()), [(None, None)], [('x'*32, 'a'*32)], [('a'*32,)]):
            with self.assertRaisesRegex(ValueError, 'shared_boot'):
                self.build(invalid)
        self.f.capture.assert_not_called()

    def test_outside_a_blocks_before_arm_and_has_no_second_attempt(self):
        self.f.policy.observe.return_value.update(sy=0)
        with self.assertRaisesRegex(ValueError, 'wrong_start_pose'):
            self.gate.prepare()
        with self.assertRaisesRegex(ValueError, 'already_checked'):
            self.gate.prepare()
        self.assertEqual(self.device.requests, [])
        self.assertEqual(self.f.requests[-2:], ['/status', '/collection_status'])

    def test_changed_plan_denied_before_run(self):
        self.gate.prepare()
        plan = deepcopy(self.plan)
        plan['pulses'][0]['durationMs'] = 600
        with self.assertRaisesRegex(ValueError, 'changed_plan'):
            self.gate.callbacks(plan)
        with self.assertRaisesRegex(ValueError, 'not_ready'):
            self.gate.callbacks(self.plan)
        self.assertEqual(self.device.requests, [])

    def setup_report(self):
        plan = dict(self.plan, sessionId='separate-setup', camera=dict(self.plan['camera'], sessionId='separate-setup'),
                    pulses=[pulse(direction='up', percent=47, ms=550)])
        block = SupervisedCollection(plan, Camera(self.clock), self.port, self.store, clock=self.clock)
        report = block.run(plan_digest(plan))
        self.assertEqual(report['status'], 'completed')
        return report

    def test_preparation_must_match_independent_history(self):
        report = self.setup_report()
        ring = self.f.observer()._open()
        with self.assertRaisesRegex(ValueError, 'changed_registration_cursor'):
            r1._setup_history(self.gate.anchor, ring, [], self.plan, self.clock.now)
        wrong = deepcopy(ring)
        wrong['entries'][5]['atMs'] += 1
        with self.assertRaisesRegex(ValueError, 'setup_output_mismatch'):
            r1._setup_history(self.gate.anchor, wrong, [report], self.plan, self.clock.now)
        self.gate.prepare(setup_reports=[report])
        self.assertEqual(self.gate.stage, 'ready')

    def test_setup_stop_then_restart_or_another_ordinal_is_rejected(self):
        report = self.setup_report()
        ring = self.f.observer()._open()
        trace = report['trials'][0]['outputTrace']
        trace[0]['actionOrdinal'] = 1
        ring['entries'][5:] = deepcopy(trace)
        with self.assertRaisesRegex(ValueError, 'unexpected_setup_output'):
            r1._setup_history(self.gate.anchor, ring, [report], self.plan, self.clock.now)
        trace[0]['actionOrdinal'] = 0
        for pwm in (1, 0):
            trace.append(dict(trace[-1], sequence=trace[-1]['sequence']+1, motor=2, pwm=pwm))
        ring['entries'][5:] = deepcopy(trace)
        with self.assertRaisesRegex(ValueError, 'unexpected_setup_output'):
            r1._setup_history(self.gate.anchor, ring, [report], self.plan, self.clock.now)

    def test_onsite_refusal_consumes_binding(self):
        self.gate.prepare()
        self.clear.return_value = False
        with self.assertRaisesRegex(ValueError, 'scene_not_verified'):
            self.gate.callbacks(self.plan)
        self.assertEqual(self.gate.stage, 'held')
        self.assertEqual(self.device.requests, [])

    def test_rendered_scene_changed(self):
        self.rec.change = 100
        self.held()

    def test_original_changed(self):
        def change():
            f = self.rec.frames[-1]
            (self.rec.root/f['imageFile']).write_bytes(b'changed')
        self.on_frame = change
        self.held()

    def test_new_camera_boot(self):
        self.on_frame = lambda: setattr(self.f.camera, 'boot', 'e'*32)
        self.held()

    def test_latest_pair_does_not_replace_wrong_height(self):
        self.on_frame = lambda: self.f.policy.observe.return_value.update(sy=-16)
        self.held()
        self.assertEqual(len(self.rec.frames), 3)

    def test_geometry_hold(self):
        self.on_frame = lambda: self.geometry.return_value.update(nx=6)
        self.held()

    def test_operator_hold(self):
        self.clear.side_effect = lambda stage: stage != 'dispatch'
        self.held()

    def test_final_cursor_changed(self):
        def changed(path, payload):
            if path == '/collection_status' and self.clear.call_args.args == ('dispatch',):
                payload['outputProof']['sequenceAfter'] += 1
        self.f.change = changed
        self.held()

    def test_final_sensor_age_cannot_be_bool(self):
        def changed(path, payload):
            if path == '/collection_status' and self.clear.call_args.args == ('dispatch',):
                payload['sensor']['lastUpdateMs'] = False
        self.f.change = changed
        self.held()

    def test_camera_reboot_between_capture_and_last_off(self):
        def changed(phase):
            if phase == 'dispatch':
                self.f.camera.boot = 'd'*32
            return True
        self.clear.side_effect = changed
        self.held()

    def test_expiry_after_guard_before_dispatch_timestamp(self):
        now = self.clock.monotonic

        def delayed():
            if self.gate.stage == 'consumed' and self.clock.now < self.gate.expires:
                self.clock.now = self.gate.expires+.001
            return now()

        self.clock.monotonic = delayed
        self.collect()
        self.assertLess(self.gate.sent_check, self.gate.expires)
        self.assertIsNone(self.port.last_dispatch_before)
        self.assertFalse(self.port.may_have_run)
        self.assertEqual(self.runs, 0)
        self.assertEqual(self.report['summary']['not_dispatched'], 1)

    def test_first_pair_expires_during_durable_run_intent(self):
        write = self.store.write_json

        def delayed(path, value):
            receipt = write(path, value)
            if path.startswith('http-') and path.endswith('-intent.json') and value['payload'] == {'action': 'run'}:
                self.clock.now = self.gate.expires+.001
            return receipt

        self.store.write_json = delayed
        self.held()
        self.assertEqual(self.gate.sent_check, self.gate.expires+.001)

    def test_no_deadline_extension_for_final_off(self):
        def slow(phase):
            if phase == 'dispatch':
                self.clock.sleep(.7)
            return True
        self.clear.side_effect = slow
        self.held()
        self.assertFalse(hasattr(self.gate, 'sent_check'))

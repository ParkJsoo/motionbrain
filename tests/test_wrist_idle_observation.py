"""정지 캡처 원본과 가상 HTTP. 실물 장치와 네트워크는 사용하지 않는다."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import Mock, patch
from urllib.parse import urlsplit

import cv2
import numpy as np
from PIL import Image

from learning import wrist_idle_observation as idle
from learning.artifacts import ArtifactStore, StorageError, read_json_artifact
from learning.device_adapter import DeviceReadError
from learning.grasp_observation import GripperObservationSource
from learning.gripper_camera_dataset import POLICY
from learning.supervised_collection import plan_digest
from tests import test_wrist_after_a550 as a550
from tests.test_grasp_observation import Camera, SCENE
from tests.test_supervised_transport import Clock, Controller, Response
from tests.test_wrist_evaluation import reference


class IdleTimingTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.store = ArtifactStore(self.root/'trial')
        self.clock = Clock()
        self.device = Controller(self.clock)
        self.device.boot = 'b'*32
        self.device.angle = 200.
        self.camera = Camera(self.clock)
        self.bg = np.zeros((1080, 1920, 3), dtype=np.uint8)
        self.image = self.root/'pinned'
        self.image.write_bytes(b'pinned')
        digest = sha256(self.image.read_bytes()).hexdigest()
        self.ref = dict(reference(), firmwareSha256=digest, helperSha256=digest,
                        backgroundSha256=sha256(self.bg.tobytes()).hexdigest(),
                        nearIdentitySha256=plan_digest(dict(camera='gripper',
                            timestampSemantics='first_dma_buffer', observationPolicy=POLICY)))
        ext = self.ref['external']
        ext.update(videoRotationAngle=0, videoMirrored=False)
        self.plan = dict(external=ext, controllerUrl='http://controller.invalid', gripperUrl='http://cam.invalid',
                         controllerBootId=self.device.boot, gripperBootId=self.camera.boot,
                         helper=str(self.image), helperSha256=digest, maxAge=.69, maxSkew=.69, seconds=5,
                         responsePolicy=dict(sha256=self.ref['observerSha256']),
                         scene=dict(SCENE, physicalView=ext['viewConfigurationId']))
        self.policy = Mock(view_id=ext['viewConfigurationId'], calibrated_view=ext['viewConfigurationId'],
                           open_start_approach=True, approach_evaluation='close_coordinates')
        self.policy.observe.return_value = dict(sideBox=self.ref['box'], sx=50, sy=-15, nx=1, ny=34,
                                                gap=130, leftMargin=20, rightMargin=19)
        self.requests = []
        self.profile = idle.PROFILE
        self.delay = 0.
        self.intervals = (.1, .1)
        self.pixel_offset = 0
        self.before_close = lambda: None
        self.change = lambda path, payload: None
        self.enterContext(patch('socket.socket.connect', side_effect=AssertionError('offline')))
        self.enterContext(patch.object(idle.capture, 'load_policy', return_value=self.policy))
        self.enterContext(patch.object(idle.wo, 'load_policy', return_value=self.policy))
        self.enterContext(patch.object(idle.wo, '_background', return_value=[[1., 0, 0]]*3))
        self.decode = self.enterContext(patch.object(idle.capture, 'decode', side_effect=lambda data, size, digest:
                                        data * (size // 4)))
        self.capture = self.enterContext(patch.object(idle.capture, 'capture', side_effect=self.frames))

    def observer(self):
        observer = idle.WristObserver(self.store, plan=self.plan, reference=self.ref,
                                      background_rgb=self.bg, firmware=self.image, clock=self.clock)
        observer.transport.opener = self
        return observer

    def open(self, request, timeout):
        self.assertEqual(request.get_method(), 'GET')
        self.assertIsNone(request.data)
        path = urlsplit(request.full_url).path
        self.requests.append(path)
        self.clock.sleep(.005)
        if path == '/actions':
            value = dict(schemaVersion='motionbrain.bounded_action.v1', clockDomain='controller_boot_millis',
                         enabled=True, active=False, profile=self.profile, bootId=self.device.boot,
                         recordCount=0, recordCapacity=20)
        elif path == '/action_outputs':
            value = dict(bootId=self.device.boot, evidence='driver_write', clockDomain='controller_boot_millis',
                         dropped=0, entries=deepcopy(self.device.entries))
        elif path == '/status':
            value = dict(cameraBootId=self.camera.boot, hostname='motionbrain-cam', frameWidth=320, frameHeight=240)
        elif path == '/collection_status':
            seq = self.device.entries[-1]['sequence']
            value = dict(self.device.status(), schemaVersion='collection.v1', outputProof=dict(
                schemaVersion='driver_cursor.v1', stable=True, bootId=self.device.boot,
                sequenceBefore=seq, sequenceAfter=seq))
        else:
            self.fail(path)
        self.change(path, value)
        response = Response(value)
        response.code, response.headers = 200, {'Content-Type': 'application/json'}
        return response

    def frames(self, plan, folder, session, *, stopping, mailbox, allow_observation_stop, on_decoded_side):
        self.assertIs(allow_observation_stop, True)
        source = GripperObservationSource(plan['gripperUrl'], session, self.camera.boot, plan['scene'],
                                         ArtifactStore(folder/'gripper'), clock=self.clock, opener=self.camera)
        source.start(deadline=self.clock.now+1.)
        stream = ArtifactStore(folder/'external-stream'/'host-ingress')
        frames = []
        with (folder/'decisions.jsonl').open('x') as log:
            for i, interval in enumerate(self.intervals):
                self.assertFalse(stopping.is_set())
                self.clock.sleep(interval)
                self.camera.body = cv2.imencode('.jpg', np.full((240, 320, 3), i*100+self.pixel_offset, np.uint8))[1].tobytes()
                record = source.capture(deadline=self.clock.now+1.)
                begin = record['sourceEarliest']
                frame = dict(frameId=f'{session}:{i}', frameIndex=i, imageFile=f'frame-{i:04d}.bgra.lzbitmap',
                             metadataFile=f'frame-{i:04d}.json', sourceEarliest=begin, sourceLatest=begin+.01,
                             stdoutReadAt=begin+.02)
                side = Image.new('RGBA', (1920, 1080), (i+1+self.pixel_offset, 50, 50, 255))
                pixels = side.tobytes('raw', 'BGRA')
                frame.update(width=1920, height=1080, rawByteLength=len(pixels),
                             imageSha256=sha256(pixels[:4]).hexdigest(), pixelSha256=sha256(pixels).hexdigest())
                metadata = dict(plan['external'], sourceFrameId=frame['frameId'], sessionId=session,
                                imageSha256=frame['imageSha256'], pixelSha256=frame['pixelSha256'])
                raw = json.dumps(metadata).encode()
                frame['metadataSha256'] = sha256(raw).hexdigest()
                (stream.root.parent/frame['metadataFile']).write_bytes(raw)
                (stream.root.parent/frame['imageFile']).write_bytes(pixels[:4])
                frames.append(frame)
                stream.write_json(f'{i:04d}.json', frame)
                self.clock.sleep(.01)
                row = dict(frameId=frame['frameId'], nearFrameId=record['frame']['frameId'],
                           decidedAt=self.clock.now, extClock=dict(sourceEarliest=begin, sourceLatest=begin+.01,
                           availableAt=frame['stdoutReadAt']), nearClock=dict(sourceEarliest=begin,
                           sourceLatest=record['sourceLatest'], availableAt=record['persistedAt']))
                log.write(json.dumps(row)+'\n')
                log.flush()
                on_decoded_side(side, dict(row, imageSha256=frame['imageSha256']))
        self.before_close()
        source.close()
        stream.write_json('recording-summary.json', dict(status='partial', terminalStatus='partial', reason=None,
                          clockBridge=dict(hostClockId=session), frames=frames, recordedFrames=len(frames)))
        self.clock.sleep(self.delay)

    def run_probe(self):
        obs = self.observer()
        receipt = obs.measure_once()
        record = read_json_artifact(self.store.root, receipt)
        self.assertEqual(idle.replay(self.store.root, receipt, self.bg), record['result'])
        self.assertNotIn('decision', record['result'])
        self.assertFalse(any(record['result'][k] for k in ('trainingEligible', 'controlEligible', 'evaluationEligible')))
        self.assertFalse((self.store.root/'after-a550').exists())
        return obs, receipt, record['result']

    def test_read_only_originals_and_once(self):
        obs, _, result = self.run_probe()
        self.assertEqual(self.decode.call_count, 2)  # 저장 후 원본 재검산만 두 번 해독한다.
        self.assertTrue(result['fresh'])
        self.assertEqual(len(result['ageSeconds']), 2)
        self.assertAlmostEqual(result['ageSeconds'][0], .175)
        self.assertAlmostEqual(result['skewSeconds'][1], .02)
        self.assertEqual(len(self.camera.calls), 2)
        self.assertEqual(self.requests, ['/actions', '/action_outputs', '/status', '/collection_status',
                                         '/collection_status', '/collection_status', '/status', '/collection_status'])
        with self.assertRaises(StorageError):
            obs.measure_once()
        self.assertEqual(self.capture.call_count, 1)

    def test_first_jointly_fresh_window_frozen_before_recorder_closes(self):
        self.intervals = (.1, .7, .1)
        done = Event()
        original = idle._prepare

        def prepare(*args):
            result = original(*args)
            if args[-1] is not None:
                self.assertNotIn('after', result[0]['proof'])
                done.set()
            return result

        self.before_close = lambda: self.assertTrue(done.wait(3))
        with patch.object(idle, '_prepare', side_effect=prepare):
            obs, receipt, result = self.run_probe()
        record = read_json_artifact(self.store.root, receipt)
        self.assertTrue(result['fresh'])
        self.assertEqual([sid for sid, _ in record['window']['proof']['ids']],
                         [f'{obs.session}:1', f'{obs.session}:2'])
        self.assertEqual(len(self.camera.calls), 3)
        self.assertLessEqual(record['states']['verificationStartedAt'], record['states']['captureClosedAt'])
        # 앞선 두 쌍도 유효했다고 바꾸면 나중 두 쌍을 고른 기록은 인정할 수 없다.
        log = obs.folder/'decisions.jsonl'
        rows = list(map(json.loads, log.read_bytes().splitlines()))
        rows[0]['extClock'] = rows[1]['extClock']
        rows[0]['nearClock'] = rows[1]['nearClock']
        rows[0]['decidedAt'] = rows[1]['decidedAt']
        log.write_text(''.join(json.dumps(row)+'\n' for row in rows))
        with self.assertRaisesRegex(ValueError, 'wrong_selection'):
            idle.replay(self.store.root, receipt, self.bg)

    def test_no_jointly_fresh_window_still_checks_off(self):
        self.intervals = (.1, .7)
        with self.assertRaisesRegex(ValueError, 'missing_fresh_pair'):
            self.observer().measure_once()
        self.assertEqual(self.requests[-2:], ['/status', '/collection_status'])
        self.assertFalse((self.store.root/idle.RESULT).exists())

    def test_finished_work_cannot_override_closure_or_changed_originals(self):
        original = idle._prepare
        done = Event()

        def prepare(*args):
            result = original(*args)
            done.set()
            return result

        for fault in ('failed', 'summary', 'log', 'binding', 'near', 'side', 'interrupted'):
            with self.subTest(fault=fault), patch.object(idle, '_prepare', side_effect=prepare):
                done.clear()
                self.store = ArtifactStore(self.root/fault)
                obs = self.observer()

                def changed(*args, **kwargs):
                    self.frames(*args, **kwargs)
                    self.assertTrue(done.wait(3))
                    if fault == 'interrupted':
                        raise KeyboardInterrupt()
                    if fault in ('failed', 'summary'):
                        path = obs.folder/'external-stream/host-ingress/recording-summary.json'
                        data = json.loads(path.read_bytes())
                        if fault == 'failed':
                            data['terminalStatus'] = 'failed'
                        else:
                            data['frames'][0]['sourceEarliest'] += .001
                        path.write_text(json.dumps(data))
                    elif fault == 'log':
                        with (obs.folder/'decisions.jsonl').open('a') as log:
                            log.write('{"activeCommandId":"unexpected"}\n')
                    elif fault == 'binding':
                        path = obs.folder/'gripper/capture-0001/source-binding.json'
                        data = json.loads(path.read_bytes())
                        data['record']['persistedAt'] += .001
                        path.write_text(json.dumps(data))
                    elif fault == 'near':
                        (obs.folder/'gripper/capture-0001/esp32-frame.jpg').write_bytes(b'changed')
                    else:
                        (obs.folder/'external-stream/frame-0000.bgra.lzbitmap').write_bytes(b'changed')

                self.capture.side_effect = changed
                with self.assertRaises(KeyboardInterrupt if fault == 'interrupted' else ValueError):
                    obs.measure_once()
                self.assertEqual(self.requests[-2:], ['/status', '/collection_status'])
                self.assertFalse((self.store.root/idle.RESULT).exists())

    def test_live_reuse_rejects_changed_pixels_and_files(self):
        for fault in ('pixels', 'binding', 'metadata', 'image'):
            with self.subTest(fault=fault):
                self.store = ArtifactStore(self.root/fault)
                obs = self.observer()

                def changed(*args, on_decoded_side, **kwargs):
                    def submit(side, row):
                        if fault == 'binding':
                            row['imageSha256'] = '0'*64
                        on_decoded_side(side, row)
                        if fault == 'pixels':
                            side.putpixel((0, 0), (0, 0, 0, 0))
                    self.frames(*args, on_decoded_side=submit, **kwargs)
                    if fault in ('metadata', 'image'):
                        ext = '.json' if fault == 'metadata' else '.bgra.lzbitmap'
                        (obs.folder/'external-stream'/('frame-0000'+ext)).write_bytes(b'changed')

                self.capture.side_effect = changed
                with self.assertRaises(ValueError):
                    obs.measure_once()
                self.assertFalse((self.store.root/idle.RESULT).exists())
                self.assertEqual(self.requests[-2:], ['/status', '/collection_status'])
        self.decode.assert_not_called()

    def test_closure_and_final_read_count_at_boundary(self):
        self.delay = .514
        self.assertTrue(self.run_probe()[2]['fresh'])
        self.store = ArtifactStore(self.root/'delayed')
        self.delay = 0.
        def slow(path, value):
            if path == '/status' and len(self.camera.calls) == 4:
                self.clock.sleep(.516)
        self.change = slow
        result = self.run_probe()[2]
        self.assertFalse(result['fresh'])
        self.assertAlmostEqual(result['ageSeconds'][0], .691)
        self.assertAlmostEqual(result['finalCheckSeconds'], .526)

    def test_profile_or_firmware_mismatch_before_camera(self):
        self.profile = 'wrist_stage_trace_v1'
        with self.assertRaisesRegex(ValueError, 'incompatible_controller'):
            self.observer().measure_once()
        failure = json.loads((self.store.root/'idle-timing/failure.json').read_bytes())
        self.assertEqual(failure['states']['capability']['profile'], self.profile)
        self.image.write_bytes(b'changed')
        with self.assertRaisesRegex(ValueError, 'camera_asset_digest_changed'):
            self.observer()
        self.assertEqual(self.requests, ['/actions'])
        self.capture.assert_not_called()

    def test_unbound_camera_and_status_fail_closed(self):
        for i, (when, change) in enumerate((
            (3, lambda d: d.update(cameraBootId='new')),
            (4, lambda d: d['motors']['M3'].update(speed=1)),
            (5, lambda d: d['shoulderAngle'].update(sensorFresh=False)),
            (6, lambda d: d['outputProof'].update(stable=False)),
            (7, lambda d: d.update(frameWidth=640)),
            (8, lambda d: d['outputProof'].update(sequenceAfter=88)),
            (4, lambda d: d['shoulderAngle'].update(angleDeg=230.)),
            (8, lambda d: d['shoulderAngle'].update(angleDeg=230.)),
            (8, lambda d: d['teleop'].update(controlActive=True)),
            (8, lambda d: d['outputProof'].update(bootId='new')),
        )):
            with self.subTest(i=i):
                self.store = ArtifactStore(self.root/f'bad-{i}')
                self.requests.clear()
                self.change = lambda _, payload: change(payload) if len(self.requests) == when else None
                with self.assertRaises((ValueError, DeviceReadError)):
                    self.observer().measure_once()
                self.assertFalse((self.store.root/idle.RESULT).exists())
                self.assertTrue((self.store.root/'idle-timing/failure.json').exists())

    def test_capture_abort_still_checks_final_off(self):
        self.capture.side_effect = KeyboardInterrupt()
        with self.assertRaises(KeyboardInterrupt):
            self.observer().measure_once()
        self.assertEqual(self.requests[-2:], ['/status', '/collection_status'])
        self.assertTrue((self.store.root/'idle-timing/failure.json').exists())
        self.assertFalse((self.store.root/idle.RESULT).exists())

    def test_replay_requires_original_receipts_and_pixels(self):
        obs, receipt, _ = self.run_probe()
        for filename in ('decisions.jsonl', 'gripper/capture-0001/esp32-frame.jpg',
                         'gripper/capture-0001/source-binding.json', 'external-stream/host-ingress/0001.json',
                         'external-stream/host-ingress/recording-summary.json'):
            with self.subTest(filename=filename):
                path = obs.folder/filename
                raw = path.read_bytes()
                if filename == 'decisions.jsonl':
                    rows = list(map(json.loads, raw.splitlines()))
                    rows[0]['nearClock']['sourceEarliest'] -= .001
                    path.write_text('\n'.join(map(json.dumps, rows)))
                elif filename.endswith('.jpg'):
                    path.write_bytes(b'changed')
                else:
                    data = json.loads(raw)
                    if 'record' in data:
                        data['record']['persistedAt'] += .001
                    elif 'clockBridge' in data:
                        data['status'] = 'failed'
                    else:
                        data['sourceEarliest'] += .001
                    path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    idle.replay(self.store.root, receipt, self.bg)
                path.write_bytes(raw)

    def test_camera_and_capture_failure_still_save_off(self):
        def broken_camera(path, value):
            if path == '/status' and len(self.requests) > 4:
                raise OSError('lost camera')
        self.change = broken_camera
        self.capture.side_effect = TimeoutError('lost capture')
        with self.assertRaisesRegex(OSError, 'lost camera'):
            self.observer().measure_once()
        self.assertEqual(self.requests[-2:], ['/status', '/collection_status'])
        failure = json.loads((self.store.root/'idle-timing/failure.json').read_bytes())
        self.assertEqual(failure['states']['windowError'], 'TimeoutError')
        self.assertEqual(failure['states']['final']['observationError'], 'OSError')
        self.assertFalse(failure['states']['final']['status']['motorEnabled'])

    def collected(self):
        trial = a550.AfterA550Tests()
        trial.ref = self.ref
        trial.history = [a550.example(i, self.ref) for i in range(a550.TRAIN_END)]
        trial.model = a550.freeze(self.ref, trial.history, at=200.)
        trial.setUp()
        self.addCleanup(trial.doCleanups)
        proof = trial.before['proof']
        proof['cameraBoot'] = self.camera.boot
        for i, row in enumerate(trial.before['rows']):
            row['frameIds'][1] = proof['ids'][i][1] = f'{self.camera.boot}:{i+1}'
        trial.collect()
        self.store, self.clock, self.device = trial.store, trial.clock, trial.device
        self.device.angle = self.ref['angleDeg']
        self.camera.clock = self.clock
        self.plan.update(controllerUrl=trial.plan['controllerUrl'], controllerBootId=self.device.boot)
        return trial

    def test_collector_to_raw_window_without_followup_command(self):
        trial = self.collected()
        obs = self.observer()
        scene = Mock(return_value=dict(sceneVerified=True, intervention=False))
        receipt = obs.observe_after_a550(trial.registration, scene_check=scene)
        result = idle.shadow.replay(self.store.root, receipt)
        self.assertEqual(result['decision'], 'candidate', result)
        self.assertEqual(scene.call_count, 2)
        self.assertEqual(self.capture.call_count, 1)
        self.assertEqual(self.device.requests, trial.sent)
        self.assertFalse((self.store.root/idle.CLAIM).exists())

    def test_failed_first_get_consumes_attempt_before_io(self):
        trial = self.collected()
        self.change = Mock(side_effect=TimeoutError())
        obs = self.observer()
        receipt = obs.observe_after_a550(trial.registration, scene_check=Mock())
        self.assertEqual(idle.shadow.replay(self.store.root, receipt)['decision'], 'hold')
        with self.assertRaises(StorageError):
            self.observer().observe_after_a550(trial.registration, scene_check=Mock())
        self.assertEqual(self.requests, ['/actions'])
        self.capture.assert_not_called()

    def test_failed_final_scene_check_still_confirms_off(self):
        trial = self.collected()
        scene = Mock(side_effect=[dict(sceneVerified=True, intervention=False), RuntimeError()])
        receipt = self.observer().observe_after_a550(trial.registration, scene_check=scene)
        self.assertEqual(idle.shadow.replay(self.store.root, receipt)['decision'], 'hold')
        self.assertEqual(self.requests[-1], '/collection_status')
        failure = json.loads((self.store.root/'after-a550/final-failure.json').read_bytes())
        self.assertFalse(failure['snapshot']['status']['motorEnabled'])
        self.assertEqual(failure['snapshot']['observationError'], 'RuntimeError')

import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from learning.action_recorder import recording_bridge
from learning.mac_clock_bridge import MARGIN_SECONDS, SCHEMA

from learning.robot_yolo_stream import ENCODING, FILES, Recorder, SUFFIX, consume, crop_frame, data


class CropFrameTest(unittest.TestCase):
    def test_bgra_preserves_original_detector_input(self):
        pixels = np.random.default_rng(42).integers(256, size=(1080, 1920, 4), dtype=np.uint8)
        x, y, right, bottom = data.CROP
        expected = cv2.resize(pixels[y:bottom, x:right, :3], (data.SIZE, data.SIZE),
                              interpolation=cv2.INTER_AREA)
        actual = crop_frame(pixels.tobytes())
        self.assertEqual(actual.dtype, expected.dtype)
        np.testing.assert_array_equal(actual, expected)


def sample(seconds):
    pair = dict(before=seconds, after=seconds, value=seconds, timescale=1, flags=1, epoch=0)
    return dict(schemaVersion=SCHEMA, hostClockId='clock', hostBootId='boot',
                sourceClock='coremedia_host_clock', targetClock='python_monotonic',
                sharedTimebase='mach_absolute_time', pairs=[pair]*8, marginSeconds=MARGIN_SECONDS,
                pythonClock=dict(implementation='mach_absolute_time()', monotonic=True,
                                 adjustable=False, resolution=1e-9),
                opticalExposureVerified=False, trainingEligible=False, controlEligible=False)


class Clock:
    def __init__(self):
        self.now = 100.
        self.tick = lambda: None

    def monotonic(self):
        return self.now

    time = monotonic

    def sleep(self, seconds):
        self.now += seconds
        self.tick()


class StreamTest(unittest.TestCase):
    identity = dict(sessionId='s', deviceUniqueId='d', viewConfigurationId='v')

    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.clock = Clock()
        self.root = Path(temp.name)
        (self.root / 'host-ingress').mkdir()
        self.write('session.json', dict(**self.identity, storageEncoding=ENCODING,
                   schemaVersion='motionbrain.mac_camera_stream_session.v1',
                   frameSchemaVersion='motionbrain.mac_camera_frame.v2'))
        self.write('host-ingress/clock-before.json', sample(40))
        os.utime(self.root / 'host-ingress/clock-before.json', (40, 40))
        self.mac = self.enterContext(patch('learning.robot_yolo_stream.MacHostClock'))
        self.mac.return_value.boot_id = 'boot'
        self.frames = []
        self.rows = io.StringIO()
        self.detector = Mock()
        self.detector.predict.return_value = dict(boxes=[])
        self.reader = Recorder(self.root)
        self.reader.image = Mock()

    def write(self, name, value):
        path = self.root / name
        path.write_text(json.dumps(value))
        os.utime(path, (self.clock.now, self.clock.now))
        return data.sha(path.read_bytes())

    def add(self, at, age=.05, config='{}'):
        i = len(self.frames)
        common = dict(frameIndex=i, imageFile=f'frame-{i:04}'+SUFFIX, width=1920, height=1080,
                      rawByteLength=1920*1080*4, storedByteLength=3, storageEncoding=ENCODING,
                      imageSha256=data.sha(b'img'), pixelSha256='0'*64,
                      convertedHostPtsSeconds=at-age, callbackHostSeconds=at-.01)
        meta = dict(**self.identity, **common, schemaVersion='motionbrain.mac_camera_frame.v2',
                    pixelFormat='BGRA8', rowBytes=7680, videoRotationAngle=0, videoMirrored=False,
                    actualConfigurationJson=config, configurationSha256=data.sha(config.encode()),
                    sourceFrameId=f's:{i}', clockDomain='coremedia_host_clock',
                    timestampSemantics='cmsamplebuffer_presentation_timestamp')
        name = f'frame-{i:04}.json'
        f = dict(**common, metadataFile=name, metadataSha256=self.write(name, meta),
                 frameId=f's:{i}', stdoutReadAt=at, sha256=common['imageSha256'], qualityFlags=[],
                 sourceEarliest=at-age-MARGIN_SECONDS, sourceLatest=at-age+MARGIN_SECONDS,
                 clockOffsetBoundsSeconds=[-MARGIN_SECONDS, MARGIN_SECONDS])
        self.write(f'host-ingress/{i:04}.json', f)
        self.frames.append(f)

    def close(self):
        records = [dict(durable=True, **{k: f[k] for k in FILES}) for f in self.frames]
        self.write('host-ingress/clock-after.json', sample(110))
        self.write('terminal.json', dict(**self.identity, recordedFrames=len(records),
                   schemaVersion='motionbrain.mac_camera_stream_terminal.v1', frames=records,
                   droppedFrames=2, sampledOutFrames=7, status='partial', reason='operator_stop'))
        self.write('host-ingress/recording-summary.json', dict(
            status='partial', terminalStatus='partial', reason=None, frames=self.frames,
            clockBridge=recording_bridge(sample(40), sample(110)), recordedFrames=len(records)))

    def run_stream(self, **options):
        return consume(self.reader, self.detector, self.rows, clock=self.clock, **options)

    def records(self):
        return [json.loads(line) for line in self.rows.getvalue().splitlines()]

    def test_pacing_and_separate_counters(self):
        self.add(50.)
        self.add(50.3)
        self.close()
        result = self.run_stream()
        self.assertAlmostEqual(self.clock.now, 100.3)
        self.assertEqual(result['counts'], {'processed': 2})
        self.assertEqual((result['sampledOut'], result['nativeDropped']), (7, 2))
        self.assertFalse(any(r['controlEligible'] for r in self.records()))

    def test_skip_backlog_without_loading_superseded_images(self):
        for i in range(5):
            self.add(50+i/10)
        self.close()
        def predict(image, frame):
            if not frame['frameIndex']:
                self.clock.sleep(.35)
            return dict(boxes=[])
        self.detector.predict.side_effect = predict
        self.assertEqual(self.run_stream()['counts'], dict(processed=3, superseded=2))
        self.assertEqual([r['index'] for r in self.records() if 'boxes' in r], [0, 3, 4])
        self.assertEqual(self.reader.image.call_count, 3)
        self.detector.reset.assert_called()

    def test_expired_at_each_stage_never_emits_boxes(self):
        for i in range(3):
            self.add(50+i, age=.6 if not i else .05)
        self.close()
        def load(f):
            if f['frameIndex'] == 1:
                self.clock.sleep(.46)
        self.reader.image.side_effect = load
        self.detector.predict.side_effect = lambda *_: self.clock.sleep(.46) or dict(boxes=[1])
        result = self.run_stream()
        self.assertEqual(result['counts'], dict(staleBefore=2, staleAfter=1))
        self.assertEqual(self.reader.image.call_count, 2)
        self.assertEqual(self.detector.reset.call_count, 3)
        self.assertTrue(all('boxes' not in r for r in self.records()))

    def test_follow_sees_incremental_writer_and_waits_for_last_receipt(self):
        self.add(100.)
        def tick():
            if len(self.frames) == 1:
                self.add(self.clock.now)
                self.close()
                (self.root / 'host-ingress/0001.json').rename(self.root / 'pending')
                (self.root / 'host-ingress/recording-summary.json').rename(self.root / 'closing')
            elif (self.root / 'pending').exists():
                (self.root / 'pending').rename(self.root / 'host-ingress/0001.json')
            else:
                (self.root / 'closing').rename(self.root / 'host-ingress/recording-summary.json')
        self.clock.tick = tick
        buffer = Mock()
        self.assertEqual(self.run_stream(follow=True, advice_buffer=buffer)['counts'], dict(processed=2))
        self.assertEqual([call.args[1] for call in buffer.publish.call_args_list], self.records())
        self.assertEqual([r['index'] for r in self.records()], [0, 1])

    def test_follow_rejects_archive_and_times_out_without_terminal(self):
        self.add(100.)
        os.utime(self.root / 'host-ingress/0000.json', (1, 1))
        with self.assertRaisesRegex(ValueError, 'missing receipt'):
            self.run_stream(follow=True, timeout=.02)
        self.assertEqual(self.records()[0]['status'], 'staleBefore')
        self.reader.image.assert_not_called()
        self.close()
        with self.assertRaisesRegex(ValueError, 'active recorder'):
            self.run_stream(follow=True)

    def test_follow_rejects_future(self):
        self.add(101.)
        with self.assertRaisesRegex(ValueError, 'future'):
            self.run_stream(follow=True)

    def test_regressing_receipts(self):
        self.add(50.)
        self.add(49.)
        self.close()
        with self.assertRaisesRegex(ValueError, 'regressed'):
            self.run_stream()

    def test_config_change(self):
        self.add(50.)
        self.add(51., config='{"new":true}')
        self.close()
        with self.assertRaisesRegex(ValueError, 'configuration changed'):
            self.run_stream()

    def test_missing_last_receipt(self):
        self.add(50.)
        self.add(51.)
        self.close()
        (self.root / 'host-ingress/0001.json').unlink()
        with self.assertRaisesRegex(ValueError, 'incomplete'):
            self.run_stream()

    def test_tampered_image_and_metadata(self):
        self.add(50.)
        self.close()
        (self.root / self.frames[0]['imageFile']).write_bytes(b'bad')
        with self.assertRaisesRegex(ValueError, 'imageSha256'):
            Recorder(self.root).image(self.frames[0])
        self.write('frame-0000.json', {})
        with self.assertRaisesRegex(ValueError, 'metadataSha256'):
            self.run_stream()

    def test_inconsistent_host_summary(self):
        self.add(50.)
        self.close()
        self.write('host-ingress/recording-summary.json', dict(status='failed'))
        with self.assertRaisesRegex(ValueError, 'status'):
            self.run_stream()

    def test_wrong_boot_and_invented_offset(self):
        self.add(100.)
        self.mac.return_value.boot_id = 'other'
        with self.assertRaisesRegex(ValueError, 'different boot'):
            self.run_stream(follow=True)
        self.frames[0].update(clockOffsetBoundsSeconds=[0., 0.], sourceEarliest=99.95, sourceLatest=99.95)
        self.write('host-ingress/0000.json', self.frames[0])
        self.close()
        with self.assertRaisesRegex(ValueError, 'stream clock'):
            self.run_stream()
        self.reader.image.assert_not_called()

    def test_cli_cpu_engine(self):
        from tools import stream_robot_yolo as cli
        args = ['cli', '--mode', 'replay', '--model', 'm', '--stream', 's', '--output', 'o',
                '--verifier-training', 'v', '--gripper-templates', 't', '--engine', 'ort-cpu']
        with patch('sys.argv', args), patch.object(cli, 'cv2'), patch.object(cli, 'run') as run:
            cli.main()
            self.assertEqual(run.call_args.args[0].engine, 'ort-cpu')

    def test_sleep_during_inference_drops_result(self):
        self.add(100.)
        def predict(*_):
            self.clock.time = lambda: self.clock.now + 60
            self.close()
            return dict(boxes=[1])
        self.detector.predict.side_effect = predict
        self.assertEqual(self.run_stream(follow=True)['counts'], {'staleAfter': 1})
        self.assertNotIn('boxes', self.records()[0])
        self.detector.reset.assert_called_once()

    def test_follow_waits_for_atomic_summary_before_parsing_terminal(self):
        self.add(100.)
        def tick():
            terminal = self.root / 'terminal.json'
            if terminal.exists():
                self.close()
            else:
                terminal.write_text('{')
        self.clock.tick = tick
        self.assertEqual(self.run_stream(follow=True)['counts'], {'processed': 1})

    def test_sleep_before_receipt_publication(self):
        self.add(100.)
        self.clock.time = lambda: self.clock.now + 60
        os.utime(self.root / 'host-ingress/0000.json', (160, 160))
        self.clock.tick = self.close
        self.assertEqual(self.run_stream(follow=True)['counts'], {'staleBefore': 1})
        self.reader.image.assert_not_called()


class MemoryTest(unittest.TestCase):
    def setUp(self):
        import threading
        from tools import stream_robot_yolo as cli
        self.cli = cli
        root = Path(self.enterContext(TemporaryDirectory()))
        self.args = Mock(output=root / 'detector', max_age_ms=500, idle_timeout=5)
        self.clock = Clock()
        self.cam = Mock(spec=cli.LiveRecorder, root=root / 'camera', started=None, closed=None,
                        clock_before=sample(40), lock=threading.Lock(), done=True, published=[{}, {}])
        self.enterContext(patch.object(cli, 'LiveRecorder', return_value=self.cam))
        self.cam.frames = [dict(frameIndex=i, frameId=f's:{i}', sourceEarliest=99.80+.1*i,
                                convertedHostPtsSeconds=99.80+.1*i, stdoutReadAt=99.85+.1*i)
                           for i in range(2)]
        self.cam.latest_frame = dict(**self.cam.frames[-1], pixels=bytes(1920*1080*4),
                                     metadata=dict(width=1920, height=1080, videoRotationAngle=0,
                                                   videoMirrored=False, rowBytes=7680, storageEncoding=ENCODING))
        self.cam.terminal = dict(status='completed', reason='duration_complete')
        self.cam.close.return_value = dict(status='completed', reason=None, recordedFrames=2,
                                           terminalStatus='completed', frames=self.cam.frames,
                                           clockBridge=dict(validPythonBounds=[40, 110]))
        self.detector = Mock()
        self.detector.predict.return_value = dict(boxes=[])
        self.log = io.StringIO()

    def consume(self):
        ingress = self.cam.root / 'host-ingress'
        ingress.mkdir(parents=True)
        anchor = ingress / 'clock-before.json'
        anchor.touch()
        os.utime(anchor, (40, 40))
        reader = self.cli.MemoryReader(self.cam)
        with patch('learning.robot_yolo_stream._read', side_effect=AssertionError):
            return consume(reader, self.detector, self.log, follow=True, clock=self.clock)

    def test_latest_validated_pixels_only_no_disk_or_camera_lock(self):
        def predict(image, frame):
            self.assertFalse(self.cam.lock.locked())
            self.assertEqual(image.shape, (640, 640, 3))
            self.assertEqual(frame['frameIndex'], 1)
            return dict(boxes=[])
        self.detector.predict.side_effect = predict
        summary = self.consume()
        self.assertEqual(summary['counts'], dict(superseded=1, processed=1))
        self.assertEqual(summary['mode'], 'memory')
        self.assertIsNone(summary['nativeDropped'])
        self.assertIsNone(summary['sampledOut'])
        self.detector.reset.assert_called_once()
        self.detector.predict.assert_called_once()

    def test_storage_failure_during_inference_suppresses_result(self):
        self.cam._check_budget.side_effect = [None, ValueError('storage_budget_exceeded')]
        with self.assertRaisesRegex(ValueError, 'storage_budget_exceeded'):
            self.consume()
        self.assertNotIn('processed', self.log.getvalue())

    def test_missing_archive_receipt_blocks_completion(self):
        self.cam.close.return_value['recordedFrames'] = 1
        with self.assertRaisesRegex(ValueError, 'recordedFrames'):
            self.consume()

    def test_reject_wrong_pixels(self):
        self.cam.latest_frame['frameIndex'] = 0
        with self.assertRaisesRegex(ValueError, 'frameIndex'):
            self.consume()
        self.detector.predict.assert_not_called()

    def test_memory_sleep_drops_result(self):
        self.clock.time = lambda: 200.
        self.assertEqual(self.consume()['counts'], dict(superseded=1, staleBefore=1))
        self.detector.predict.assert_not_called()

    def test_preload_and_preflight_precede_start_and_exception_closes(self):
        steps = []
        def prepare(args, output):
            output.mkdir()
            steps.append('warm')
            return self.detector, 'sha'
        def preflight():
            steps.append('check')
            return True
        self.cam.start.side_effect = lambda: steps.append('start')
        self.cam.wait_ready.side_effect = ValueError('timeout')
        with patch.object(self.cli, 'prepare', prepare), self.assertRaisesRegex(ValueError, 'timeout'):
            self.cli.capture_memory(self.args, self.cam.root, 'helper', {}, before_start=preflight)
        self.assertEqual(steps, ['warm', 'check', 'start'])
        self.cam.close.assert_called_once()
        self.assertFalse((self.args.output / 'evaluation.json').exists())

    def test_failed_preflight_never_opens_camera(self):
        self.args.output.mkdir()
        with patch.object(self.cli, 'prepare', return_value=(self.detector, 'sha')):
            with self.assertRaisesRegex(ValueError, 'preflight'):
                self.cli.capture_memory(self.args, self.cam.root, 'helper', {}, before_start=lambda: False)
        self.cam.start.assert_not_called()

    def test_session_appearing_during_preflight_is_untouched(self):
        self.args.output.mkdir()
        def concurrent_start():
            self.cam.root.mkdir()
            return True
        with patch.object(self.cli, 'prepare', return_value=(self.detector, 'sha')):
            with self.assertRaisesRegex(ValueError, 'preflight'):
                self.cli.capture_memory(self.args, self.cam.root, 'helper', {}, before_start=concurrent_start)
        self.cam.start.assert_not_called()
        self.cam.close.assert_not_called()

    def test_new_arrival_while_flushing_backlog(self):
        flush = self.log.flush
        def publish():
            if len(self.cam.frames) == 2:
                f = dict(self.cam.frames[-1], frameIndex=2, frameId='s:2', sourceEarliest=99.96,
                         convertedHostPtsSeconds=99.96, stdoutReadAt=99.99)
                self.cam.frames.append(f)
                self.cam.published.append({})
                self.cam.close.return_value['recordedFrames'] = 3
                self.cam.latest_frame = dict(self.cam.latest_frame, **f)
            flush()
        self.log.flush = publish
        self.assertEqual(self.consume()['counts'], dict(superseded=2, processed=1))
        self.assertEqual(self.detector.predict.call_args.args[1]['frameIndex'], 2)

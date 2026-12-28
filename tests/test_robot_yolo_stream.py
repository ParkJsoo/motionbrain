import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from learning.action_recorder import recording_bridge
from learning.mac_clock_bridge import MARGIN_SECONDS, SCHEMA

from learning.robot_yolo_stream import ENCODING, FILES, Recorder, SUFFIX, consume, data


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
        self.assertEqual(self.run_stream(follow=True)['counts'], dict(processed=2))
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

"""실물 대신 가상 직렬 장치와 HTTP 응답을 한 부팅 시계에서 번갈아 사용한다."""
from contextlib import contextmanager, nullcontext
from hashlib import sha256
import json
import threading
import time
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import SEQUENCE_V2
from learning.artifacts import ArtifactStore
from learning.gripper_uart import TRANSPORT
from tests import test_grasp_observation as http
from tests import test_retained_gripper as retained
from tests.test_gripper_uart import CONFIG
from tests import test_m3_sequence_maintenance as maintenance
from tests.test_m3_sequence_maintenance import BOOT, evidence
from tools import compare_gripper_transports as study


class TransportStudyTests(unittest.TestCase):
    def setUp(self):
        self.rig = retained.ConnectionTest()
        self.rig.setUp()
        self.addCleanup(self.rig.doCleanups)
        self.store = ArtifactStore(self.rig.root/'study')
        self.stop = threading.Event()
        self.http = http.Camera(time)
        self.http.body = self.rig.device.jpeg
        self.http.regress = False
        self.open = self.http.open
        self.http.open = self.http_open
        self.reader = maintenance.MaintenanceSequenceTests().powered_reader(BOOT)
        self.reader.idle_owners.return_value['leases'].update(opsArmed=False, opsManual=1)
        self.reader.output_status.side_effect = [
            dict(evidence()['initialStatus'], uptimeMs=t) for t in range(1000, 1050)]
        self.policy = Mock()
        self.policy.predict.side_effect = lambda *a, **kw: dict(action='hold', reason='stationary')
        self.recorder = Mock(lock=nullcontext())
        self.recorder.close.return_value = dict(status='partial', clockBridge=True)
        helper = self.rig.root/'helper'
        helper.write_bytes(b'fake')
        self.plan = dict(controllerProfile=SEQUENCE_V2, controllerBootId=BOOT, seconds=4,
                         responsePolicy={}, profiles={}, helper=str(helper), helperSha256=sha256(b'fake').hexdigest(),
                         external=dict(deviceUniqueId='id', viewConfigurationId='test'), scene=http.SCENE,
                         gripperBootId=retained.OTHER, gripperUrl='http://camera.invalid', maxAge=.69, maxSkew=.69)
        self.catalog = Mock()
        self.catalog.eligible_at.return_value = ['elbow/down']
        self.patch('tools.compare_gripper_transports._open', self.rig.open)
        self.patch('tools.compare_gripper_transports.load_policy', Mock(return_value=self.policy))
        self.patch('tools.compare_gripper_transports.live_catalog', Mock(return_value=self.catalog))
        self.patch('tools.compare_gripper_transports.ActionRecorder', Mock(return_value=self.recorder))
        self.patch('tools.compare_gripper_transports.side_image', Mock())
        self.side = Mock(side_effect=self.frame)
        self.patch('tools.compare_gripper_transports._side_for_gripper', self.side)
        self.history = Mock(return_value=nullcontext((5,0)))
        self.patch('tools.compare_gripper_transports._registered', self.history)
        self.patch('urllib.request.build_opener', Mock(return_value=self.http))

    def patch(self, name, value):
        p = patch(name, value)
        p.start()
        self.addCleanup(p.stop)

    def http_open(self, request, timeout):
        response = self.open(request, timeout)
        if not self.http.regress:
            at = len(self.rig.device.writes)*100000+50000
            response.headers.update({'X-MotionBrain-Captured-Us': str(at),
                                     'X-MotionBrain-Capture-Requested-Us': str(at-1),
                                     'X-MotionBrain-Frame-Id': f'{self.http.boot}:{at}'})
        return response

    def frame(self, camera, stopping, start, deadline):
        now = time.monotonic()
        return dict(frameId=f'session:{self.side.call_count}', sourceEarliest=now,
                    sourceLatest=now, stdoutReadAt=now)

    def compare(self, first='http'):
        return study.compare(self.plan, CONFIG, self.store, reader=self.reader, journal=None,
                             status=self.rig.status, relay=self.rig.relay, stopping=self.stop,
                             rounds=2, first=first)

    def summary(self):
        return json.loads((self.store.root/'summary.json').read_text())

    def test_alternating_slots_one_retained_handle_same_boot_and_two_views(self):
        report = self.compare()
        self.assertEqual(report, self.summary())
        self.assertTrue(report['completed'])
        self.assertEqual(report['openAttempts'], 1)
        self.assertEqual(report['openFailures'], 0)
        self.assertEqual(report['startupResetMarkers'], 2)
        self.assertTrue(report['bootChangedOnOpen'])
        self.assertEqual([r['transport'] for r in report['attempts']], ['http', TRANSPORT]*2)
        self.assertEqual([r['nearFrameId'] for r in report['attempts']],
                         [f'{http.BOOT}:{us}' for us in (350000, 402124, 450000, 502124)])
        self.assertEqual(self.policy.predict.call_count, 4)
        self.assertEqual(self.recorder.start.call_count, 1)
        self.assertEqual(self.recorder.close.call_count, 1)
        self.assertEqual(self.rig.open.call_count, 1)
        self.assertEqual([line.split()[1] for line in self.rig.device.writes], [b'I', b'C', b'I', b'C', b'C'])
        self.assertEqual([call[:2] for call in self.http.calls], [('http://camera.invalid/capture?fresh=1','GET')]*2)
        for value in report['results'].values():
            self.assertEqual((value['planned'], value['decisions'], value['modelHolds']), (2,2,2))
            self.assertEqual(value['decision']['n'], 2)
            self.assertGreater(value['decision']['p95Ms'], value['receive']['p95Ms'])

    def test_no_new_side_frame_and_late_decision_both_count(self):
        self.side.side_effect = lambda camera, stop, start, deadline: (
            dict(sourceEarliest=start) if self.side.call_count == 1 else self.frame(camera, stop, start, deadline))
        self.plan.update(maxAge=.001)
        report = self.compare(first=TRANSPORT)
        self.assertEqual(report['results'][TRANSPORT]['missingPair'], 1)
        self.assertEqual(report['results'][TRANSPORT]['decision']['n'], 1)
        self.assertEqual(report['results']['http']['fresh'], 0)
        self.assertEqual(report['results']['http']['simulatedTimingCancelRate'], 1.)

    def test_statistically_fresh_but_late_decision_counts_timing_cancel(self):
        with patch.object(study, 'WINDOW', .001):
            report = self.compare()
        stats = report['results']['http']
        self.assertEqual(stats['fresh'], 2)
        self.assertEqual(stats['simulatedTimingCancels'], 2)
        self.assertEqual(stats['simulatedTimingCancelRate'], 1.)

    def stop_after_write(self, folder, filename):
        write = ArtifactStore.write_json

        def interrupt(store, name, value):
            result = write(store, name, value)
            if store.root == folder and name == filename:
                self.stop.set()
            return result

        self.patch('learning.artifacts.ArtifactStore.write_json', interrupt)

    def test_stop_during_open_intent_prevents_port_access(self):
        self.stop_after_write(self.store.root, 'open-intent.json')
        with self.assertRaises(InterruptedError):
            self.compare()
        self.rig.open.assert_not_called()
        self.assertEqual(self.summary()['openAttempts'], 0)

    def test_stop_during_probe_relay_setup_prevents_identification(self):
        relay = self.rig.relay

        @contextmanager
        def abort(*args):
            with relay(*args) as config:
                self.stop.set()
                yield config

        self.rig.relay = abort
        with self.assertRaises(InterruptedError):
            self.compare()
        self.assertFalse(self.rig.device.writes)
        self.recorder.start.assert_not_called()

    def test_stop_during_probe_identity_prevents_capture(self):
        self.stop_after_write(self.store.root/'channel/probe', 'uart-identity.json')
        with self.assertRaises(InterruptedError):
            self.compare()
        self.assertEqual([line.split()[1] for line in self.rig.device.writes], [b'I'])
        self.assertFalse((self.store.root/'channel/probe/capture-0001').exists())

    def test_stop_while_saving_probe_intent_prevents_capture(self):
        self.stop_after_write(self.store.root/'channel/probe', 'capture-0001/capture-intent.json')
        with self.assertRaises(InterruptedError):
            self.compare()
        self.assertEqual([line.split()[1] for line in self.rig.device.writes], [b'I'])

    def test_stop_while_saving_http_intent_prevents_request(self):
        self.stop_after_write(self.store.root/'http', 'capture-0001/capture-intent.json')
        with self.assertRaises(InterruptedError):
            self.compare()
        self.assertFalse(self.http.calls)
        self.assertFalse(self.summary()['completed'])

    def test_stop_during_final_idle_prevents_completion(self):
        self.stop_after_write(self.store.root, 'end.json')
        with self.assertRaises(InterruptedError):
            self.compare()
        report = self.summary()
        self.assertEqual(len(report['attempts']), 4)
        self.assertFalse(report['completed'])

    def test_inference_failure_preserves_both_clocks_and_is_not_pair_loss(self):
        self.policy.predict.side_effect = ValueError('inference_failure')
        with self.assertRaisesRegex(ValueError, 'inference_failure'):
            self.compare()
        report = self.summary()
        row, = report['attempts']
        self.assertTrue(row['frameId'] and row['nearFrameId'])
        for key in ('extClock', 'nearClock'):
            self.assertGreater(row[key]['sourceEarliest'], row['startedAt'])
        stats = report['results']['http']
        self.assertEqual((stats['paired'], stats['missingPair']), (1, 0))
        self.assertEqual((stats['decisions'], stats['decisionFailures']), (0, 1))
        self.assertEqual(stats['simulatedTimingCancels'], 1)

    def test_port_open_failure_keeps_order_no_probe_retry_or_http_fallback(self):
        self.rig.open.side_effect = OSError('device unavailable')
        with self.assertRaises(OSError):
            self.compare()
        report = self.summary()
        self.assertFalse(report['completed'])
        self.assertEqual((report['openAttempts'], report['openFailures']), (1, 1))
        self.assertIsNone(report['startupResetMarkers'])
        for result in report['results'].values():
            self.assertEqual(result['notStarted'], 2)
            self.assertIsNone(result['simulatedTimingCancelRate'])
        self.assertFalse(self.http.calls)
        self.rig.open.assert_called_once()

    def test_unsafe_reset_is_recorded_before_probe(self):
        self.rig.raw.return_value = retained.RESET+b'brownout'
        with self.assertRaisesRegex(ValueError, 'startup_fault'):
            self.compare()
        self.assertEqual(self.summary()['startupResetMarkers'], 1)
        self.assertFalse(self.rig.device.writes)

    def test_cross_transport_camera_time_regression_aborts_without_retry(self):
        self.http.regress = True
        with self.assertRaisesRegex(ValueError, 'frame_reused'):
            self.compare(first=TRANSPORT)
        report = self.summary()
        self.assertFalse(report['completed'])
        self.assertEqual(len(self.http.calls), 1)
        self.assertEqual(report['results']['http']['missingNear'], 1)
        self.assertEqual(report['results']['http']['simulatedTimingCancelRate'], 1)
        self.assertEqual(report['results'][TRANSPORT]['notStarted'], 1)
        self.recorder.close.assert_called_once()

    def test_identification_epoch_must_advance_after_probe(self):
        with patch.object(study, 'identity_fields', return_value=(http.BOOT, '0000000000000001')):
            with self.assertRaisesRegex(ValueError, 'epoch_reused'):
                self.compare()
        self.assertFalse(self.http.calls)
        self.assertFalse(self.summary()['attempts'])

    def test_stop_after_uart_prevents_next_slot(self):
        def interrupted(*args, **kwargs):
            self.stop.set()
            return dict(action='hold')
        self.policy.predict.side_effect = interrupted
        with self.assertRaises(InterruptedError):
            self.compare(first=TRANSPORT)
        self.assertFalse(self.http.calls)
        self.assertEqual(self.summary()['results']['http']['notStarted'], 2)

    def test_locked_controller_never_opens_usb(self):
        self.reader.capability.return_value['sequenceLocked'] = True
        with self.assertRaisesRegex(ValueError, 'idle_controller'):
            self.compare()
        self.rig.open.assert_not_called()

    def test_stop_cursor_not_verified_prevents_camera_open(self):
        self.history.side_effect = ValueError('v2_output_changed')
        with self.assertRaisesRegex(ValueError, 'output_changed'):
            self.compare()
        self.rig.open.assert_not_called()

    def test_operator_already_armed_blocks_usb(self):
        self.reader.idle_owners.return_value['leases']['opsArmed'] = True
        with self.assertRaises(ValueError):
            self.compare()
        self.rig.open.assert_not_called()

    def test_nonzero_output_between_captures_stops_study(self):
        states = list(self.reader.output_status.side_effect)
        states[3]['motors']['M3']['enabled'] = True
        self.reader.output_status.side_effect = states
        with self.assertRaisesRegex(ValueError, 'off_unverified'):
            self.compare()
        self.assertEqual(len(self.http.calls), 1)
        self.assertEqual(self.summary()['results'][TRANSPORT]['notStarted'], 2)

    def test_post_open_owners_rechecked_before_probe(self):
        owners = self.reader.idle_owners.return_value
        busy = dict(owners, leases=dict(owners['leases'], opsArmed=True))
        self.reader.idle_owners.side_effect = [owners, busy, owners]
        with self.assertRaisesRegex(ValueError, 'manual_state'):
            self.compare()
        self.assertFalse(self.rig.device.writes)
        self.assertEqual(self.reader.idle_owners.call_count, 3)

    def test_incomplete_clock_bridge_never_certifies(self):
        self.recorder.close.return_value = dict(status='partial', clockBridge=None)
        with self.assertRaisesRegex(ValueError, 'closure_unverified'):
            self.compare()
        self.assertFalse(self.summary()['completed'])

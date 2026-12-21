"""물리 장치를 열지 않고 두 시험의 독립된 PTY와 실제 MB1 검사 경로를 확인한다."""
from contextlib import contextmanager
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from learning.artifacts import ArtifactStore
from learning.gripper_uart import GripperUart, verify_frame
from learning.action_execution import BoundedActionExecutor
from learning.action_journal import digest
from learning.retained_gripper import _startup, retain_camera, verify_unsent_session
from tests import test_gripper_uart as uart
from tests.test_grasp_observation import BOOT, Clock, SCENE
from tests.test_m3_sequence_maintenance import evidence, proposal

RESET = b'rst:0x1 (POWERON_RESET),boot:0x13\r\n'
READY = b'Reset reason: poweron\r\nCamera HTTP server ready\r\n'
OTHER = 'b'*32


def unsent():
    data = evidence()
    idle = dict(boot=data['capability']['bootId'], cursor=5, cap=data['capability'],
                state=data['initialStatus'], ring=data['outputs'])
    request = proposal(motor=2, pwm=178)
    cid = request['action']['commandId']
    result = BoundedActionExecutor._result(cid, 'not_sent', 'ValueError')
    fingerprint = hashlib.sha256(json.dumps(request['action'], sort_keys=True).encode()).hexdigest()
    row = dict(commandId=cid, request=request, fingerprint=fingerprint, phase='not_sent', result=result)
    log = dict(result, observedRunningPairs=0, motionFeedback=[],
               dispatchRefresh=dict(reason='model_choice_changed_during_admission_refresh'))
    return [row], digest([]), idle, deepcopy(dict(idle, state=data['outputStatus'])), [log]


class ConnectionTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.device = uart.Camera(Clock())
        self.device.timeout = .1
        self.device.write_timeout = .1
        self.channels = []
        self.boot = BOOT
        self.count = 0
        raw = patch('learning.retained_gripper._collect', return_value=RESET*2+READY)
        self.raw = raw.start()
        self.addCleanup(raw.stop)
        self.open = Mock(side_effect=self.open_device)
        self.failures = set()

    @contextmanager
    def open_device(self, port, *, baud):
        self.assertEqual((port, baud), (uart.CONFIG['port'], 115200))
        self.device.is_open = True
        try:
            yield self.device
        finally:
            self.device.is_open = False
            self.device.close()

    @contextmanager
    def relay(self, device, boot, store, name):
        self.assertIs(device, self.device)
        self.assertEqual((boot, device.baudrate), (BOOT, 460800))
        self.camera = device
        self.channels.append(name)
        with uart.UartTests.relay(self) as pty:
            yield dict(uart.CONFIG, retainedPty=pty)

    def status(self, store, name):
        self.count += 1
        if self.count in self.failures:
            raise TimeoutError
        return dict(cameraBootId=OTHER if name=='before-open' else self.boot,
                    uptimeMs=self.count*30, resetReason='poweron', wiredCapture=True,
                    wiredBaud=460800, frameWidth=320, frameHeight=240, requestInFlight=False,
                    consecutiveCaptureFailures=0, freshCaptureSupported=True)

    def connect(self):
        return retain_camera(uart.CONFIG, ArtifactStore(self.root/'init'), self.status,
                             self.relay, open_device=self.open)

    def test_two_trials_one_open_distinct_epochs_and_no_background_capture(self):
        with self.connect() as link:
            self.assertFalse(self.device.writes)
            for i in (1,2):
                with link.session(ArtifactStore(self.root/str(i)), SCENE) as binding:
                    with self.assertRaisesRegex(ValueError,'unavailable'), link.session(None, SCENE):
                        self.fail('overlapping session')
                    source = GripperUart(binding['gripperSerial'], binding['gripperBootId'])
                    try:
                        source.start(time.monotonic()+2)
                        receipt = dict(source.intent(),retry=False)
                        body = source.capture(receipt,time.monotonic()+2)
                        self.assertEqual(verify_frame(receipt,body)[0], BOOT)
                    finally:
                        source.close()
                self.assertEqual(len(self.device.writes), 4*i)
                self.assertEqual(self.device.epoch, 2*i)
                self.assertEqual(self.device.close_count, 0)
                self.assertEqual((self.device.timeout, self.device.write_timeout), (.1, .1))
                identity = json.loads((self.root/str(i)/'probe/uart-identity.json').read_text())
                self.assertEqual(identity['retainedPty']['boot'], BOOT)
                self.assertEqual(self.channels, ['probe-relay', 'relay']*i)
        self.open.assert_called_once()
        self.assertEqual(self.device.close_count, 1)
        with self.assertRaisesRegex(ValueError,'unavailable'),link.session(None, SCENE):
            self.fail('closed')

    def test_only_bounded_power_on_before_ready_is_accepted(self):
        for raw in (b'',RESET+READY,RESET*2+READY):
            _startup(raw)
        for raw in (RESET, RESET*3+READY, READY+RESET, READY*2, b'brownout'+READY,
                    b'TASK_WDT'+READY, b'rst:unknown'+RESET+READY, b'panic'+READY):
            with self.subTest(raw=raw),self.assertRaises(ValueError):
                _startup(raw)

    def test_visual_hold_keeps_idle_usb_but_replaces_probe_and_trial_channel(self):
        with self.connect() as link:
            with link.session(ArtifactStore(self.root/'a'), SCENE):
                verify_unsent_session(*unsent())
            self.assertTrue(link.available)
            self.assertEqual((len(self.device.writes), self.device.close_count), (2, 0))
            with link.session(ArtifactStore(self.root/'b'), SCENE):
                self.assertEqual(self.device.epoch, 2)
            self.assertEqual(self.channels, ['probe-relay', 'relay']*2)
        self.open.assert_called_once()

    def test_unsent_requires_matching_history_fresh_idle_and_no_output(self):
        for mutate in (
                lambda rows, end, logs: rows.insert(0, {}),
                lambda rows, end, logs: rows[0].update(phase='outcome_unknown'),
                lambda rows, end, logs: rows[0]['result'].update(dispatchAttempted=0),
                lambda rows, end, logs: rows[0]['result'].update(action={}),
                lambda rows, end, logs: rows[0].update(fingerprint='x'),
                lambda rows, end, logs: end.update(cursor=6),
                lambda rows, end, logs: end['ring']['entries'][0].update(pwm=1),
                lambda rows, end, logs: end['state']['motors']['M1'].update(enabled=True),
                lambda rows, end, logs: end['state'].update(uptimeMs=500),
                lambda rows, end, logs: logs[0].update(commandId='other'),
                lambda rows, end, logs: logs[0].update(automaticRetry=True),
                lambda rows, end, logs: logs[0].update(dispatchRefresh=dict(reason='camera_fault')),
                lambda rows, end, logs: logs.append(logs[0])):
            rows, sha, start, end, logs = unsent()
            mutate(rows, end, logs)
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                verify_unsent_session(rows, sha, start, end, logs)

    def test_visual_expiry_requires_recorded_exception_type(self):
        from learning.dual_view_policy import DispatchObservationExpired
        for reason in ('insufficient_visual_time_before_submit', 'dispatch_observation_expired'):
            rows, sha, start, end, logs = unsent()
            logs[0]['dispatchRefresh']['reason'] = reason
            with self.assertRaisesRegex(ValueError, 'not_visual_hold'):
                verify_unsent_session(rows, sha, start, end, logs)
            logs[0]['reason'] = rows[0]['result']['reason'] = DispatchObservationExpired.__name__
            verify_unsent_session(rows, sha, start, end, logs)
            del logs[0]['dispatchRefresh']
            logs[0]['finalAdmissionError'] = reason
            verify_unsent_session(rows, sha, start, end, logs)

    def test_only_a_fresh_model_hold_is_distinguished_from_a_dispatch_fault(self):
        from learning.dual_view_policy import VisualControl
        from tests.test_dual_view_policy import pair
        rows, sha, start, end, logs = unsent()
        del logs[0]['dispatchRefresh']
        control = VisualControl(lambda: None, .69, .69)
        sample = dict(pair('hold', 10., 1), modelAction='hold', features=dict(nx=-4.36))
        for change in ({}, dict(fault='camera'), dict(features=None), dict(activeCommandId='other'),
                       dict(modelAction='wrist/up'), dict(nearClock=pair('hold', 9.2, 2)['nearClock'])):
            with self.subTest(change=change), self.assertRaises(ValueError) as caught:
                control._check_dispatch_vote(dict(sample, **change), 'wrist/up', 9., 10.1)
            logs[0]['finalAdmissionError'] = str(caught.exception)
            if change:
                with self.assertRaisesRegex(ValueError, 'not_visual_hold'):
                    verify_unsent_session(rows, sha, start, end, logs)
            else:
                verify_unsent_session(rows, sha, start, end, logs)

    def test_camera_reset_after_visual_hold_still_blocks_reuse(self):
        with self.connect() as link:
            with self.assertRaisesRegex(ValueError, 'camera_changed'):
                with link.session(ArtifactStore(self.root/'a'), SCENE):
                    verify_unsent_session(*unsent())
                    self.boot = OTHER
            self.assertFalse(link.available)

    def test_status_timeout_requires_new_pair_and_same_boot(self):
        self.failures = {3}
        with self.connect() as link:
            self.assertEqual(self.count,5)
            self.boot = OTHER
            with self.assertRaisesRegex(ValueError,'camera_changed'), link.session(ArtifactStore(self.root/'a'),SCENE):
                self.fail('new boot')
            self.assertFalse(self.device.writes)
            with self.assertRaisesRegex(ValueError,'unavailable'), link.session(None,SCENE):
                self.fail('reuse')

    def test_missing_or_changed_startup_evidence(self):
        self.raw.return_value = b''
        with self.assertRaisesRegex(ValueError,'camera_changed'), self.connect():
            self.fail('silent reboot')

    def test_no_reset_keeps_bound_boot(self):
        self.raw.return_value = b''
        self.boot = OTHER
        with self.connect() as link:
            self.assertEqual(link.boot,OTHER)
            self.assertFalse(self.device.writes)

    def test_abort_blocks_reuse(self):
        with self.connect() as link:
            with self.assertRaises(KeyboardInterrupt), link.session(ArtifactStore(self.root/'a'),SCENE):
                raise KeyboardInterrupt
            with self.assertRaisesRegex(ValueError,'unavailable'), link.session(None,SCENE):
                self.fail('reused after abort')

    def test_double_timeout_does_not_reopen(self):
        self.failures = {2,3}
        with self.assertRaises(TimeoutError), self.connect():
            self.fail('missing status')
        self.open.assert_called_once()
        self.assertFalse(self.device.writes)

    def test_probe_corruption_stops_before_relay(self):
        self.device.change = 'crc'
        with self.connect() as link:
            with self.assertRaisesRegex(ValueError,'integrity'), link.session(ArtifactStore(self.root/'a'),SCENE):
                self.fail('bad image')
            self.assertEqual(len(self.device.writes),2)
            self.assertEqual(self.channels, ['probe-relay'])
            with self.assertRaisesRegex(ValueError,'unavailable'), link.session(None,SCENE):
                self.fail('retry')

    def test_probe_identity_failure_never_opens_trial_channel(self):
        self.device.change = 'wrong_mac'
        with self.connect() as link:
            with self.assertRaisesRegex(ValueError,'identity_mismatch'), link.session(ArtifactStore(self.root/'a'),SCENE):
                self.fail('unverified camera')
            self.assertEqual(self.channels, ['probe-relay'])
            self.assertEqual(len(self.device.writes), 1)
            self.assertEqual((self.device.timeout, self.device.write_timeout), (.1, .1))
            self.assertFalse(link.available)

    def test_mid_session_reset_blocks_reuse(self):
        with self.connect() as link:
            with self.assertRaisesRegex(ValueError,'camera_changed'):
                with link.session(ArtifactStore(self.root/'a'),SCENE):
                    self.boot = OTHER
            with self.assertRaisesRegex(ValueError,'unavailable'), link.session(None,SCENE):
                self.fail('reused after reset')

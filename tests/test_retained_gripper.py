"""물리 장치를 열지 않고 두 시험의 독립된 PTY와 실제 MB1 검사 경로를 확인한다."""
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from learning.artifacts import ArtifactStore
from learning.gripper_uart import GripperUart, verify_frame
from learning.retained_gripper import _startup, retain_camera
from tests import test_gripper_uart as uart
from tests.test_grasp_observation import BOOT, Clock, SCENE

RESET = b'rst:0x1 (POWERON_RESET),boot:0x13\r\n'
READY = b'Reset reason: poweron\r\nCamera HTTP server ready\r\n'
OTHER = 'b'*32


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

"""No hardware. Block only archive writes while polling a simulated UART."""
import json
from pathlib import Path
import tempfile
import threading
import unittest

from learning.artifacts import ArtifactStore
from learning.grasp_observation import GripperObservationSource
from learning.gripper_camera_dataset import read_frame
from learning.gripper_uart import GripperUart
from tests.test_grasp_observation import BOOT, Clock, SCENE
from tests.test_gripper_uart import Camera, CONFIG


class AsyncGripperTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.store = ArtifactStore(Path(directory.name)/'run')
        self.folder = self.store.root/'capture-0001'
        self.clock = Clock()
        self.camera = Camera(self.clock)
        link = GripperUart(CONFIG, BOOT, clock=self.clock, open_device=lambda _: self.camera)
        self.source = GripperObservationSource(None, 'trial', BOOT, SCENE, self.store,
                                              clock=self.clock, uart=link, async_storage=True)
        self.source.start(deadline=52.)
        self.addCleanup(lambda: None if self.source.closed else self.source.close())
        self.started = threading.Event()
        self.release = threading.Event()
        self.addCleanup(self.release.set)

    def stall(self, suffix='.jpg', fail=False):
        original = self.store._write

        def write(path, content):
            if path.endswith(suffix):
                self.started.set()
                if not self.release.wait(3):
                    raise TimeoutError('archive stalled the live path')
                if fail:
                    raise OSError('archive error')
            return original(path, content)
        self.store._write = write

    def test_observe_before_save_then_verify_durable_receipt(self):
        self.stall()
        item = self.source.capture(deadline=52.)
        self.assertTrue(self.started.wait(1))
        self.assertTrue((self.folder/'capture-intent.json').is_file())
        self.assertFalse((self.folder/'esp32-frame.jpg').exists())
        self.assertNotIn('persistedAt', item)
        self.assertEqual(self.source.live_image(item), self.camera.jpeg)
        with self.assertRaisesRegex(ValueError, 'live_gripper_record_changed'):
            self.source.live_image(dict(item, validatedAt=0.))
        self.clock.sleep(.4)
        self.release.set()
        self.assertEqual(self.source.close()['status'], 'completed')
        _, meta, _ = read_frame(self.folder, 'frame', 'trial')
        self.assertGreater(meta['persistedAt'], item['validatedAt'])
        binding = json.loads((self.folder/'source-binding.json').read_text())
        self.assertEqual(binding['record'], dict(item, persistedAt=meta['persistedAt']))
        self.source.verify(binding['record'])

    def test_queue_full_stops_before_next_uart_request(self):
        self.stall()
        first = self.source.capture(deadline=52.)
        self.assertTrue(self.started.wait(1))
        for _ in range(3):
            self.source.capture(deadline=52.)
        with self.assertRaisesRegex(ValueError, 'live_gripper_record_changed'):
            self.source.live_image(first)
        with self.assertRaisesRegex(ValueError, 'storage_backlog'):
            self.source.capture(deadline=52.)
        self.assertEqual(len(self.camera.writes), 5)  # identity + four captures
        self.release.set()
        self.assertEqual(self.source.close()['status'], 'failed')
        self.assertEqual(len(self.source._bindings), 4)

    def test_failed_binding_propagates_to_poll_and_close(self):
        self.stall('source-binding.json', fail=True)
        self.source.capture(deadline=52.)
        self.assertTrue(self.started.wait(1))
        self.release.set()
        self.source._pending[0].exception(timeout=2)
        for operation in (self.source.check_storage, self.source.close):
            with self.assertRaisesRegex(OSError, 'archive error'):
                operation()
        self.assertFalse(self.source._bindings)
        self.assertEqual(self.camera.close_count, 1)

    def test_stalled_archive_cannot_hold_shutdown_or_report_success_later(self):
        self.stall()
        self.source._DRAIN_SECONDS = .02
        for _ in range(4):
            self.source.capture(deadline=52.)
        self.assertTrue(self.started.wait(1))
        self.assertTrue(self.source._writer.daemon)
        with self.assertRaisesRegex(TimeoutError, 'gripper_storage_drain_timeout'):
            self.source.close()
        self.assertTrue(self.source.failed)
        self.assertTrue(self.source._writer.is_alive())
        self.assertEqual(self.camera.close_count, 1)
        self.release.set()
        self.source._writer.join(timeout=2)
        self.assertFalse(self.source._writer.is_alive())
        for operation in (self.source.check_storage, self.source.close):
            with self.assertRaisesRegex(TimeoutError, 'gripper_storage_drain_timeout'):
                operation()

    def test_crc_failure_never_publishes(self):
        self.camera.change = 'crc'
        with self.assertRaisesRegex(ValueError, 'gripper_uart_frame_integrity'):
            self.source.capture(deadline=52.)
        self.assertEqual((self.folder/'esp32-frame.jpg').read_bytes(), self.camera.jpeg)
        self.assertFalse(self.source._bindings)
        self.assertEqual(self.source.close()['status'], 'failed')

"""No device, controller or real-time deadlines required."""
import io
import threading
import unittest
from unittest.mock import Mock, patch

from learning.live_recorder import LiveRecorder
from learning.artifacts import ArtifactStore
from tests import test_action_recorder as fixtures


def send_frame(r, i, start, corrupt=False, **changes):
    row = fixtures.write_frame(r.root, i, storageStartedHostSeconds=start, **changes)
    meta = (r.root/row['metadataFile']).read_bytes()
    image = (r.root/row['imageFile']).read_bytes()
    event = dict(frameIndex=i, metadataBytes=len(meta), imageBytes=len(image),
                 metadataSha256=row['metadataSha256'], imageSha256=row['imageSha256'])
    r.process.stdout = io.BytesIO(meta + (image[:-1] if corrupt else image))
    r._begin(dict(frameIndex=i, storageStartedHostSeconds=start))
    with patch('learning.live_recorder.decode', return_value=bytes(8*8*4)):
        r._receive(event)


class LiveTests(unittest.TestCase):
    def setUp(self):
        self.files = fixtures.RecorderTests()
        self.files.setUp()
        self.addCleanup(self.files.doCleanups)
        self.r = LiveRecorder(self.files.root, __file__, fixtures.plan(), clock=self.files.clock)
        self.r.started = 90.
        self.r.offset_low = self.r.offset_high = 0.
        self.r.store = self.files.rec.store
        self.r.archive = ArtifactStore(self.r.root/'archive')
        self.r.process = Mock()

    def send(self, i, corrupt=False):
        send_frame(self.r, i, 99.81+i*.0475, corrupt)

    def worker(self):
        self.r.writer = threading.Thread(target=self.r._write_loop, daemon=True)
        self.r.writer.start()

    def test_400ms_storage_delay_does_not_block_second_observation_or_extend_budget(self):
        r = self.r
        entered, release = threading.Event(), threading.Event()
        persist = r._persist

        def blocked(*args):
            entered.set()
            release.wait(2)
            persist(*args)

        r._persist = blocked
        self.worker()
        try:
            self.send(0)
            self.assertTrue(entered.wait(1))
            self.send(1)
            self.assertEqual(r.latest_frame['frameIndex'], 1)
            self.assertEqual(r.persisted, [])
            fault = threading.Event()
            r.watch(fault.set)
            self.files.clock.monotonic.return_value += .400
            self.assertTrue(fault.wait(1))
            with self.assertRaisesRegex(ValueError, 'storage_budget_exceeded'):
                r.check()
        finally:
            release.set()
            r._finish_storage()
        self.assertEqual(len(r.persisted), 2)
        self.assertEqual(r.fault, 'storage_budget_exceeded')

    def test_400ms_stall_before_payload_also_trips_watch(self):
        self.send(0)
        self.worker()
        self.r.pending.put(None)
        self.r.writer.join(1)
        self.assertFalse(self.r.outstanding)
        fault = threading.Event()
        self.r.watch(fault.set)
        self.r._begin(dict(frameIndex=1, storageStartedHostSeconds=99.99))
        self.files.clock.monotonic.return_value += .400
        self.assertTrue(fault.wait(1))
        self.assertEqual(self.r.fault, 'storage_budget_exceeded')
        self.r._finish_storage()

    def test_truncated_packet_never_published(self):
        with self.assertRaisesRegex(ValueError, 'live_packet_hash'):
            self.send(0, corrupt=True)
        self.assertFalse(self.r.frames)

    def test_full_queue_fails_before_publication(self):
        for i in range(4):
            self.send(i)
        with self.assertRaisesRegex(ValueError, 'live_storage_queue_full'):
            self.send(4)
        self.assertEqual(len(self.r.frames), 4)

    def test_failed_first_write_counts_no_durable_bytes(self):
        self.r.archive._write = Mock(side_effect=OSError('disk full'))
        self.worker()
        self.send(0)
        self.r._finish_storage()
        self.assertEqual(self.r.fault, 'live_storage_failed')
        self.assertEqual((len(self.r.frames), self.r.total_bytes), (0, 0))

    def test_incompatible_helper_does_not_mask_error(self):
        r = LiveRecorder(self.files.root/'new', __file__, fixtures.plan())
        with patch('learning.action_recorder.stream_helper_capabilities', return_value={'stream':{}}):
            with self.assertRaisesRegex(ValueError, 'live_pipe_not_supported'):
                r.start()
        self.assertEqual(r.close()['status'], 'failed')

    def test_live_option_rejects_execute_before_loading_plan(self):
        from tools.run_dual_view_policy import main
        with self.assertRaises(SystemExit) as exc:
            main(['--plan', 'missing', '--execute', '--live-observation'])
        self.assertEqual(exc.exception.code, 2)

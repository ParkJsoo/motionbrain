"""Observation-only side stream. Disk receipts never determine observation time."""
import hashlib
import queue
import threading

from learning.action_recorder import ActionRecorder
from learning.action_execution import finite
from learning.artifacts import ArtifactStore, _decode_json, _read
from learning.lossless_frame import SUFFIX, decode


class LiveRecorder(ActionRecorder):
    stream_option = '--live-stream'

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.pending = queue.Queue(maxsize=4)
        self.outstanding = {}
        self.receiving = None
        self.published = []
        self.persisted = []
        self.persisted_bytes = 0
        self.writer = None
        self.shutdown = threading.Event()
        self.monitor = None

    def watch(self, on_fault):
        """Signal a latched fault even during a blocking near-camera read."""
        def monitor():
            while not self.shutdown.wait(.005):
                try:
                    self.check()
                except ValueError:
                    on_fault()
                    return
        self.monitor = threading.Thread(target=monitor, daemon=True)
        self.monitor.start()

    def _begin(self, event):
        native = event.get('storageStartedHostSeconds')
        with self.lock:
            if (self.receiving is not None or event.get('frameIndex') != len(self.published)
                    or len(self.published) >= self.plan['maxFrames'] or not finite(native)
                    or not self.started <= native+self.offset_low <= self.clock.monotonic()):
                raise ValueError('live_begin_invalid')
            self.receiving = native+self.offset_low
            self._check_budget()

    def _receive(self, event):
        i = len(self.published)
        n, size = event.get('metadataBytes'), event.get('imageBytes')
        if (self.receiving is None or event.get('frameIndex') != i or i >= self.plan['maxFrames']
                or type(n) is not int or not 0 < n <= 65536
                or type(size) is not int or not 0 < size <= 1920*1080*4+65536
                or self.total_bytes+size > self.plan['maxBytes']):
            raise ValueError('live_packet_budget')
        meta, image = self.process.stdout.read(n), self.process.stdout.read(size)
        if (len(meta) != n or len(image) != size or hashlib.sha256(meta).hexdigest() != event['metadataSha256']
                or hashlib.sha256(image).hexdigest() != event['imageSha256']):
            raise ValueError('live_packet_hash')
        m = _decode_json(meta)
        read_at = self.clock.monotonic()
        config, pts, native, callback, earliest, latest = self._validate_metadata(m, i, read_at)
        if m['imageSha256'] != event['imageSha256'] or m['storedByteLength'] != size:
            raise ValueError('live_image_identity')
        pixels = decode(image, m['rawByteLength'], m['pixelSha256'])
        frame = dict(frameIndex=i, frameId=m['sourceFrameId'], sourceEarliest=earliest,
                     sourceLatest=latest, stdoutReadAt=read_at, imageSha256=m['imageSha256'],
                     metadataSha256=event['metadataSha256'], pixelSha256=m['pixelSha256'],
                     metadataFile=f'frame-{i:04d}.json', imageFile=f'frame-{i:04d}'+SUFFIX,
                     width=m['width'], height=m['height'], convertedHostPtsSeconds=native)
        # Include encoding, transport and queue residence in the original storage budget.
        start = m['storageStartedHostSeconds'] + self.offset_low
        if start != self.receiving or not earliest <= start <= read_at:
            raise ValueError('live_storage_clock')
        with self.lock:
            self._check_budget()
            self.receiving = None
            try:
                self.pending.put_nowait((frame, meta, image, start))
            except queue.Full as exc:
                raise ValueError('live_storage_queue_full') from exc
            self.outstanding[i] = start
            self.published.append(event)
            self.frames.append(frame)
            self.latest_frame = dict(frame, metadata=m, pixels=pixels)
            self.configuration, self.previous_pts, self.previous_native = config, pts, native
            self.total_bytes += size
            if self.first_source_at is None:
                self.first_source_at = earliest

    def _check_budget(self):
        starts = list(self.outstanding.values())
        if self.receiving is not None:
            starts.append(self.receiving)
        if starts and self.clock.monotonic()-min(starts) > .250:
            self._fail('storage_budget_exceeded')
        if self.fault:
            raise ValueError(self.fault)

    def check(self):
        with self.lock:
            self._check_budget()
            super().check()

    def _persist(self, frame, meta, image, start):
        self.archive._write(frame['imageFile'], image)
        self.archive._write(frame['metadataFile'], meta)
        elapsed = (self.clock.monotonic()-start)*1000
        self.store.write_json(f"{frame['frameIndex']:04d}.json",
                              dict(frame, durable=True, persistenceMs=elapsed))
        if elapsed > 250:
            self._fail('storage_budget_exceeded')

    def _write_loop(self):
        try:
            while True:
                work = self.pending.get()
                if work is None:
                    return
                self._persist(*work)
                with self.lock:
                    self.persisted.append(work[0])
                    self.persisted_bytes += len(work[2])
                    del self.outstanding[work[0]['frameIndex']]
        except BaseException:
            self._fail('live_storage_failed')

    def _terminal(self, event):
        t = _decode_json(_read(self.root, 'terminal.json'))
        if (self.receiving is not None or t.get('schemaVersion') != 'motionbrain.mac_camera_live_terminal.v1'
                or t.get('sessionId') != self.plan['sessionId'] or t.get('deviceUniqueId') != self.plan['deviceId']
                or t.get('viewConfigurationId') != self.plan['viewId'] or t.get('published') != self.published
                or (t.get('status'), t.get('reason')) != (event.get('status'), event.get('reason'))):
            raise ValueError('live_terminal_invalid')
        self.terminal = t
        if not ((t['status'], t['reason']) == ('completed', 'duration_complete')
                or self.closing and (t['status'], t['reason']) == ('partial', 'operator_stop')):
            raise ValueError('live_terminal_'+str(t['reason']))

    def _reader(self):
        try:
            self.archive = ArtifactStore(self.root/'archive')
            self.writer = threading.Thread(target=self._write_loop, daemon=True)
            self.writer.start()
            for line in iter(lambda: self.process.stdout.readline(65537), b''):
                if self.terminal or len(line) > 65536 or not line.endswith(b'\n'):
                    raise ValueError('live_event_invalid')
                event = _decode_json(line)
                if event.get('event') == 'begin':
                    self._begin(event)
                elif event.get('event') == 'live':
                    self._receive(event)
                elif event.get('event') == 'terminal':
                    self._terminal(event)
                else:
                    raise ValueError('live_event_invalid')
            if not self.terminal or self.process.wait(timeout=2):
                raise ValueError('live_missing_terminal')
        except BaseException as exc:
            self._fail(str(exc) if isinstance(exc, ValueError) else 'live_reader_failed')
            # Unblock a producer writing to the pipe after consumer failure.
            self.process.stdout.close()
        finally:
            self.done = True
            self.stdout_log.close()

    def _finish_storage(self):
        self.shutdown.set()
        if self.monitor:
            self.monitor.join(timeout=1)
            if self.monitor.is_alive():
                self._fail('live_monitor_stalled')
        if not hasattr(self, "store"):
            return
        if self.writer and self.writer.is_alive():
            try:
                self.pending.put(None, timeout=1)
            except queue.Full:
                self._fail('live_writer_stalled')
            self.writer.join(timeout=2)
            if self.writer.is_alive():
                self._fail('live_writer_stalled')
        with self.lock:
            self.frames = list(self.persisted)
            self.total_bytes = self.persisted_bytes
            if self.outstanding:
                self._fail('live_archive_incomplete')
            self.store.write_json('live-archive.json', dict(
                publishedFrames=len(self.published), unconfirmed=sorted(self.outstanding),
                fault=self.fault, controlEligible=False, trainingEligible=False))

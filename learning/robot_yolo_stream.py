"""Read the external camera recorder's immutable ingress log without starting capture."""
from collections import Counter
from dataclasses import asdict
import json
import math
import time

import cv2
import numpy as np

from learning import robot_yolo as data
from learning import robot_scale_check as scale
from learning import mac_camera_instrumentation
from learning.action_recorder import recording_bridge
from learning.mac_clock_bridge import MacHostClock, validate_sample
from learning.artifacts import _decode_json, _read
from learning.lossless_frame import decode, ENCODING, SUFFIX
from learning.robot_yolo_tracking import PillarTracker, RECOVERY_CUTOFF

IDENTITY = ('sessionId', 'deviceUniqueId', 'viewConfigurationId')
FILES = ('frameIndex', 'metadataFile', 'metadataSha256', 'imageFile', 'imageSha256')
MAX_FRAMES = 1000


def require(record, **expected):
    for key, value in expected.items():
        if type(record.get(key)) is not type(value) or record[key] != value:
            raise ValueError(f'invalid stream field: {key}')


class Recorder:
    def __init__(self, root):
        self.root = root
        session = _decode_json(_read(root, 'session.json'))
        require(session, schemaVersion='motionbrain.mac_camera_stream_session.v1',
                frameSchemaVersion='motionbrain.mac_camera_frame.v2', storageEncoding=ENCODING)
        self.session = session
        self.identity = {k: session[k] for k in IDENTITY}
        if not all(isinstance(v, str) and v for v in self.identity.values()):
            raise ValueError('invalid camera identity')
        self.before = _decode_json(_read(root, 'host-ingress/clock-before.json'))
        self.offsets = validate_sample(self.before)
        self.previous = self.config = None
        self.files = []
        self.end_record = None

    def receipt(self):
        i = len(self.files)
        name = f'host-ingress/{i:04}.json'
        if not (self.root / name).exists():
            return None
        if i >= MAX_FRAMES:
            raise ValueError('stream frame limit')
        f = _decode_json(_read(self.root, name))
        require(f, frameId=f"{self.identity['sessionId']}:{i}", frameIndex=i,
                imageFile=f'frame-{i:04}'+SUFFIX, metadataFile=f'frame-{i:04}.json',
                width=1920, height=1080, rawByteLength=1920*1080*4, storageEncoding=ENCODING,
                sha256=f['imageSha256'])
        raw = _read(self.root, f['metadataFile'])
        require(f, metadataSha256=data.sha(raw))
        m = _decode_json(raw)
        fields = ('frameIndex', 'width', 'height', 'storageEncoding', 'rawByteLength',
                  'storedByteLength', 'imageFile', 'imageSha256', 'pixelSha256',
                  'convertedHostPtsSeconds', 'callbackHostSeconds')
        require(m, **self.identity, **{k: f[k] for k in fields}, sourceFrameId=f['frameId'],
                schemaVersion='motionbrain.mac_camera_frame.v2', pixelFormat='BGRA8',
                rowBytes=7680, videoMirrored=False, videoRotationAngle=0,
                clockDomain='coremedia_host_clock',
                timestampSemantics='cmsamplebuffer_presentation_timestamp',
                configurationSha256=data.sha(m['actualConfigurationJson'].encode()))
        pts, callback, read = (f[k] for k in ('convertedHostPtsSeconds', 'callbackHostSeconds', 'stdoutReadAt'))
        lo, hi = f['clockOffsetBoundsSeconds']
        if (not all(type(x) in (float, int) and math.isfinite(x)
                    for x in (pts, callback, read, lo, hi, f['sourceEarliest'], f['sourceLatest']))
                or (lo, hi) != self.offsets
                or f['sourceEarliest'] < self.before['pairs'][-1]['after']
                or not (0 <= pts <= callback and lo <= hi and callback+lo <= read+.01)
                or f['sourceEarliest'] != pts+lo or f['sourceLatest'] != pts+hi
                or f['sourceEarliest'] > read):
            raise ValueError('invalid stream clock')
        if self.previous is not None:
            if pts <= self.previous[0] or read <= self.previous[1]:
                raise ValueError('stream clock regressed')
            if self.config != m['configurationSha256']:
                raise ValueError('stream configuration changed')
        self.previous, self.config = (pts, read), m['configurationSha256']
        self.files.append(f)
        return f

    def terminal(self):
        t = _decode_json(_read(self.root, 'terminal.json'))
        require(t, **self.identity, schemaVersion='motionbrain.mac_camera_stream_terminal.v1')
        n = t['recordedFrames']
        if (type(n) is not int or not 0 < n <= MAX_FRAMES or len(t['frames']) != n
                or (t['status'], t['reason']) not in {('completed', 'duration_complete'),
                                                      ('partial', 'operator_stop')}
                or any(type(t[k]) is not int or t[k] < 0 for k in ('droppedFrames', 'sampledOutFrames'))):
            raise ValueError('invalid stream terminal')
        mac_camera_instrumentation.begin({}, self.session, t)
        return t

    def verify(self, terminal):
        if len(self.files) != terminal['recordedFrames']:
            raise ValueError('incomplete ingress log')
        for expected, item in zip(self.files, terminal['frames'], strict=True):
            require(item, **{k: expected[k] for k in FILES}, durable=True)
        summary = _decode_json(_read(self.root, 'host-ingress/recording-summary.json'))
        require(summary, status=terminal['status'], terminalStatus=terminal['status'],
                reason=None, recordedFrames=len(self.files), frames=self.files)
        after = _decode_json(_read(self.root, 'host-ingress/clock-after.json'))
        bridge = recording_bridge(self.before, after)
        require(summary, clockBridge=bridge)
        if self.previous[1] > bridge['validPythonBounds'][1]:
            raise ValueError('receipt outside clock bracket')
        names = {p.name for p in (self.root / 'host-ingress').glob('*.json') if p.stem.isdecimal()}
        if names != {f'{i:04}.json' for i in range(len(self.files))}:
            raise ValueError('unexpected ingress log entries')
        self.end_record = terminal

    def image(self, f):
        stored = _read(self.root, f['imageFile'])
        require(f, storedByteLength=len(stored), imageSha256=data.sha(stored))
        raw = decode(stored, f['rawByteLength'], f['pixelSha256'])
        return crop_frame(raw)


def crop_frame(raw):
    x, y, right, bottom = data.CROP
    crop = np.frombuffer(raw, np.uint8).reshape(1080, 1920, 4)[y:bottom, x:right]
    # A :3 slice leaves a four-byte pixel stride and forces an implicit NumPy copy.
    bgr = cv2.cvtColor(crop, cv2.COLOR_BGRA2BGR)
    return cv2.resize(bgr, (data.SIZE, data.SIZE), interpolation=cv2.INTER_AREA)


class MemoryReader:
    """Observe validated LiveRecorder pixels while its archive writer works independently."""

    def __init__(self, camera):
        self.camera = camera
        self.root, self.before = camera.root, camera.clock_before
        self.pixels = None
        self.end_record = None

    def image(self, frame):
        if frame['frameIndex'] != self.index:
            raise ValueError('wrong memory frame')
        return crop_frame(self.pixels)

    def check(self):
        with self.camera.lock:
            self.camera._check_budget()

    def arrivals(self, timeout, clock):
        cam = self.camera
        count = 0
        deadline = clock.monotonic() + timeout
        while True:
            # Only snapshot references under the lock. Never block acquisition on YOLO.
            with cam.lock:
                cam._check_budget()
                done = cam.done
                frames = cam.frames[count:]
                if frames:
                    latest = cam.latest_frame
            if not frames:
                if done:
                    break
                if clock.monotonic() >= deadline:
                    raise ValueError('live receipt timeout')
                clock.sleep(.002)
                continue
            deadline = clock.monotonic() + timeout
            self.index = count + len(frames) - 1
            require(latest, **frames[-1])
            require(latest['metadata'], width=1920, height=1080, videoMirrored=False,
                    videoRotationAngle=0, rowBytes=7680, storageEncoding=ENCODING)
            self.pixels = latest['pixels']
            for frame in frames:
                require(frame, frameIndex=count)
                due = frame['stdoutReadAt']
                if not frame['sourceEarliest'] <= due <= clock.monotonic():
                    raise ValueError('invalid live receipt time')
                # Flushing skipped rows can take long enough for a newer packet to arrive.
                with cam.lock:
                    superseded = count < len(cam.frames) - 1
                yield dict(frame, qualityFlags=[]), due, superseded
                count += 1
            self.pixels = None
        # A native end event alone cannot confirm pending archive writes.
        summary = cam.close()
        require(summary, status='completed', reason=None, recordedFrames=count,
                terminalStatus='completed')
        require(cam.terminal, status='completed', reason='duration_complete')
        if not count or len(cam.published) != count:
            raise ValueError('live frame count mismatch')
        start, end = summary['clockBridge']['validPythonBounds']
        if not start <= summary['frames'][0]['sourceEarliest'] <= summary['frames'][-1]['stdoutReadAt'] <= end:
            raise ValueError('live receipt outside clock bracket')
        # Live protocol v1 does not publish native drop or sample counts.
        self.end_record = dict(recordedFrames=count, droppedFrames=None, sampledOutFrames=None,
                               status='completed', reason=cam.terminal['reason'])


class Detector:
    def __init__(self, net, verifier, geometry):
        self.net, self.verifier, self.geometry = net, verifier, geometry
        self.calls = 0
        self.reset()

    def reset(self):
        self.tracker = PillarTracker(recover=True)

    def detect(self, image):
        self.calls += 1
        return data.decode(self.net.session.run(None, {'images': data.blob(image)})[0])

    def predict(self, image, f):
        digest = data.sha(image.tobytes())
        if {digest, f['imageSha256'], f['pixelSha256']} & self.verifier.training_hashes:
            raise ValueError('training frame in stream')
        raw = self.detect(image)
        candidates = self.verifier.filter(image, data.filter_boxes(raw, RECOVERY_CUTOFF))
        boxes, source = self.tracker.step(f['frameIndex'], f['convertedHostPtsSeconds'], image, candidates)
        proposals = data.filter_boxes(raw, scale.PROPOSAL_MIN)
        checked, extra = scale.recheck(image, proposals, boxes, self.verifier, self.detect)
        result = self.geometry.refine_frame(image, checked, proposals)
        return dict(cropSha256=digest, pillarSource=source, retry=extra is not None,
                    boxes=[asdict(b) for b in result])


def arrivals(reader, follow, timeout, clock):
    """Replay uses the original read intervals. Live polling never waits on a future image."""
    end = reader.root / 'terminal.json'
    closed = reader.root / 'host-ingress/recording-summary.json'
    if follow and (end.exists() or closed.exists()):
        raise ValueError('follow requires an active recorder')
    if follow and reader.before['hostBootId'] != MacHostClock().boot_id:
        raise ValueError('recording is from a different boot')
    terminal = None if follow else reader.terminal()
    deadline = clock.monotonic() + timeout
    origin = previous = pending = None
    while True:
        f = reader.receipt()
        now = clock.monotonic()
        if f is None:
            if pending is not None:
                yield (*pending, False)
                pending = None
                deadline = clock.monotonic() + timeout
                continue
            # Native terminal.json is written in place. The host summary is published atomically.
            if closed.exists():
                if terminal is None:
                    terminal = reader.terminal()
                # The last receipt and summary can both appear after the failed poll.
                if follow and (reader.root / 'host-ingress' / f'{len(reader.files):04}.json').exists():
                    continue
                reader.verify(terminal)
                return
            if not follow or now >= deadline:
                raise ValueError('missing receipt or stream terminal')
            clock.sleep(.005)
            continue
        if origin is None:
            origin = now, f['stdoutReadAt']
        due = f['stdoutReadAt'] if follow else origin[0] + (f['stdoutReadAt'] - origin[1])
        if follow and due > now:
            raise ValueError('future receipt on local clock')
        if not follow and previous is not None and due-previous > timeout:
            raise ValueError('recorded gap exceeds idle timeout')
        if pending is not None:
            yield (*pending, due <= now)
        if not follow:
            remaining = due-clock.monotonic()
            # Leave a short final sleep to limit macOS timer coalescing on long gaps.
            if remaining > .02:
                clock.sleep(remaining-.015)
                remaining = due-clock.monotonic()
            if remaining > 0:
                clock.sleep(remaining)
        previous = due
        pending = (f, due)


def consume(reader, detector, stream, *, follow=False, max_age_ms=500, timeout=5, clock=time,
            advice_buffer=None):
    if not (math.isfinite(max_age_ms) and max_age_ms > 0 and math.isfinite(timeout) and timeout > 0):
        raise ValueError('positive finite limits required')
    memory = isinstance(reader, MemoryReader)
    if memory and not follow:
        raise ValueError('memory stream requires live timing')
    mode = 'memory' if memory else ('follow' if follow else 'replay')
    counts = Counter()
    age_key = 'ptsToReadMs' if follow else 'historicalPtsToReadMs'
    timings = {k: [] for k in (age_key, 'waitMs', 'loadMs', 'predictMs', 'readToDetectionMs')}
    first = None
    if follow:
        # This file is published before capture starts. A receipt's own mtime can
        # already be post-wake if the writer slept between receiving and saving it.
        anchor = (reader.root / 'host-ingress/clock-before.json').stat().st_mtime
        wall_offset = anchor - reader.before['pairs'][-1]['after']

    def emit(f, status, **details):
        counts[status] += 1
        row = dict(index=f['frameIndex'], frameId=f['frameId'], status=status,
                   mode=mode, sourceEarliest=f['sourceEarliest'],
                   controlEligible=False, qualityFlags=f['qualityFlags'],
                   stdoutReadAt=f['stdoutReadAt'], pts=f['convertedHostPtsSeconds'], **details)
        if advice_buffer is not None and mode == 'follow' and status == 'processed':
            advice_buffer.publish(f, row, wall_offset)
        print(json.dumps(row, allow_nan=False), file=stream, flush=True)

    def process(f, due, age):
        if follow and not memory:
            published = (reader.root / 'host-ingress' / f"{f['frameIndex']:04}.json").stat().st_mtime

        def expired(elapsed_ms):
            # The Mac monotonic clock can pause during system sleep.
            if follow:
                wall = clock.time()
                discontinuity = abs(wall - clock.monotonic() - wall_offset)
                elapsed_ms += discontinuity*1000
                if not memory:
                    elapsed_ms = max(elapsed_ms, abs(wall-published)*1000)
            return age + elapsed_ms > max_age_ms

        start = clock.monotonic()
        wait_ms = 1000*(start-due)
        if expired(wait_ms):
            detector.reset()
            emit(f, 'staleBefore', waitMs=wait_ms)
            return
        image = reader.image(f)
        loaded = clock.monotonic()
        if expired((loaded-due)*1000):
            detector.reset()
            emit(f, 'staleBefore', waitMs=wait_ms, loadMs=1000*(loaded-start))
            return
        result = detector.predict(image, f)
        if memory:
            reader.check()
        last = clock.monotonic()
        latency = dict(waitMs=wait_ms, loadMs=1000*(loaded-start),
                       predictMs=1000*(last-loaded), readToDetectionMs=1000*(last-due))
        for k, value in latency.items():
            timings[k].append(value)
        if expired(latency['readToDetectionMs']):
            detector.reset()
            emit(f, 'staleAfter', **latency)
        else:
            emit(f, 'processed', **latency, **result)

    source = reader.arrivals(timeout, clock) if memory else arrivals(reader, follow, timeout, clock)
    for f, due, superseded in source:
        if first is None:
            first = due
        age = 1000*(f['stdoutReadAt'] - f['sourceEarliest'])
        timings[age_key].append(age)
        last = clock.monotonic()
        if superseded:
            detector.reset()
            emit(f, 'superseded', waitMs=1000*(last-due))
            continue
        process(f, due, age)
        last = clock.monotonic()

    terminal = reader.end_record
    stats = {k: dict(n=len(values), p50=float(np.median(values)), p95=float(np.percentile(values, 95)))
             for k, values in timings.items() if values}
    return dict(mode=mode, controlEligible=False, maxAgeMs=max_age_ms,
                recorded=terminal['recordedFrames'], nativeDropped=terminal['droppedFrames'],
                sampledOut=terminal['sampledOutFrames'], recorderStatus=terminal['status'],
                recorderReason=terminal['reason'], counts=dict(counts), timing=stats,
                durationSeconds=last-first,
                processedFps=counts['processed']/(last-first) if last > first else None)

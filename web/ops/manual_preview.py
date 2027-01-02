"""현장 콘솔 전용. 검증한 두 미리보기를 부모 프로세스의 파이프로만 전달한다."""
import base64
import io
import json
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.artifacts import ArtifactStore
from learning.grasp_observation import GripperObservationSource
from learning.gripper_uart import GripperUart
from learning.live_observation import read_preview, require
from learning.mac_clock_bridge import MacHostClock, validate_sample


output_lock = threading.Lock()


def publish(packet):
    with output_lock:
        print(json.dumps(packet), flush=True)


def emit(view, sequence, source, received, jpeg, size=None):
    # Both cameras use host monotonic time. The local browser needs elapsed
    # time including encoding, pipe transit and HTTP transfer.
    wall = time.time()
    now = time.monotonic()
    require(source <= received <= now, 'invalid_frame_time')
    publish(dict(view=view, sequence=sequence, sourceMs=int((wall - (now-source))*1000),
                 ingressMs=round((received-source)*1000),
                 size=size, jpeg=base64.b64encode(jpeg).decode('ascii')))


def external(stream, expected, offset, stop):
    previous = -1
    while not stop.is_set():
        header, pixels, source = read_preview(stream, expected, previous, time.monotonic, offset)
        received = time.monotonic()
        previous = header['sequence']
        image = Image.frombytes('RGBA', (header['width'], header['height']), pixels, 'raw', 'BGRA')
        jpeg = io.BytesIO()
        image.convert('RGB').save(jpeg, format='JPEG', quality=85)
        emit('external', previous, source, received, jpeg.getvalue(), image.size)


def preview_fps(config):
    fast = config.get('fastPreview', False)
    require(type(fast) is bool, 'invalid_fast_preview')
    require(not fast or ('gripperUrl' in config and 'gripperSerial' not in config),
            'fast_preview_requires_http')
    return 12 if fast else 5


def gripper(config, session, stop):
    interval = 1. / preview_fps(config)
    boot = config['gripperBootId']
    uart = GripperUart(config['gripperSerial'], boot) if 'gripperSerial' in config else None
    previous = None
    sequence = 0
    try:
        while not stop.is_set():
            with tempfile.TemporaryDirectory() as folder:
                camera = GripperObservationSource(config.get('gripperUrl'), session, boot,
                    config['scene'], ArtifactStore(Path(folder)/'frames'), timeout=2., uart=uart,
                    max_captures=100)
                camera.previous_capture_us = previous
                try:
                    camera.start(deadline=time.monotonic()+2.)
                    while camera.count < camera.max_captures and not stop.is_set():
                        item = camera.capture(deadline=time.monotonic()+2.)
                        camera.verify(item)
                        previous = camera.previous_capture_us
                        jpeg = camera.store.root/f'capture-{camera.count:04d}'/'esp32-frame.jpg'
                        emit('gripper', sequence, item['sourceEarliest'], item['receivedAt'], jpeg.read_bytes())
                        sequence += 1
                        stop.wait(max(0., interval - (time.monotonic()-item['sourceEarliest'])))
                finally:
                    camera.close(keep_uart=uart is not None)
    finally:
        if uart:
            uart.close()


def main():
    config = json.loads(Path(sys.argv[1]).read_text())
    require(('gripperUrl' in config) != ('gripperSerial' in config), 'choose_one_gripper')
    expected = config['external']
    session = uuid.uuid4().hex
    offset, _ = validate_sample(MacHostClock().sample(session))
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())

    def run(view, worker, *args):
        try:
            worker(*args, stop)
        except Exception as exc:
            if not stop.is_set():
                stop.set()
                reason = 'timeout' if isinstance(exc, TimeoutError) else 'invalid'
                if isinstance(exc, ValueError):
                    code = str(exc).split(':')[0]
                    if code in {'camera_boot_binding_changed', 'camera_frame_reused_or_regressed',
                                'preview_identity_changed', 'preview_frame_stale', 'preview_sequence_changed',
                                'gripper_uart_identity_mismatch', 'gripper_uart_frame_integrity'}:
                        reason = code
                publish(dict(view=view, failure=reason))

    helper = ROOT / config['helper']
    process = subprocess.Popen([str(helper), expected['deviceUniqueId'], str(preview_fps(config))],
                               stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    worker = threading.Thread(target=run, args=('external', external, process.stdout, expected, offset))
    try:
        worker.start()
        run('gripper', gripper, config, session)
    finally:
        stop.set()
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        worker.join()


if __name__ == '__main__':
    main()

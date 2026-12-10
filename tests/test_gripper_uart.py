"""Exercise the wired source using an in-memory endpoint at the camera boundary."""
import io
from contextlib import contextmanager, nullcontext, redirect_stdout
import hashlib
import json
import multiprocessing
import os
from pathlib import Path
import select
import tempfile
import threading
import time
import tty
import unittest
from unittest.mock import Mock, patch
import zlib

from PIL import Image

from learning.artifacts import ArtifactStore
from learning.dual_view_capture import capture, gripper_image
from learning.grasp_observation import GripperObservationSource
from learning.gripper_camera_dataset import read_frame
from learning.gripper_uart import BAUD, PTY_BAUD, GripperUart, _open
from tests.test_grasp_observation import BOOT, Clock, SCENE


MAC = '012345abcdef'
CONFIG = {'port':'/dev/cu.usbserial-test','hardwareMac':MAC}


class Camera:
    def __init__(self, clock):
        self.clock = clock
        output = io.BytesIO()
        Image.new('RGB', (320,240), color=(28,90,141)).save(output, format='JPEG')
        self.jpeg = output.getvalue()
        self.buffer = bytearray()
        self.writes = []
        self.epoch = 0
        self.change = None
        self.close_count = 0

    def close(self):
        self.close_count += 1

    def write(self, data):
        self.writes.append(data)
        _, kind, nonce, *tail = data.decode().strip().split(' ')
        if kind == 'I':
            self.epoch += 1
            mac = '000000000000' if self.change == 'wrong_mac' else MAC
            boot = '0'*32 if self.change == 'boot' else BOOT
            self.buffer.extend(f'MB1 I {nonce} {boot} {mac} {self.epoch:016x}\n'.encode())
        else:
            boot, = tail
            start = 100000*len(self.writes) if self.change != 'replay' else 200000
            capture = start if self.change == 'stale' else start+2124
            if self.change == 'old_nonce':
                nonce = '0'*32
            if self.change == 'reboot':
                boot = 'b'*32
            prefix = f'MB1 F {nonce} {boot} {start} {capture} 1000 2 {len(self.jpeg)}'.encode()
            crc = zlib.crc32(prefix+self.jpeg) if self.change != 'crc' else 0
            if self.change == 'header_tamper':
                prefix = prefix.replace(b' 1000 2 ',b' 1001 2 ')
            reply = prefix+f' {crc:08x}\n'.encode()+self.jpeg
            if self.change == 'truncated':
                reply = reply[:-64]
            if self.change == 'timeout':
                reply = b''
            self.buffer.extend(reply)
        return len(data)

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, size):
        self.clock.sleep(min(self.timeout, .006) if self.buffer else self.timeout)
        out = self.buffer[:size]
        del self.buffer[:size]
        return bytes(out)


class UartTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.clock = Clock()
        self.camera = Camera(self.clock)
        self.opened = Mock(return_value=self.camera)
        self.link = GripperUart(CONFIG, BOOT, clock=self.clock, open_device=self.opened)
        self.source = self.source_at('first')

    def source_at(self, name):
        return GripperObservationSource(None,'trial',BOOT,SCENE,ArtifactStore(self.root/name),
                                        clock=self.clock,uart=self.link)

    def test_roundtrip_and_store_rotation_retain_identity_and_raw_pixels(self):
        self.opened.assert_not_called()
        self.source.start(deadline=52.)
        first = self.source.capture(deadline=52.)
        self.source.verify(first)
        earliest, latest = self.source.capture_interval(first)
        self.assertLessEqual(first['sourceEarliest'],earliest)
        self.assertLessEqual(earliest,latest)
        self.assertLessEqual(latest,first['sourceLatest'])
        binding = self.source._bindings[first['frame']['frameId']]
        folder = self.source.store.root/binding['folder']
        frame, receipt, boot = read_frame(folder,'frame','trial')
        self.assertEqual(boot,BOOT)
        self.assertNotIn('method',receipt)
        self.assertNotIn('status',receipt)
        self.assertNotIn('headers',receipt)
        self.assertEqual(receipt['transport'],'uart_mb1')
        self.assertEqual(receipt['uartRequest'].encode(),self.camera.writes[-1])
        self.assertEqual((folder/'esp32-frame.jpg').read_bytes(),self.camera.jpeg)
        with Image.open(io.BytesIO(self.camera.jpeg)) as original:
            self.assertEqual(original.convert('RGB').tobytes(),gripper_image(folder,binding).tobytes())
        self.source.close(keep_uart=True)
        following = self.source_at('second')
        following.previous_capture_us = frame['capturedUs']
        following.start(deadline=52.)
        another = following.capture(deadline=52.)
        following.close()
        self.assertNotEqual(another['frame']['frameId'],first['frame']['frameId'])
        self.assertEqual([w.split()[1] for w in self.camera.writes],[b'I',b'C',b'C'])
        self.assertNotEqual(self.camera.writes[1],self.camera.writes[2])
        self.assertEqual([q.split()[2] for q in self.camera.writes[1:]],
                         [b'00000000000000010000000000000001',b'00000000000000010000000000000002'])
        self.opened.assert_called_once_with(CONFIG['port'])
        self.assertEqual(self.camera.close_count,1)

    def test_reject_wrong_device_before_first_capture(self):
        for name in ('boot','wrong_mac'):
            with self.subTest(name=name):
                self.camera.change = name
                link = GripperUart(CONFIG,BOOT,clock=self.clock,open_device=self.opened)
                source = GripperObservationSource(None,'trial',BOOT,SCENE,ArtifactStore(self.root/name),
                                                  clock=self.clock,uart=link)
                with self.assertRaisesRegex(ValueError,'identity_mismatch'):
                    source.start(deadline=52.)
                with self.assertRaises(ValueError):
                    source.capture(deadline=52.)
        self.assertEqual([w.split()[1] for w in self.camera.writes],[b'I',b'I'])

    def capture_once(self, config):
        helper = self.root/'helper'
        helper.write_bytes(b'test')
        plan = dict(seconds=2,external={'deviceUniqueId':'id','viewConfigurationId':'test'},
                    helper=str(helper),helperSha256=hashlib.sha256(b'test').hexdigest(),
                    gripperBootId=BOOT,gripperSerial=config,scene=SCENE,maxAge=.69,maxSkew=.69)
        recorder = Mock(lock=nullcontext())
        now = time.monotonic()
        recorder.frames = [dict(frameId='session:1',frameIndex=1,sourceEarliest=now,sourceLatest=now,
                                stdoutReadAt=now,imageSha256='0'*64)]
        recorder.close.return_value = dict(status='completed',clockBridge=True)
        ctx = multiprocessing.get_context('spawn')
        stop = ctx.Event()
        run = self.root/'normal'
        run.mkdir()
        with patch('learning.dual_view_capture.ActionRecorder',return_value=recorder), \
                patch('learning.dual_view_capture.side_image',return_value=Image.new('RGB',(32,24))), \
                patch('learning.dual_view_capture.load_policy') as load, \
                patch('urllib.request.build_opener',side_effect=AssertionError('unexpected HTTP')):
            load.return_value.predict.return_value = dict(action='hold')
            capture(plan,run,'session',stop,ctx.Array('c',8192),allow_observation_stop=True,
                    on_decoded_side=lambda image,row:stop.set())
        actual_near = load.return_value.predict.call_args.args[1]
        self.assertEqual(actual_near.size,(320,240))
        vote = json.loads((run/'decisions.jsonl').read_bytes())
        self.assertEqual(vote['nearFrameId'],f'{BOOT}:202124')
        self.assertEqual([w.split()[1] for w in self.camera.writes],[b'I',b'C'])
        return run/'gripper'/'capture-0001'

    def test_normal_capture_selects_wired_source_without_http(self):
        wire = GripperUart(CONFIG,BOOT,open_device=lambda p:self.camera)
        with patch('learning.dual_view_capture.GripperUart',return_value=wire) as build:
            self.capture_once(CONFIG)
        build.assert_called_once_with(CONFIG,BOOT)
        self.assertEqual(self.camera.close_count,1)

    @contextmanager
    def relay(self, *, disconnect_on_capture=False):
        master, slave = os.openpty()
        tty.setraw(slave)
        pty = dict(path=os.ttyname(slave),device=os.fstat(slave).st_rdev,boot=BOOT)
        stopped = threading.Event()
        errors = []

        def serve():
            line = bytearray()
            try:
                while not stopped.is_set():
                    if not select.select([master],[],[],.02)[0]:
                        continue
                    chunk = os.read(master,128)
                    if not chunk:
                        return
                    line.extend(chunk)
                    if not line.endswith(b'\n'):
                        continue
                    self.camera.write(bytes(line))
                    if disconnect_on_capture and line.startswith(b'MB1 C '):
                        return
                    view = memoryview(bytes(self.camera.buffer))
                    self.camera.buffer.clear()
                    while view:
                        view = view[os.write(master,view):]
                    line.clear()
            except Exception as exc:
                errors.append(exc)
            finally:
                os.close(master)

        worker = threading.Thread(target=serve,daemon=True)
        worker.start()
        try:
            yield pty
        finally:
            stopped.set()
            worker.join(2.)
            os.close(slave)
            self.assertFalse(worker.is_alive())
            self.assertEqual(errors,[])

    def test_normal_capture_through_retained_pty_and_replay_after_close(self):
        with self.relay() as pty:
            folder = self.capture_once(dict(CONFIG,retainedPty=pty))
        frame, receipt, boot = read_frame(folder,'frame','session')
        self.assertEqual((frame['frameId'],boot),(f'{BOOT}:202124',BOOT))
        self.assertEqual((receipt['port'],receipt['baudRate']),(CONFIG['port'],BAUD))
        self.assertEqual((receipt['retainedPty'],receipt['ptyBaudRate']),(pty,PTY_BAUD))
        self.assertEqual((folder/'esp32-frame.jpg').read_bytes(),self.camera.jpeg)
        path = folder/'esp32-frame.json'
        changed = dict(receipt,retainedPty=dict(pty,device=pty['device']+1))
        path.write_text(json.dumps(changed))
        with self.assertRaisesRegex(ValueError,'intent_changed'):
            read_frame(folder,'frame','session')
        path.write_text(json.dumps({k:v for k,v in receipt.items() if k not in ('retainedPty','ptyBaudRate')}))
        with self.assertRaisesRegex(ValueError,'intent_changed'):
            read_frame(folder,'frame','session')

    def test_retained_binding_checked_before_open_and_again_on_fd(self):
        with self.relay() as pty:
            for invalid in (dict(pty,path=CONFIG['port']),dict(pty,boot='b'*32),
                            dict(pty,device=True),dict(pty,path='/dev/pts/../ttyUSB0')):
                with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError,'invalid_retained'):
                    GripperUart(dict(CONFIG,retainedPty=invalid),BOOT,open_device=self.opened)
            wrong = dict(pty,device=pty['device']+1)
            source = GripperUart(dict(CONFIG,retainedPty=wrong),BOOT,open_device=self.opened)
            with self.assertRaisesRegex(ValueError,'retained_gripper_pty_changed'):
                source.start(time.monotonic()+1)
            self.opened.assert_not_called()

            with tempfile.TemporaryFile() as unrelated:
                swapped = Mock()
                swapped.fileno.return_value = unrelated.fileno()
                opener=Mock(return_value=swapped)
                source = GripperUart(dict(CONFIG,retainedPty=pty),BOOT,open_device=opener)
                with self.assertRaisesRegex(ValueError,'retained_gripper_pty_changed'):
                    source.start(time.monotonic()+1)
                opener.assert_called_once_with(pty['path'],baud=PTY_BAUD)
                swapped.write.assert_not_called()
                swapped.close.assert_called_once()

    def test_plan_only_requires_confirmed_boot_for_retained_pty(self):
        from tools.run_dual_view_policy import main
        helper = self.root/'helper'
        helper.write_bytes(b'test')
        plan = dict(profiles={},helper=str(helper),helperSha256=hashlib.sha256(b'test').hexdigest(),
                    seconds=2,maxActions=1,maxAge=.69,maxSkew=.69)
        pty = dict(path='/dev/ttys001',device=123,boot=BOOT)
        path = self.root/'plan.json'
        with patch('tools.run_dual_view_policy.load_policy',return_value=Mock(labels=[])) as load, \
                redirect_stdout(io.StringIO()):
            for fields in ({}, {'gripperBootId':None}):
                with self.subTest(fields=fields):
                    path.write_text(json.dumps(dict(plan,gripperSerial=dict(CONFIG,retainedPty=pty),**fields)))
                    with self.assertRaisesRegex(ValueError,'retained_gripper_camera_boot_required'):
                        main(['--plan',str(path)])
            load.assert_not_called()
            path.write_text(json.dumps(dict(plan,gripperSerial=CONFIG)))
            self.assertEqual(main(['--plan',str(path)]),0)
            path.write_text(json.dumps(dict(plan,gripperSerial=dict(CONFIG,retainedPty=pty),gripperBootId=BOOT)))
            self.assertEqual(main(['--plan',str(path)]),0)

    def test_relay_interruption_stops_one_capture_and_archives_failure(self):
        with self.relay(disconnect_on_capture=True) as pty:
            wire = GripperUart(dict(CONFIG,retainedPty=pty),BOOT)
            source = GripperObservationSource(None,'trial',BOOT,SCENE,ArtifactStore(self.root/'interrupted'),uart=wire)
            source.start(deadline=time.monotonic()+1)
            with self.assertRaises((OSError,TimeoutError)):
                source.capture(deadline=time.monotonic()+1)
            with self.assertRaisesRegex(ValueError,'not_active'):
                source.capture(deadline=time.monotonic()+1)
            self.assertTrue(wire.closed)
            self.assertTrue((source.store.root/'capture-0001/capture-failure.json').is_file())
        self.assertEqual([w.split()[1] for w in self.camera.writes],[b'I',b'C'])

    def test_reject_corruption_partial_stale_and_timeout_without_resubmission(self):
        for name in ('crc','header_tamper','truncated','old_nonce','reboot','stale','timeout'):
            with self.subTest(name=name):
                camera = Camera(self.clock)
                link = GripperUart(CONFIG,BOOT,clock=self.clock,open_device=lambda _:camera)
                source = GripperObservationSource(None,'trial',BOOT,SCENE,ArtifactStore(self.root/name),
                                                  clock=self.clock,uart=link)
                source.start(deadline=self.clock.monotonic()+2)
                camera.change = name
                with self.assertRaises((ValueError,TimeoutError)):
                    source.capture(deadline=self.clock.monotonic()+2)
                self.assertTrue((source.store.root/'capture-0001/capture-failure.json').is_file())
                with self.assertRaises(ValueError):
                    source.capture(deadline=self.clock.monotonic()+2)
                self.assertEqual([w.split()[1] for w in camera.writes],[b'I',b'C'])
                self.assertEqual(camera.close_count,1)

    def test_reject_reused_device_time_and_changed_stored_intent(self):
        self.source.start(deadline=52.)
        self.source.capture(deadline=52.)
        original = self.source.store.root/'capture-0001/capture-intent.json'
        intent = json.loads(original.read_bytes())
        intent['uartRequest'] += 'changed'
        original.write_text(json.dumps(intent))
        with self.assertRaisesRegex(ValueError,'intent_changed'):
            read_frame(original.parent,'frame','trial')
        self.camera.change = 'replay'
        with self.assertRaisesRegex(ValueError,'reused_or_regressed'):
            self.source.capture(deadline=52.)

    def test_offline_rejects_zero_sequence_and_superseded_epoch_even_with_valid_crc(self):
        from learning.gripper_uart import verify_frame
        self.source.start(deadline=52.)
        self.source.capture(deadline=52.)
        metadata=json.loads((self.source.store.root/'capture-0001/esp32-frame.json').read_bytes())
        valid=metadata['uartRequest'].split()[2]
        for invalid in ('00000000000000010000000000000000','00000000000000020000000000000001'):
            with self.subTest(invalid=invalid):
                prefix=metadata['uartHeader'].rsplit(' ',1)[0].replace(valid,invalid)
                crc=zlib.crc32(prefix.encode()+self.camera.jpeg)
                wrong=dict(metadata,uartRequest=metadata['uartRequest'].replace(valid,invalid),
                           uartHeader=f'{prefix} {crc:08x}\n')
                with self.assertRaisesRegex(ValueError,'frame_binding'):
                    verify_frame(wrong,self.camera.jpeg)

    def test_port_line_configuration_precedes_open(self):
        driver = Mock()
        def opened():
            self.assertEqual((driver.port,driver.dtr,driver.rts),(CONFIG['port'],False,False))
        driver.open.side_effect = opened
        module = Mock()
        module.Serial.return_value = driver
        with patch.dict('sys.modules', {'serial':module}):
            self.assertIs(_open(CONFIG['port']),driver)
        kwargs = module.Serial.call_args.kwargs
        self.assertTrue(kwargs['exclusive'])
        self.assertIsNone(kwargs['port'])
        self.assertEqual((kwargs['baudrate'],kwargs['bytesize'],kwargs['parity'],kwargs['stopbits']),(BAUD,8,'N',1))

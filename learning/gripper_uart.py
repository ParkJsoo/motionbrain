"""Nonce-bound, single-request JPEG acquisition from the gripper camera UART."""
import copy
import os
import re
import secrets
import stat
import time
import zlib
from pathlib import Path

from learning.manual_collection_dataset import require


BAUD = 460800
PTY_BAUD = 9600
TRANSPORT = 'uart_mb1'
MAX_JPEG = 32768
MAX_HEADER = 192
HEX32 = r'[0-9a-f]{32}'
MAC = r'[0-9a-f]{12}'
UINT = r'(?:0|[1-9][0-9]{0,18})'
FRAME = re.compile(rf'MB1 F ({HEX32}) ({HEX32}) ({UINT}) ({UINT}) ({UINT}) ([0-3]) ({UINT}) ([0-9a-f]{{8}})\n')
PTY_PATH = re.compile(r'/dev/(?:ttys[0-9]+|pts/[0-9]+)')


def check_config(config, *, boot=None):
    require(isinstance(config, dict) and set(config) in (
                {'port', 'hardwareMac'}, {'port', 'hardwareMac', 'retainedPty'})
            and isinstance(config['port'], str) and config['port'].startswith('/dev/') and Path(config['port']).name != 'dev'
            and '..' not in Path(config['port']).parts and not any(c.isspace() for c in config['port'])
            and isinstance(config['hardwareMac'], str) and re.fullmatch(MAC, config['hardwareMac']),
            'invalid_gripper_serial_config')
    if 'retainedPty' in config:
        pty = config['retainedPty']
        require(isinstance(boot, str) and re.fullmatch(HEX32, boot),
                'retained_gripper_camera_boot_required')
        require(isinstance(pty, dict) and set(pty) == {'path','device','boot'}
                and isinstance(pty['path'], str) and PTY_PATH.fullmatch(pty['path'])
                and type(pty['device']) is int and pty['device'] > 0
                and pty['boot'] == boot
                and not PTY_PATH.fullmatch(config['port']), 'invalid_retained_gripper_pty')


def identity_fields(receipt):
    request = re.fullmatch(rf'MB1 I ({HEX32})\n', receipt['identityRequest'])
    reply = re.fullmatch(rf'MB1 I ({HEX32}) ({HEX32}) ({MAC}) ([0-9a-f]{{16}})\n', receipt['identityReply'])
    require(request and reply and request[1] == reply[1] and reply[3] == receipt['hardwareMac']
            and int(reply[4],16) > 0,
            'gripper_uart_identity_mismatch')
    return reply[2], reply[4]


def frame_fields(receipt):
    boot, epoch = identity_fields(receipt)
    request = re.fullmatch(rf'MB1 C ({HEX32}) ({HEX32})\n', receipt['uartRequest'])
    frame = FRAME.fullmatch(receipt['uartHeader'])
    require(request and frame and request[1][:16] == epoch and int(request[1][16:],16) > 0
            and request[1] == frame[1]
            and request[2] == frame[2] == boot, 'gripper_uart_frame_binding')
    requested, captured, age, size = (int(frame[i]) for i in (3, 4, 5, 7))
    require(0 < requested < captured and captured-requested < 200000
            and captured+age <= 2**63-1 and 0 < size <= MAX_JPEG, 'gripper_uart_frame_bounds')
    return boot, requested, captured, age, size, frame[8]


def verify_frame(receipt, jpeg):
    require(receipt['transport'] == TRANSPORT and receipt['retry'] is False
            and receipt['baudRate'] == BAUD, 'gripper_uart_transport')
    boot, requested, captured, age, size, crc = frame_fields(receipt)
    if 'retainedPty' in receipt or 'ptyBaudRate' in receipt:
        require('retainedPty' in receipt and receipt.get('ptyBaudRate') == PTY_BAUD,
                'gripper_uart_pty_transport')
        check_config({k:receipt[k] for k in ('port','hardwareMac','retainedPty')}, boot=boot)
    prefix = receipt['uartHeader'].rsplit(' ', 1)[0].encode('ascii')
    require(len(jpeg) == size and format(zlib.crc32(jpeg, zlib.crc32(prefix)), '08x') == crc,
            'gripper_uart_frame_integrity')
    return boot, requested, captured, age


def _open(port, *, baud=BAUD):
    import serial
    device = serial.Serial(port=None, baudrate=baud, timeout=.1, write_timeout=.1, exclusive=True,
                           bytesize=8, parity='N', stopbits=1, xonxoff=False, rtscts=False, dsrdtr=False)
    device.dtr = False
    device.rts = False
    device.port = port
    try:
        device.open()
    except BaseException:
        device.close()
        raise
    return device


class GripperUart:
    """One exclusive handle is retained across observation-store rotation."""
    def __init__(self, config, boot, *, clock=time, open_device=_open):
        check_config(config, boot=boot)
        require(isinstance(boot, str) and re.fullmatch(HEX32, boot), 'camera_boot_binding_required')
        self.port, self.mac, self.boot = config['port'], config['hardwareMac'], boot
        self.pty = dict(config['retainedPty']) if 'retainedPty' in config else None
        self.clock, self.open_device = clock, open_device
        self.device = self.identity = None
        self.sequence = 0
        self.closed = False

    def _remaining(self, deadline):
        remaining = deadline-self.clock.monotonic()
        if remaining <= 0:
            raise TimeoutError('gripper_uart_deadline')
        return remaining

    def _send(self, line, deadline):
        data = line.encode('ascii')
        self.device.write_timeout = min(.2, self._remaining(deadline))
        require(self.device.write(data) == len(data), 'gripper_uart_short_write')

    def _header(self, deadline, evidence):
        # Read promptly when bytes are already queued. A chunk can include
        # the first JPEG bytes, which belong to this same response.
        data = bytearray()
        while len(data) < MAX_HEADER:
            self.device.timeout = self._remaining(deadline)
            count = min(MAX_HEADER-len(data), max(1, self.device.in_waiting))
            part = self.device.read(count)
            if not part:
                raise TimeoutError('gripper_uart_header_timeout')
            data.extend(part)
            if b'\n' in part:
                header, tail = bytes(data).split(b'\n', 1)
                evidence['rawHeaderHex'] = (header+b'\n').hex()
                self._remaining(deadline)
                return (header+b'\n').decode('ascii'), tail
            evidence['rawHeaderHex'] = data.hex()
        raise ValueError('gripper_uart_header_limit')

    def start(self, deadline):
        require(not self.closed, 'gripper_uart_closed')
        if self.identity is None:
            try:
                self._remaining(deadline)
                if self.pty is None:
                    self.device = self.open_device(self.port)
                else:
                    # Check the OS slave node before opening it. Verify the opened
                    # descriptor again before sending the identification challenge.
                    path = self.pty['path']
                    node = os.lstat(path)
                    require(stat.S_ISCHR(node.st_mode) and node.st_rdev == self.pty['device'],
                            'retained_gripper_pty_changed')
                    self.device = self.open_device(path, baud=PTY_BAUD)
                    fd = self.device.fileno()
                    opened = os.fstat(fd)
                    require(stat.S_ISCHR(opened.st_mode) and opened.st_rdev == node.st_rdev
                            and os.isatty(fd) and os.ttyname(fd) == path,
                            'retained_gripper_pty_changed')
                request = f'MB1 I {secrets.token_hex(16)}\n'
                self.identity = dict(identityRequest=request, hardwareMac=self.mac)
                if self.pty is not None:
                    self.identity.update(port=self.port, baudRate=BAUD,
                                         retainedPty=self.pty.copy(), ptyBaudRate=PTY_BAUD)
                self._send(request, deadline)
                reply, tail = self._header(deadline, self.identity)
                self.identity['identityReply'] = reply
                require(not tail and identity_fields(self.identity)[0] == self.boot,
                        'gripper_uart_identity_mismatch')
                del self.identity['rawHeaderHex']
            except BaseException:
                self.close()
                raise
        return copy.deepcopy(self.identity)

    def intent(self):
        require(self.identity is not None and not self.closed, 'gripper_uart_not_identified')
        require(self.sequence < 2**64-1, 'gripper_uart_sequence_exhausted')
        _, epoch = identity_fields(self.identity)
        self.sequence += 1
        return dict(copy.deepcopy(self.identity), transport=TRANSPORT, baudRate=BAUD, port=self.port,
                    uartRequest=f'MB1 C {epoch}{self.sequence:016x} {self.boot}\n')

    def capture(self, receipt, deadline):
        try:
            self._send(receipt['uartRequest'], deadline)
            receipt['uartHeader'], tail = self._header(deadline, receipt)
            receipt['headersReceivedAt'] = self.clock.monotonic()
            _, _, _, _, size, _ = frame_fields(receipt)
            require(len(tail) <= size, 'gripper_uart_extra_bytes')
            del receipt['rawHeaderHex']  # uartHeader already preserves every ASCII byte.
            body = tail
            if len(tail) < size:
                self.device.timeout = self._remaining(deadline)
                body += self.device.read(size-len(tail))
            receipt['receivedAt'] = self.clock.monotonic()
            return body
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.device is not None:
            self.device.close()
            self.device = None
        self.closed = True

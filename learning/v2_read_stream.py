"""MBR1 읽기 전용 연결. 한 번 연결하고 첫 오류에서 폐기한다."""
import ipaddress
import re
import secrets
import select
import socket
import time
from urllib.parse import urlsplit

from learning.action_execution import V2_M4_IDS, V2_PREFIX, canonical_request, checked_record
from learning.artifacts import _decode_json
from learning.controller_latency import deadline
from learning.device_adapter import DeviceReadError
from learning.m3_maintenance import _expect, _require
from learning.m3_sequence_maintenance import _idle_capability

PORT = 8082
MAX_BYTES = 2048
BUDGET = .160


def endpoint(origin):
    # 제어 HTTP와 같은 IPv4 리터럴에만 연결한다. DNS 재해석·주소 전환·TLS 강등 금지.
    url = urlsplit(origin)
    host = ipaddress.IPv4Address(url.hostname)
    if (url.scheme != 'http' or url.netloc not in (str(host), f'{host}:80')
            or url.path not in ('', '/') or url.query or url.fragment
            or any(c.isspace() for c in origin)
            or not any(host in ipaddress.IPv4Network(n) for n in
                       ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16', '127.0.0.0/8'))):
        raise ValueError('v2_stream_requires_local_controller_ipv4')
    return str(host), PORT


def check_owners(owners, boot):
    leases, seq = owners['leases'], owners['sequence']
    _expect(leases, 'manual_state_changed', schemaVersion='motionbrain.manual_control_leases.v1',
            bootId=boot, opsArmed=False, opsManual=1)
    _require(len(leases['motors']) == 5, 'manual_state_missing')
    for motor, lease in enumerate(leases['motors'], 1):
        _expect(lease, 'manual_control_active', motor=motor, active=False)
    _expect(seq, 'sequence_busy', messageType='sequence_status', state='IDLE',
            faultLatched=False, sensorBlocked=False, baseAngleActive=False)
    _expect(seq['sequence'], 'sequence_busy', state='IDLE', totalCount=0, remainingMs=0)


class ReadStream:
    def __init__(self, origin, boot, *, unconnected=None):
        if not isinstance(boot, str) or not re.fullmatch('[0-9a-f]{32}', boot):
            raise ValueError('invalid_stream_boot')
        self.address = endpoint(origin)
        self.boot = boot
        self.nonce = secrets.token_hex(16)
        self.seq = 0
        self.sock = unconnected
        self.ordinal = None
        self.closed = False

    def close(self):
        self.closed = True
        if self.sock is not None:
            # 작업자가 종료될 때 감시용 복제 핸들이 TCP 연결을 유지하지 않도록 한다.
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.sock.close()

    def _exchange(self, cid, validate, until):
        try:
            remaining = until - time.monotonic()
            if self.closed or remaining <= 0 or self.seq >= 2**32-1:
                raise DeviceReadError('stream_unavailable')
            with deadline(remaining):
                if not self.seq:
                    if self.sock is None:
                        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.sock.settimeout(remaining)
                    self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self.sock.connect(self.address)
                if select.select([self.sock], [], [], 0)[0]:
                    raise DeviceReadError('unexpected_stream_data')
                self.seq += 1
                prefix = f'MBR1 {self.nonce} {self.seq} '.encode('ascii')
                self.sock.sendall(prefix + f'{self.boot} {cid}\n'.encode('ascii'))
                wire = bytearray()
                while b'\n' not in wire:
                    chunk = self.sock.recv(MAX_BYTES + 1 - len(wire))
                    if not chunk or len(wire) + len(chunk) > MAX_BYTES:
                        raise DeviceReadError('invalid_stream_size')
                    wire.extend(chunk)
                if (not wire.startswith(prefix) or wire.index(b'\n') != len(wire)-1
                        or b'\r' in wire or select.select([self.sock], [], [], 0)[0]):
                    raise DeviceReadError('invalid_stream_frame')
                value = _decode_json(bytes(wire[len(prefix):-1]))
                if not isinstance(value, dict) or value.get('bootId') != self.boot:
                    raise DeviceReadError('stream_boot_changed')
                result = validate(value)
            if time.monotonic() >= until:
                raise TimeoutError('request_deadline')
            return result
        except BaseException:
            self.close()
            raise

    def status(self):
        def validate(cap):
            count = cap.get('recordCount')
            if type(count) is not int or not 0 <= count < 32:
                raise DeviceReadError('invalid_stream_count')
            _idle_capability(cap, self.boot, count)
            self.ordinal = count + 1
            return cap
        return self._exchange('-', validate, time.monotonic() + BUDGET)

    def lookup(self, request, started):
        def validate(raw):
            record = checked_record(raw, request)
            if (record['ordinal'] != self.ordinal or record['state'] == 'outcome_unknown'
                    or len(record['reason']) > 64 or 'cancelApplied' in raw
                    or raw.get('taskSuccess') is not None or raw.get('visuallySettled') is not None):
                raise DeviceReadError('invalid_stream_record')
            if record['state'] == 'running' and (
                    record['reason'] != 'none' or record['outputOff'] or record['targetReached']
                    or record['endedAtMs'] or record['overrunMs'] or record['elapsedMs'] >= record['durationMs']):
                raise DeviceReadError('invalid_stream_running')
            return record
        try:
            cid = canonical_request(request)['commandId']
            if (not cid.startswith((V2_PREFIX, *V2_M4_IDS)) or request['bootId'] != self.boot
                    or self.ordinal is None or started > time.monotonic()):
                raise DeviceReadError('invalid_stream_request')
            return self._exchange(cid, validate, started + BUDGET)
        except BaseException:
            self.close()
            raise

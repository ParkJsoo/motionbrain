"""Read-only lookup process. No tokens, writes, retries or transport fallback."""
from contextlib import contextmanager
from multiprocessing import get_context
from threading import Lock
import json
import select
import socket
import time
from urllib.error import URLError
from urllib.parse import urlsplit

from learning.action_execution import canonical_request, checked_record

from learning.controller_latency import deadline
from learning.device_adapter import DeviceReadAdapter, DeviceReadError, ReadOnlyHTTP, TransientDeviceReadError
from learning.v2_read_stream import BUDGET, ReadStream, endpoint


MAX_PACKET_BYTES = 2048


def _origin_key(origin):
    url = urlsplit(origin)
    if (url.scheme not in ('http','https') or not url.hostname or url.username is not None
            or url.password is not None or url.query or url.fragment or url.path not in ('','/')
            or url.port == 0 or any(c.isspace() for c in url.netloc)):
        raise ValueError('invalid_controller_origin')
    return (url.scheme, url.hostname.lower(), url.port or (443 if url.scheme=='https' else 80))


def _send(channel, value):
    payload = json.dumps(value, allow_nan=False, separators=(',',':')).encode()
    if len(payload) > MAX_PACKET_BYTES or channel.send(payload) != len(payload):
        raise ValueError('invalid_lookup_packet')


def _receive(channel):
    payload = channel.recv(MAX_PACKET_BYTES+1)
    if not payload or len(payload)>MAX_PACKET_BYTES:
        raise DeviceReadError('lookup_packet_unverified')
    return json.loads(payload)


def _lookup(reader, request, timeout):
    # The spawned main thread can impose a total HTTP deadline.
    with deadline(timeout):
        outcome = reader.lookup_action(request, propagate_transport=True)
        if outcome.get('lookupStatus') != 'matched_record':
            raise DeviceReadError('action_lookup_unverified')
        record = checked_record(outcome['record'],request)
        if len(record['reason']) > 64:
            raise DeviceReadError('action_lookup_reason_too_long')
        return record


_STAGES = ('unknown', 'setup', 'resolve', 'connect', 'send', 'headers', 'body', 'validate')
_CAUSES = ('deadline', 'timeout', 'reset', 'refused', 'over_budget', 'os_error')


def _failure(exc, receipts, start):
    receipt = receipts[-1] if receipts else {}
    trace = receipt.get('connectionTiming', {})
    stage = 'setup' if 'connectionTiming' in receipt else 'unknown'
    for key, phase in (('resolveStartedMonotonic', 'resolve'), ('resolveCompletedMonotonic', 'connect'),
                       ('connectedMonotonic', 'send'), ('requestSendCompletedMonotonic', 'headers'),
                       ('headersAvailableMonotonic', 'body'), ('bodyReadCompletedMonotonic', 'validate')):
        if key in trace or key in receipt:
            stage = phase
    cause = exc.reason if isinstance(exc, URLError) else exc
    if isinstance(cause, TimeoutError):
        kind = 'deadline' if cause.args == ('request_deadline',) else 'timeout'
    elif isinstance(cause, ConnectionResetError):
        kind = 'reset'
    elif isinstance(cause, ConnectionRefusedError):
        kind = 'refused'
    elif isinstance(cause, TransientDeviceReadError):
        kind = 'over_budget'
    else:
        kind = 'os_error'
    # Never send exception text, raw receipts or network addresses over IPC.
    return [kind, stage, (time.monotonic_ns() - start) // 1000]


def _serve_stream(channel, origin, connection):
    stream = None
    _send(channel, ['ready', _origin_key(origin)])
    try:
        while True:
            operation, started, data = _receive(channel)
            if operation == 'prepare':
                if stream is None:
                    stream = ReadStream(origin, data, unconnected=connection)
                if data != stream.boot:
                    raise DeviceReadError('stream_boot_changed')
                stream.status()
                _send(channel, ['prepared', started, data, stream.ordinal])
            elif operation == 'read' and stream is not None:
                record = stream.lookup(data, started)
                _send(channel, [data['bootId'], data['commandId'], record])
            else:
                raise DeviceReadError('unexpected_stream_operation')
    except Exception:
        # A lost worker also terminates the lease. Never expose socket details.
        _send(channel, [None, None, None])
    finally:
        if stream is not None:
            stream.close()


def _serve(channel, origin, timeout, stream=False, connection=None, http_receipts=False):
    with channel:
        if stream:
            return _serve_stream(channel, origin, connection)
        receipts = []
        transport = ReadOnlyHTTP(controller_url=origin, camera_url=origin,
                                 perception_url=origin, timeout=timeout,
                                 recorder=receipts.append, action_timing=True)
        reader = DeviceReadAdapter(transport)
        _send(channel, ['ready',_origin_key(transport.bases['controller'])])
        while True:
            packet = _receive(channel)
            sent, raw = packet if http_receipts else (None, packet)
            request = canonical_request(raw)
            binding = [request['bootId'], request['commandId']]
            if http_receipts:
                binding.append(sent)
            receipts.clear()
            start = time.monotonic_ns()
            try:
                # 부모가 IPC 전에 시작한 160 ms 안에서만 GET을 한 번 허용한다.
                remaining = sent + timeout - time.monotonic() if http_receipts else timeout
                if not 0 < remaining <= timeout:
                    raise TimeoutError('request_deadline')
                record = _lookup(reader, request, remaining)
            except (TransientDeviceReadError, OSError) as exc:
                record = _failure(exc, receipts, start)
            except Exception:
                record = None
            _send(channel, [*binding, record])


def _timed_error(worker, started, exc=None):
    failed = time.monotonic()
    worker.stream_failed = True
    stage = 'http-v2' if worker.http_receipts else 'mbr1'
    error = TransientDeviceReadError('timed_lookup_failed')
    error.lookup_failure = dict(stage=stage, cause='deadline' if failed >= started+BUDGET else 'unverified',
                                startedAt=started, failedAt=failed, elapsedUs=int((failed-started)*1e6))
    if worker.http_receipts and hasattr(exc, 'lookup_failure'):
        error.lookup_failure['http'] = exc.lookup_failure
    return error


class _Pending:
    def __init__(self, worker, binding, started=None):
        self.worker, self.binding = worker, binding
        self.started = started
        self.until = started+BUDGET if started is not None else None

    def done(self):
        return ((self.until is not None and time.monotonic() >= self.until)
                or bool(select.select([self.worker.channel],[],[],0)[0]) or not self.worker.process.is_alive())

    def result(self, timeout):
        if self.until is None:
            return self._read(timeout)
        if self.worker.pending is not self or self.worker.stream_failed:
            raise DeviceReadError('stream_response_already_consumed')
        try:
            record = self._read(timeout)
            if time.monotonic() >= self.until:
                raise DeviceReadError('stream_result_expired')
            return record
        except Exception as exc:
            raise _timed_error(self.worker, self.started, exc) from exc

    def _read(self, timeout):
        if timeout != 0 or not self.worker.process.is_alive():
            raise DeviceReadError('lookup_worker_response_missing')
        if self.until is not None and time.monotonic() >= self.until:
            raise DeviceReadError('stream_result_expired')
        packet = _receive(self.worker.channel)
        if not isinstance(packet, list) or tuple(packet[:-1]) != self.binding:
            raise DeviceReadError('lookup_worker_response_unverified')
        record = packet[-1]
        self.worker.pending = None
        if (isinstance(record, list) and len(record) == 3 and record[0] in _CAUSES
                and record[1] in _STAGES and type(record[2]) is int and record[2] >= 0):
            error = TransientDeviceReadError('lookup_worker_transport_unavailable')
            error.lookup_failure = dict(cause=record[0], stage=record[1], elapsedUs=record[2])
            raise error
        if record == 'transport_unavailable':
            raise TransientDeviceReadError('lookup_worker_transport_unavailable')
        if not isinstance(record, dict):
            raise DeviceReadError('lookup_worker_response_unverified')
        return record


class _Lease:
    def __init__(self, worker, request, ordinal):
        self.worker, self.request = worker, request
        self.stream_ordinal = ordinal
        self.http_receipts = worker.http_receipts
        self.lookup_started = None
        self.binding = (request['bootId'],request['commandId'])

    def timed_error(self):
        return _timed_error(self.worker, self.lookup_started)

    def check_ready(self, owner_origin):
        w = self.worker
        if (w.owner != self.binding or w.pending or w.stream_failed or not w.process.is_alive()
                or w.bound_origin != _origin_key(owner_origin)):
            raise ValueError('lookup_worker_not_ready')
        if w.stream or w.http_receipts:
            # 제출 직전과 새 조회 직전에는 미결 응답이 없어야 한다. FIN·RST·잔여
            # 데이터가 보이면 연결을 폐기한다. IPC 왕복이나 제어기 재조회는 없다.
            try:
                sockets = [w._watch, w.channel] if w.stream else [w.channel]
                readable, _, errors = select.select(sockets, [], sockets, 0)
                if readable or errors:
                    raise DeviceReadError('stream_not_ready')
            except BaseException:
                w.stream_failed = True
                raise

    def begin(self):
        with self.worker.lock:
            if self.worker.stream or self.http_receipts:
                # IPC 전송 전에 작업자가 종료된 경우도 같은 조회 예산에 묶는다.
                self.lookup_started = time.monotonic()
            self.check_ready(self.worker.origin)
            binding = self.binding
            if self.worker.stream:
                packet = ['read', self.lookup_started, self.request]
            elif self.http_receipts:
                packet = [self.lookup_started, self.request]
                binding = (*binding, self.lookup_started)
            else:
                packet = self.request
            try:
                _send(self.worker.channel, packet)
            except BaseException:
                self.worker.stream_failed = self.worker.stream or self.http_receipts
                raise
            self.worker.pending = _Pending(self.worker, binding, self.lookup_started)
            return self.worker.pending


class ActionLookupWorker:
    """Reserve for one command before dispatch. Close after DISARM, outside the active loop."""
    def __init__(self, origin, timeout=.16, *, stream=False, http_receipts=False):
        if type(timeout) not in (int, float) or not 0 < timeout <= .2:
            raise ValueError('invalid_lookup_timeout')
        self.origin, self.timeout = origin, timeout
        if (type(stream) is not bool or type(http_receipts) is not bool or stream and http_receipts
                or (stream or http_receipts) and timeout != BUDGET):
            raise ValueError('invalid_stream_settings')
        self.stream = stream
        self.http_receipts = http_receipts
        self.stream_failed = False
        if stream:
            endpoint(origin)
        self.bound_origin = None
        _origin_key(origin)
        self.process = self.channel = self.pending = self.owner = self._watch = None
        self.lock = Lock()

    def __enter__(self):
        with self.lock:
            if self.process is not None:
                raise ValueError('lookup_worker_already_started')
            context = get_context('spawn')
            # Message boundaries are preserved by the kernel. A partial pipe frame
            # can appear readable while its payload is still being sent.
            self.channel, child = socket.socketpair(type=socket.SOCK_DGRAM)
            self.channel.setblocking(False)
            try:
                # TCP 연결과 송수신은 자식만 한다. 부모는 같은 소켓의 준비 상태만 본다.
                if self.stream:
                    self._watch = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.process = context.Process(target=_serve, daemon=True,
                    args=(child, self.origin, self.timeout, self.stream, self._watch, self.http_receipts))
                self.process.start()
                child.close()
                if (not select.select([self.channel],[],[],5)[0] or
                        _receive(self.channel) != ['ready',list(_origin_key(self.origin))]):
                    raise ValueError('lookup_worker_startup_failed')
                self.bound_origin = _origin_key(self.origin)
            except BaseException:
                child.close()
                self._shutdown()
                raise
        return self

    @contextmanager
    def reserve(self, request, owner_origin):
        binding = (request['bootId'], request['commandId'])
        with self.lock:
            if _origin_key(owner_origin) != self.bound_origin and self.process is not None:
                raise ValueError('lookup_controller_origin_mismatch')
            if self.owner or self.process is None or not self.process.is_alive() or self.stream_failed:
                raise ValueError('lookup_worker_not_ready')
            if self.pending:
                if not self.pending.done():
                    raise ValueError('previous_lookup_still_in_flight')
                # A verified cancellation can leave one obsolete GET response queued.
                # Consume and validate it before assigning the pipe to another action.
                try:
                    self.pending.result(timeout=0)
                except TransientDeviceReadError:
                    if self.stream or self.http_receipts:
                        raise
                    pass  # A bound transport failure has been consumed.
            ordinal = None
            if self.stream:
                # Before the HTTP preflight and final visual guard, never in the
                # active feedback loop. One connection remains bound to one boot.
                self.stream_failed = True
                start = time.monotonic()
                _send(self.channel, ['prepare', start, binding[0]])
                if not select.select([self.channel], [], [], BUDGET)[0]:
                    raise DeviceReadError('stream_not_ready')
                reply = _receive(self.channel)
                if (not isinstance(reply, list) or len(reply) != 4 or reply[:3] != ['prepared', start, binding[0]]
                        or type(reply[3]) is not int or not 1 <= reply[3] <= 32
                        or time.monotonic() - start >= BUDGET):
                    raise DeviceReadError('stream_not_ready')
                ordinal = reply[3]
                self.stream_failed = False
            self.owner = binding

        try:
            yield _Lease(self,request.copy(),ordinal)
        finally:
            with self.lock:
                self.owner = None

    def _shutdown(self):
        process = self.process
        try:
            if process and process.pid is not None and process.is_alive():
                # No controller write occurs in this process; in-flight GETs may be abandoned.
                process.terminate()
                process.join(.5)
                if process.is_alive():
                    process.kill()
                    process.join(.5)
                if process.is_alive():
                    raise RuntimeError('lookup_worker_shutdown_unconfirmed')
        finally:
            if self._watch is not None:
                self._watch.close()
                self._watch = None
            if self.channel:
                self.channel.close()
            if process and not process.is_alive():
                process.close()
            self.channel = self.process = self.pending = None

    def __exit__(self, *args):
        with self.lock:
            if self.owner:
                raise ValueError('lookup_worker_reserved')
            self._shutdown()

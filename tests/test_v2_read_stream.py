"""실물 없이 127.0.0.1 임시 포트, 별도 조회 프로세스, 임시 V2 원장으로 검증한다."""
from contextlib import contextmanager
import json
import multiprocessing
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from learning import action_lookup_worker as lookup
from learning import v2_read_stream as stream
from learning.action_execution import SEQUENCE_V2
from learning.device_adapter import DeviceReadError, TransientDeviceReadError
from tests import test_m3_sequence_maintenance as maintenance
from tests import test_v2_execution as v2
from tests.test_action_execution import FakeClock, FakePort
from tests.test_m3_sequence_maintenance import BOOT, evidence, proposal
from tools.compare_v2_reads import compare
from tools.run_dual_view_policy import stream_enabled


ORIGIN = 'http://127.0.0.1'
CAP = evidence()['capability']
REQUEST = proposal()['action']
RUNNING = FakePort(FakeClock()).submit(REQUEST)['record']


def _wire(line, data):
    prefix = line.split(b' ', 3)[:3]
    return b' '.join(prefix) + b' ' + json.dumps(data, separators=(',', ':')).encode() + b'\n'


def _serve_test_port(port, *args):
    # spawn은 부모의 패치를 상속하지 않는다. 자식도 동일한 임시 루프백 포트만 연다.
    stream.PORT = port
    lookup._serve(*args)


@contextmanager
def _worker():
    def process(*, target, args, daemon):
        assert target is lookup._serve and args[1] == ORIGIN
        return multiprocessing.get_context('spawn').Process(
            target=_serve_test_port, args=(stream.PORT, *args), daemon=daemon)

    with patch.object(lookup, 'get_context', return_value=SimpleNamespace(Process=process)):
        with lookup.ActionLookupWorker(ORIGIN, stream=True) as worker:
            yield worker


@contextmanager
def _peer(reply, *, after_send=None):
    """한 연결만 허용한다. 끝난 뒤 도착한 조회와 재연결 시도도 검사한다."""
    lines, errors = [], []
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(('127.0.0.1', 0))
        listener.listen()
        listener.settimeout(4)

        def respond():
            try:
                with listener.accept()[0] as conn, conn.makefile('rb') as reader:
                    conn.settimeout(2)
                    for line in reader:
                        lines.append(line)
                        answer = reply(line, len(lines))
                        if answer is None:
                            return
                        conn.sendall(answer)
                        if after_send is not None:
                            after_send(conn, answer)
                        if not answer.endswith(b'\n'):
                            return
            except (ConnectionResetError, BrokenPipeError):
                pass
            except BaseException as exc:
                errors.append(exc)

        thread = threading.Thread(target=respond, daemon=True)
        thread.start()
        try:
            with patch.object(stream, 'PORT', listener.getsockname()[1]):
                yield lines
        finally:
            thread.join(5)
            if thread.is_alive():
                raise AssertionError('stream peer did not close')
            if errors:
                raise errors[0]
            listener.setblocking(False)
            try:
                conn, _ = listener.accept()
            except BlockingIOError:
                pass
            else:
                conn.close()
                raise AssertionError('automatic reconnect')


def _await(pending):
    until = time.monotonic()+1
    while not pending.done() and time.monotonic() < until:
        time.sleep(.001)
    if not pending.done():
        raise AssertionError('worker did not settle')


class ReadStreamTests(unittest.TestCase):
    def test_opt_in_only_for_async_v2_local_http_with_no_recovery(self):
        self.assertFalse(lookup.ActionLookupWorker(ORIGIN).stream)
        self.assertFalse(stream_enabled({}))
        plan = dict(v2ReadStream=True, asyncActionLookup=True, controllerProfile=SEQUENCE_V2,
                    controllerUrl=ORIGIN)
        self.assertTrue(stream_enabled(plan))
        for change in (dict(v2ReadStream=1), dict(asyncActionLookup=1), dict(recoverCancelledReads=True),
                       dict(controllerProfile='dual_view_sequence_v1'), dict(controllerUrl=ORIGIN+':8080'),
                       dict(controllerUrl='https://127.0.0.1'), dict(controllerUrl=ORIGIN+'/status'),
                       dict(controllerUrl='http://localhost'), dict(controllerUrl='http://user@127.0.0.1')):
            with self.subTest(change=change), self.assertRaises(ValueError):
                stream_enabled(dict(plan, **change))
        with self.assertRaises(ValueError):
            lookup.ActionLookupWorker(ORIGIN, timeout=.2, stream=True)

    def test_one_connection_distinct_sequence_no_http_or_credentials(self):
        with _peer(lambda line, i: _wire(line, CAP if i == 1 else RUNNING)) as lines:
            client = stream.ReadStream(ORIGIN, BOOT)
            try:
                self.assertEqual(client.status(), CAP)
                for _ in range(2):
                    self.assertEqual(client.lookup(REQUEST, time.monotonic()), RUNNING)
            finally:
                client.close()
        self.assertEqual(lines, [
            f'MBR1 {client.nonce} {n} {BOOT} {cid}\n'.encode()
            for n, cid in enumerate(('-', REQUEST['commandId'], REQUEST['commandId']), 1)])

    def test_malformed_stale_partial_and_disconnected_replies_burn_connection(self):
        def late(line):
            time.sleep(.22)
            return _wire(line, RUNNING)

        for name, mutate in (
                ('lost', lambda _: None),
                ('truncated', lambda line: _wire(line, RUNNING)[:-25]),
                ('oversized', lambda _: b'x'*(stream.MAX_BYTES+1)),
                ('duplicate', lambda line: _wire(line, RUNNING)*2),
                ('old_response', lambda line: _wire(line.replace(b' 2 ', b' 1 '), RUNNING)),
                ('other_session', lambda line: _wire(line.replace(line.split()[1], b'x'*32), RUNNING)),
                ('duplicate_key', lambda line: _wire(line, RUNNING).replace(b'{', b'{"ordinal":1,')),
                ('slow', late),
                *((key, lambda line, k=key, v=value: _wire(line, dict(RUNNING, **{k:v})))
                  for key, value in (('bootId', '0'*32), ('commandId', proposal(2)['action']['commandId']),
                                     ('ordinal', 2), ('requestedPwm', 178), ('elapsedMs', 1200),
                                     ('outputOff', True), ('state', 'outcome_unknown'), ('cancelApplied', False)))):
            def answer(line, i):
                return _wire(line, CAP) if i == 1 else mutate(line)

            with self.subTest(name=name), _peer(answer) as lines:
                client = stream.ReadStream(ORIGIN, BOOT)
                client.status()
                with self.assertRaises((ValueError, DeviceReadError, OSError)):
                    client.lookup(REQUEST, time.monotonic())
                self.assertTrue(client.closed)
                self.assertEqual(client.sock.fileno(), -1)
                with self.assertRaises(DeviceReadError):
                    client.status()
                self.assertEqual(len(lines), 2)

    def test_expired_pending_and_boot_mismatch_do_not_send_lookup(self):
        for request, delta in ((REQUEST, -.2), (REQUEST, 1.), (dict(REQUEST, bootId='a'*32), 0.)):
            with self.subTest(delta=delta), _peer(lambda line, _: _wire(line, CAP)) as lines:
                client = stream.ReadStream(ORIGIN, BOOT)
                client.status()
                with self.assertRaises(DeviceReadError):
                    client.lookup(request, time.monotonic()+delta)
                self.assertTrue(client.closed)
                self.assertEqual(len(lines), 1)

    def test_worker_matches_request_and_never_switches_boot(self):
        with _peer(lambda line, i: _wire(line, CAP if i == 1 else RUNNING)) as lines, _worker() as worker:
            with worker.reserve(REQUEST, ORIGIN) as lease:
                pending = lease.begin()
                _await(pending)
                self.assertEqual(pending.result(timeout=0), RUNNING)
            with self.assertRaises(DeviceReadError), worker.reserve(dict(REQUEST, bootId='a'*32), ORIGIN):
                self.fail('wrong boot')
            self.assertTrue(worker.stream_failed)
            self.assertEqual(len(lines), 2)

    def test_final_check_only_polls_shared_socket_without_ipc_or_network(self):
        with _peer(lambda line, i: _wire(line, CAP)) as lines, _worker() as worker:
            with worker.reserve(REQUEST, ORIGIN) as lease:
                watch = worker._watch
                self.assertEqual(watch.getpeername(), ('127.0.0.1', stream.PORT))
                with patch.object(lookup, '_send', side_effect=AssertionError), \
                        patch.object(lookup.select, 'select', wraps=lookup.select.select) as poll:
                    lease.check_ready(ORIGIN)
                    poll.assert_called_once_with([watch, worker.channel], [], [watch, worker.channel], 0)
                self.assertEqual(len(lines), 1)
        self.assertEqual(watch.fileno(), -1)

    def test_consumed_pending_cannot_steal_next_poll_and_send_failure_ends_lease(self):
        with _peer(lambda line, i: _wire(line, CAP if i == 1 else RUNNING)), _worker() as worker:
            with worker.reserve(REQUEST, ORIGIN) as lease:
                old = lease.begin()
                _await(old)
                old.result(0)
                current = lease.begin()
                _await(current)
                with self.assertRaises(DeviceReadError):
                    old.result(0)
                self.assertIs(worker.pending, current)
                self.assertEqual(current.result(0), RUNNING)
                with patch.object(lookup, '_send', side_effect=OSError), self.assertRaises(OSError):
                    lease.begin()
                with self.assertRaises(ValueError):
                    lease.begin()

    def test_obsolete_reply_drained_before_next_lease(self):
        request = proposal(2)['action']
        record = dict(RUNNING, commandId=request['commandId'], ordinal=2)
        answers = (CAP, RUNNING, dict(CAP, recordCount=1), record)
        with _peer(lambda line, i: _wire(line, answers[i-1])) as lines, _worker() as worker:
            with worker.reserve(REQUEST, ORIGIN) as lease:
                pending = lease.begin()
            _await(pending)
            # 첫 명령이 이미 정지한 뒤 도착한 조회 결과를 다음 명령에 전달하지 않는다.
            with worker.reserve(request, ORIGIN) as lease:
                current = lease.begin()
                _await(current)
                self.assertEqual(current.result(timeout=0), record)
        self.assertEqual(len(lines), 4)

    def test_worker_cannot_consume_expired_response_or_prepare_again(self):
        with _peer(lambda line, i: _wire(line, CAP if i == 1 else RUNNING)) as lines, _worker() as worker:
            with worker.reserve(REQUEST, ORIGIN) as lease:
                pending = lease.begin()
                _await(pending)
                time.sleep(.17)
                with self.assertRaises(TransientDeviceReadError) as failed:
                    pending.result(timeout=0)
                self.assertEqual(failed.exception.lookup_failure['cause'], 'deadline')
            with self.assertRaises(ValueError), worker.reserve(REQUEST, ORIGIN):
                self.fail('expired response allowed another reservation')
            self.assertEqual(len(lines), 2)


def _idle_reader():
    reader = maintenance.MaintenanceSequenceTests().powered_reader(BOOT)
    reader.idle_owners.return_value['leases'].update(opsArmed=False, opsManual=1)
    reader.output_status.side_effect = [maintenance._status(BOOT, 5, t) for t in (10,11,12,13)]
    reader._port = SimpleNamespace(reader=Mock())
    reader._port.reader.capability.return_value = CAP
    return reader


class StationaryStudyTests(unittest.TestCase):
    def test_direct_cli_help_with_no_project_on_pythonpath(self):
        script = Path(__file__).resolve().parents[1] / 'tools/compare_v2_reads.py'
        output = subprocess.check_output([sys.executable, '-I', '-B', str(script), '--help'])
        self.assertIn(b'--rounds', output)

    def test_interleaving_and_no_motion(self):
        reader = _idle_reader()
        with _peer(lambda line, _: _wire(line, CAP)) as lines:
            report = compare(reader, stream.ReadStream(ORIGIN, BOOT), 5, 0, 2)
        self.assertTrue(report['completed'], report)
        self.assertEqual([r['transport'] for r in report['samples']], ['http', 'stream', 'stream', 'http'])
        self.assertEqual(len(lines), 2)
        self.assertTrue(all(line.endswith(b' -\n') for line in lines))
        self.assertEqual(report['motorRequests'], 0)
        self.assertEqual(report['stream']['accepted'], 2)
        self.assertFalse(report['executionAuthorized'])

    def test_failure_counts_attempt_and_remaining_slots_without_fallback(self):
        reader = _idle_reader()
        with _peer(lambda line, _: _wire(line, dict(CAP, recordCount=1))) as lines:
            report = compare(reader, stream.ReadStream(ORIGIN, BOOT), 5, 0, 3)
        self.assertFalse(report['completed'])
        self.assertEqual(len(lines), 1)
        self.assertEqual(report['http']['accepted'], 1)
        self.assertEqual(report['stream'], dict(started=1, accepted=0, notStarted=2, p95AcceptedMs=None))

    def test_lease_or_output_blocks_every_sample(self):
        for key in ('lease','output','locked'):
            reader = _idle_reader()
            if key == 'lease':
                reader.idle_owners.return_value['leases']['motors'][1]['active'] = True
            elif key == 'output':
                reader.outputs.return_value['entries'].pop()
            else:
                reader.capability.return_value['sequenceLocked'] = True
            client = Mock(boot=BOOT)
            with self.subTest(key=key):
                report = compare(reader, client, 5, 0, 1)
                self.assertFalse(report['completed'])
                self.assertEqual(report['samples'], [])
                client.status.assert_not_called()
                client.close.assert_called_once()


class ExecutorStreamTests(v2.SequenceFixture):
    def setUp(self):
        super().setUp()
        self.port.transport.bases['controller'] = ORIGIN
        self.port.clock.sleep = self.sleep
        # 모의 출력의 첫 driver_write가 +50ms이므로 그 뒤에 5축 강제 정지를 확인한다.
        def cancel(request):
            self.port.cancels.append(request.copy())
            self.port.last_record.update(state='cancelled', reason='cancelled', cancelApplied=True,
                                         outputOff=True, elapsedMs=100, endedAtMs=100100)
            return self.port.last_record.copy()
        self.port.cancel = cancel

    def sleep(self, delay):
        # 임시 원장·모의 액션의 시계와 분리해 실제 조회 프로세스에 실행 시간을 준다.
        self.port.clock.now += delay
        time.sleep(.005)

    def monitor(self, worker):
        # 조회 시작·실패와 모의 제출·취소 응답의 단조시계 원점을 맞춘다.
        self.port.clock.monotonic = time.monotonic
        return v2.SequenceTest.step(self, 1, 'continue', lookup_worker=worker,
                                    feedback_deadline=lambda: time.monotonic()+1)

    def check_failure(self, result, *, poll=1, confirmed=True, reply=True):
        cid = result['commandId']
        self.assertEqual((result['executionState'], result['reason']), ('outcome_unknown', 'TransientDeviceReadError'))
        self.assertEqual(result['streamAck'], dict(ordinal=1, startedAtMs=100000))
        failure = result['lookupFailure']
        start = result['startHostBounds']
        self.assertEqual(start['method'], 'submit_round_trip')
        self.assertLessEqual(start['earliest'], start['latest'])
        self.assertLessEqual(start['latest'], failure['startedAt'])
        elapsed = failure['failedAt'] - failure['startedAt']
        self.assertGreaterEqual(elapsed, 0)
        expired = failure['failedAt'] >= failure['startedAt'] + stream.BUDGET
        self.assertEqual(failure, dict(stage='mbr1', cause='deadline' if expired else 'unverified',
                                       poll=poll, elapsedUs=int(elapsed*1e6), startedAt=failure['startedAt'],
                                       failedAt=failure['failedAt']))
        self.assertIs(result['cancelConfirmed'], confirmed)
        self.assertEqual('cancelHostBounds' in result, reply)
        if reply:
            cancel = result['cancelHostBounds']
            self.assertEqual(cancel['clockId'], start['clockId'])
            self.assertEqual(cancel['method'], 'cancel_round_trip')
            self.assertLessEqual(failure['failedAt'], cancel['earliest'])
            self.assertLessEqual(cancel['earliest'], cancel['latest'])
        history = self.core.journal.connection.execute(
            'SELECT before_json,after_json FROM action_history WHERE command_id=? ORDER BY id', (cid,)).fetchall()
        self.assertEqual(len(history), 3)
        pending = json.loads(history[-1][0])['result']
        self.assertEqual(pending, json.loads(history[-2][1])['result'])
        self.assertEqual(pending, dict({k:v for k,v in result.items() if k not in
                                        ('cancelRecord', 'cancelHostBounds', 'cancelApplied', 'cancelError')},
                                       cancelConfirmed=False))
        self.assertEqual(json.loads(history[-1][1])['result'], result)
        self.core.cancel(cid)
        self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.reads), (1, 1, 0))

    def test_stream_output_budget_includes_individual_timer_cutoff(self):
        from learning.action_execution import _stream_capacity
        for pwm, limit in ((178, 104), (-204, 101)):
            request = dict(REQUEST, pwm=pwm)
            _stream_capacity(request, dict(verifiedOffSequence=limit, dropped=0))
            for cursor, dropped in ((limit+1, 0), (limit, 1)):
                with self.assertRaisesRegex(ValueError, 'stream_output_history'):
                    _stream_capacity(request, dict(verifiedOffSequence=cursor, dropped=dropped))

    def test_timer_record_marks_stream_terminal_but_http_submit(self):
        def reply(line, i):
            if i == 1:
                return _wire(line, CAP)
            self.port.last_record.update(state='completed', reason='duration_elapsed',
                outputOff=True, elapsedMs=1100, endedAtMs=101100)
            return _wire(line, self.port.last_record)
        outputs = self.port.outputs
        def timer_outputs():
            snapshot = outputs()
            tail = snapshot['entries']
            tail.insert(-5, dict(tail[-5], motor=3))
            for n, entry in enumerate(tail, 1):
                entry['sequence'] = n
            return snapshot
        self.port.outputs = timer_outputs
        with _peer(reply), _worker() as worker:
            result = self.monitor(worker)
        self.assertEqual(result['executionState'], 'known_terminal', result)
        self.assertEqual(result['action']['startHostBounds']['evidenceRef'], 'host-journal:causal-http')
        self.assertEqual(result['action']['outputOffHostBounds']['evidenceRef'],
                         'host-journal:http-submit-mbr1-terminal')

    def test_failed_prepare_refuses_submit(self):
        with _peer(lambda line, _: _wire(line, dict(CAP, sequenceLocked=True))) as lines, _worker() as worker:
            result = v2.SequenceTest.step(self, 1, lookup_worker=worker)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertEqual(len(lines), 1)
        self.assertEqual((self.port.posts, self.port.cancels, self.port.stops), ([], [], 0))

    def idle_fault(self, *, duplicate, after_submit=False):
        guard, injected = threading.Event(), threading.Event()
        def inject(conn, answer):
            if not guard.wait(1.):
                raise AssertionError('guard not reached')
            if duplicate:
                conn.sendall(answer)
            else:
                conn.shutdown(socket.SHUT_WR)
            injected.set()

        def trigger(_):
            guard.set()
            if not injected.wait(1.) or not lookup.select.select([worker._watch], [], [], 1.)[0]:
                raise AssertionError('idle fault not injected')

        with _peer(lambda line, i: _wire(line, CAP), after_send=inject) as lines, _worker() as worker:
            if after_submit:
                submit = self.port.submit
                def interrupt(req):
                    reply = submit(req)
                    trigger(req)
                    return reply
                self.port.submit = interrupt
                self.check_failure(self.monitor(worker))
            else:
                result = v2.SequenceTest.step(self, 1, lookup_worker=worker, dispatch_guard=trigger)
                self.assertEqual((self.port.posts, self.port.cancels, self.port.stops), ([], [], 0))
                self.assertEqual((result['executionState'], result['dispatchAttempted']), ('not_sent', False))
                self.assertEqual(self.core.journal.get(result['commandId'])['phase'], 'not_sent')
            self.assertTrue(injected.is_set())
            self.assertTrue(worker.stream_failed)
            self.assertEqual(len(lines), 1)

    def test_disconnect_during_final_guard_refuses_submit(self):
        self.idle_fault(duplicate=False)

    def test_duplicate_status_during_final_guard_refuses_submit(self):
        self.idle_fault(duplicate=True)

    def test_disconnect_after_submit_records_one_cancel_without_another_query(self):
        self.idle_fault(duplicate=False, after_submit=True)

    def test_stream_and_journal_count_must_agree_before_submit(self):
        with _peer(lambda line, _: _wire(line, dict(CAP, recordCount=1))) as lines, _worker() as worker:
            result = v2.SequenceTest.step(self, 1, lookup_worker=worker)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertEqual(len(lines), 1)
        self.assertEqual((self.port.posts, self.port.cancels, self.port.stops), ([], [], 0))

    def test_late_reply_cancels_at_first_poll_and_abandons_stream(self):
        def reply(line, i):
            if i == 1:
                return _wire(line, CAP)
            answer = _wire(line, self.port.last_record)
            time.sleep(.25)
            return answer

        with _peer(reply) as lines, _worker() as worker:
            self.port.clock.sleep = lambda delay: time.sleep(.015)
            result = self.monitor(worker)
            self.check_failure(result)
            self.assertTrue(worker.stream_failed, result)
            self.assertEqual(result['executionState'], 'outcome_unknown')
            self.assertEqual(result['lookupFailure']['poll'], 1)
            self.assertEqual(result['lookupFailure']['cause'], 'deadline')
            self.assertTrue(result['cancelConfirmed'])
        self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.reads, len(lines)), (1, 1, 0, 2))

    def test_cut_reply_cancels_once_and_preserves_unresolved_row(self):
        def reply(line, i):
            return _wire(line, CAP) if i == 1 else _wire(line, self.port.last_record)[:-2]

        with _peer(reply) as lines, _worker() as worker:
            result = self.monitor(worker)
            self.check_failure(result)
            self.assertTrue(worker.stream_failed, result)
            self.assertEqual(result['lookupFailure']['stage'], 'mbr1')
            self.assertEqual(result['lookupFailure']['poll'], 1)
            self.assertEqual(result['executionState'], 'outcome_unknown')
            self.assertEqual(self.core.journal.get(result['commandId'])['phase'], 'outcome_unknown')
            self.core.cancel(result['commandId'])
            self.assertFalse(v2.SequenceTest.step(self, 2, lookup_worker=worker)['dispatchAttempted'])
        self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.reads, len(lines)), (1, 1, 0, 2))

    def test_second_poll_disconnect_records_second_start_and_single_cancel(self):
        def reply(line, i):
            if i == 3:
                return None
            return _wire(line, CAP if i == 1 else self.port.last_record)

        with _peer(reply) as lines, _worker() as worker:
            result = self.monitor(worker)
            self.check_failure(result, poll=2)
            self.assertTrue(worker.stream_failed)
            self.assertEqual(len(lines), 3)

    def test_ipc_send_failure_is_reserved_before_cancel(self):
        send = lookup._send
        def fail_read(channel, packet):
            if packet[0] == 'read':
                self.started = packet[1]
                raise OSError('sensitive')
            return send(channel, packet)

        with _peer(lambda line, _: _wire(line, CAP)) as lines, _worker() as worker, \
                patch.object(lookup, '_send', side_effect=fail_read):
            result = self.monitor(worker)
            self.check_failure(result)
            self.assertEqual(result['lookupFailure']['startedAt'], self.started)
            self.assertNotIn('sensitive', str(result))
            self.assertTrue(worker.stream_failed)
            self.assertEqual(len(lines), 1)

    def test_lookup_start_must_match_ack_even_for_same_ordinal(self):
        def reply(line, i):
            return _wire(line, CAP if i == 1 else dict(self.port.last_record, startedAtMs=99999))
        with _peer(reply), _worker() as worker:
            self.check_failure(self.monitor(worker))
            self.assertTrue(worker.stream_failed)

    def test_failed_cancel_reservation_still_sends_once_and_keeps_dispatch_unresolved(self):
        save = self.core.journal.save
        def fail_pending(cid, phase, result):
            if phase == 'outcome_unknown':
                self.assertTrue(result['cancelAttempted'])
                self.assertFalse(result['cancelConfirmed'])
                self.assertNotIn('cancelHostBounds', result)
                self.assertFalse(self.port.cancels)
                raise OSError('journal unavailable')
            return save(cid, phase, result)

        with _peer(lambda line, i: _wire(line, CAP) if i == 1 else None), _worker() as worker, \
                patch.object(self.core.journal, 'save', side_effect=fail_pending):
            with self.assertRaises(OSError):
                self.monitor(worker)
            cid = self.port.posts[0]['commandId']
            self.assertEqual(self.core.journal.get(cid)['phase'], 'dispatching')
            self.core.cancel(cid)
            self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.reads), (1, 1, 0))

    def cancel_failure(self, **changes):
        cancel = self.port.cancel
        def changed(request):
            reply = cancel(request)
            if not changes:
                raise TimeoutError()
            return dict(reply, **changes)
        self.port.cancel = changed
        with _peer(lambda line, i: _wire(line, CAP) if i == 1 else None), _worker() as worker:
            result = self.monitor(worker)
            self.check_failure(result, confirmed=False, reply=bool(changes))
            return result

    def test_lost_cancel_never_invents_receipt_or_retries(self):
        result = self.cancel_failure()
        self.assertEqual(result['cancelError'], 'TimeoutError')
        self.assertNotIn('cancelRecord', result)

    def test_cancel_start_mismatch_cannot_confirm(self):
        self.cancel_failure(startedAtMs=99999, endedAtMs=100099)

    def test_cancel_ordinal_mismatch_cannot_confirm(self):
        self.cancel_failure(ordinal=2)

    def test_unapplied_cancel_cannot_confirm(self):
        self.cancel_failure(cancelApplied=False)

    def test_completed_reply_cannot_confirm_cancel(self):
        result = self.cancel_failure(state='completed', reason='duration_elapsed', endedAtMs=101100, elapsedMs=1100)
        self.assertEqual(result['cancelRecord']['state'], 'completed')

    def race(self, decision):
        entered, release = threading.Event(), threading.Event()

        def reply(line, i):
            if i == 1:
                return _wire(line, CAP)
            running = _wire(line, self.port.last_record)
            entered.set()
            release.wait(1.)
            return running

        def feedback(*_):
            if not worker.pending:
                return 'continue'
            self.assertTrue(entered.wait(.5))
            return decision

        with _peer(reply) as lines, _worker() as worker:
            try:
                result = v2.SequenceTest.step(self, 1, lookup_worker=worker, motion_feedback=feedback)
                self.assertEqual(len(lines), 2)
                self.assertFalse(worker.pending.done())
            finally:
                release.set()
            _await(worker.pending)
            self.assertEqual(worker.pending.result(0)['state'], 'running')
            self.assertEqual(self.core.journal.get(result['commandId'])['result'], result)
            self.assertFalse({'streamAck', 'lookupFailure', 'startHostBounds'} & result.keys())
        self.assertEqual((len(self.port.posts), self.port.reads), (1, 0))
        return result

    def test_planned_stop_does_not_wait_for_late_running_record(self):
        result = self.race('planned_stop')
        self.assertTrue(result['lookupOutstandingAtStop'])
        self.assertTrue(result['plannedStopConfirmed'])
        self.assertEqual((self.port.stops, self.port.cancels), (1, []))

    def test_cancel_does_not_wait_for_late_running_record(self):
        result = self.race('cancel')
        self.assertTrue(result['lookupOutstandingAtCancel'])
        self.assertTrue(result['cancelAttempted'])
        self.assertTrue(result['cancelConfirmed'])
        self.assertEqual(result['executionState'], 'known_terminal')
        self.assertEqual([e['pwm'] for e in result['action']['outputLog']['entries'][-5:]], [0]*5)
        self.assertEqual((self.port.stops, len(self.port.cancels)), (0, 1))

"""550ms 손목 내림의 감독 수집 통합 시험. 장치 대신 가상 시계와 HTTP 응답을 사용한다."""
from functools import partial
import unittest
from unittest.mock import patch
from urllib.parse import urlsplit

from learning.supervised_collection import SupervisedCollection, plan_digest
from learning.supervised_measurement import validate_execution
from learning.supervised_transport import SequencePort, WRIST_DEADLINE_POLICY, WRIST_READ_BUDGET_REVISION
from tests.test_supervised_collection import Camera, plan
from tests.test_supervised_transport import Clock, Controller, Store


class WristBlock:
    """실제 수집기와 전송기를 연결한다. 모의 정책 주입은 수집 계획·해시에 포함되지 않는다."""

    def __init__(self, policy):
        self.clock = Clock()
        self.plan = plan('wrist', 'down', (550,), 47)
        self.camera = Camera(self.clock)
        self.store = Store()
        self.device = Controller(self.clock)
        self.device.boot = self.plan['controllerBootId']
        self.port = SequencePort(self.plan['controllerUrl'], 'test-only', self.device.boot,
                                 self.store, clock=self.clock)
        self.port.opener = self.device
        if policy is not None:
            self.port.execute = partial(self.port.execute, monitor_policy=policy)
        self.guards = []
        self.block = SupervisedCollection(
            self.plan, self.camera, self.port, self.store, clock=self.clock,
            verify_before_run=self.guard, verify_before_send=self.guard)

    def guard(self, camera, pulse):
        self.guards.append((self.device.state, any(self.device.speeds.values()), pulse))
        return True

    def run(self):
        with patch('socket.socket.connect', side_effect=AssertionError('offline only')):
            return self.block.run(plan_digest(self.plan))

    def intents(self, payload):
        return [row['startedAt'] for name, row in self.store.rows.items()
                if name.startswith('http-') and name.endswith('-intent.json') and row['payload'] == payload]


class WristDeadlineCollectionTests(unittest.TestCase):
    policies = (None, WRIST_DEADLINE_POLICY)

    def test_same_read_costs_through_collection_and_quiet_confirmation(self):
        for policy in self.policies:
            with self.subTest(policy=policy):
                b = WristBlock(policy)
                send = b.device.open
                opened = []

                def delayed(request, timeout):
                    if b.device.running and request.data is None:
                        b.clock.sleep(.10)  # 모의 장치의 기본 10ms를 더해 GET 한 번에 110ms
                    if request.data == b'cmd=stop':
                        opened.append(b.clock.monotonic())
                    return send(request, timeout)

                b.device.open = delayed
                report = b.run()
                self.assertEqual(report, b.store.rows['report.json'])
                self.assertEqual((report['status'], report['errors']), ('completed', []))
                self.assertTrue(report['finalIdleOffVerified'] and b.camera.closed)
                trial, = report['trials']
                pulse, = b.plan['pulses']
                validate_execution(trial, pulse)
                self.assertEqual(b.guards, [('ARMED', False, pulse)] * 2)
                self.assertEqual(trial, b.store.rows['trial-001-result.json'])
                self.assertTrue(trial['measurementReady'] and trial['offVerified'])
                self.assertGreaterEqual(trial['quietVerifiedUntil'], trial['offAt'] + 3.)
                self.assertEqual([(e['motor'], e['pwm']) for e in trial['outputTrace'][-5:]],
                                 [(i, 0) for i in range(1, 6)])
                self.assertEqual(len(b.intents({'action': 'run'})), 1)
                # 정상 정리의 두 번째 STOP은 3초 정지 확인 이후다.
                first, cleanup = b.intents({'cmd': 'stop'})
                self.assertEqual(opened, [first, cleanup])
                self.assertGreaterEqual(cleanup, trial['quietVerifiedUntil'])
                self.assertLess(first, trial['offAt'])
                elapsed = first - trial['dispatchAfter']
                if policy:
                    self.assertAlmostEqual(elapsed, .55)
                    self.assertEqual(trial['monitorTimingPolicy'], policy)
                    self.assertEqual(trial['monitorReadBudgetRevision'], WRIST_READ_BUDGET_REVISION)
                    self.assertIs(trial['monitorStatusVerified'], True)
                else:
                    self.assertAlmostEqual(elapsed, .76)
                    self.assertNotIn('monitorTimingPolicy', trial)
                with self.assertRaisesRegex(ValueError, 'one_use'):
                    b.run()
                self.assertEqual(b.device.requests.count(('/sequence', {'action': 'run'})), 1)

    def test_stop_intent_is_not_send_or_driver_off(self):
        b = WristBlock(WRIST_DEADLINE_POLICY)
        save = b.store.write_json
        send = b.device.open
        opened = []

        def persist(name, value):
            save(name, value)
            if name.endswith('-intent.json') and value.get('payload') == {'cmd': 'stop'}:
                b.clock.sleep(.025)

        def delayed(request, timeout):
            if request.data == b'cmd=stop':
                opened.append(b.clock.monotonic())
                b.clock.sleep(.070)
            return send(request, timeout)

        b.store.write_json = persist
        b.device.open = delayed
        report = b.run()
        self.assertEqual(report['status'], 'completed')
        trial, = report['trials']
        intent = b.intents({'cmd': 'stop'})[0]
        self.assertAlmostEqual(intent - trial['dispatchAfter'], .55)
        self.assertAlmostEqual(opened[0] - intent, .025)
        # 이 모의 장치만 RUN 응답과 첫 비영점 쓰기가 동시이며 상승 파형은 모사하지 않는다.
        edges = [e for e in trial['outputTrace'] if e['motor'] == 2]
        self.assertAlmostEqual(edges[-1]['atMs'] - edges[0]['atMs'], 655, delta=1)
        self.assertGreater(trial['offAt'], opened[0] + .07)

    def test_refusal_and_interruption_do_not_repeat_run(self):
        reasons = {
            'guard': 'before_send_verification_rejected',
            'lost_run': 'collection_interrupted_or_failed',
            'timeout': 'collection_interrupted_or_failed',
            'interrupt': 'collection_interrupted_or_failed',
            'unsafe': 'controller_safety_not_ready',
            'camera': 'recording_source_stall',
            'lost_stop': 'pulse_cleanup_failed',
            'off_missing': 'pulse_cleanup_failed',
        }
        for policy in self.policies:
            for fault, reason in reasons.items():
                with self.subTest(policy=policy, fault=fault):
                    b = WristBlock(policy)
                    send = b.device.open
                    attempts = []
                    if fault == 'guard':
                        b.block.verify_before_send = lambda *_: False
                    if fault == 'lost_stop':
                        b.device.fail_stop = True

                    def interrupt(request, timeout):
                        # 응답 유실과 장치 미수신 모두 저장된 의도와 별개로 전송 시도를 센다.
                        if request.data in (b'action=run', b'cmd=stop'):
                            attempts.append(request.data)
                        path = urlsplit(request.full_url).path
                        if b.device.running and request.data is None:
                            if fault == 'interrupt':
                                raise KeyboardInterrupt
                            if fault == 'timeout':
                                b.clock.sleep(timeout)
                                raise TimeoutError('active read')
                            if fault == 'unsafe' and path == '/status':
                                b.device.sensor_age = 200
                        if fault == 'off_missing' and request.data == b'cmd=stop':
                            raise TimeoutError('stop not received')
                        result = send(request, timeout)
                        if request.data == b'action=run':
                            if fault == 'lost_run':
                                raise TimeoutError('lost run reply')
                            if fault == 'camera':
                                b.camera.fail_at = b.clock.monotonic()
                        if request.data == b'cmd=stop':
                            b.device.sensor_age = 20
                        return result

                    b.device.open = interrupt
                    report = b.run()
                    self.assertEqual(report['status'], 'failed')
                    self.assertTrue(report['errors'] and b.camera.closed)
                    self.assertEqual(report['errors'][0]['reason'], reason)
                    if fault in ('lost_run', 'timeout', 'interrupt'):
                        self.assertEqual(report['errors'][0]['type'],
                                         'KeyboardInterrupt' if fault == 'interrupt' else 'TimeoutError')
                    self.assertEqual(report['summary']['measurementCandidates'], 0)
                    trial, = report['trials']
                    self.assertEqual(trial['status'], 'not_dispatched' if fault == 'guard' else 'outcome_unknown')
                    expected = [] if fault == 'guard' else [b'action=run']
                    self.assertEqual(attempts, expected + [b'cmd=stop'])
                    self.assertEqual(b.device.requests.count(('/sequence', {'action': 'run'})), int(fault != 'guard'))
                    self.assertEqual(len(b.intents({'cmd': 'stop'})), 1)
                    self.assertEqual(report['finalIdleOffVerified'], fault not in ('lost_stop', 'off_missing'))
                    self.assertEqual(any(b.device.speeds.values()), fault == 'off_missing')

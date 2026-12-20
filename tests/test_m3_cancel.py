"""임시 원장과 모의 장치에서 전송 후 디스크 오류가 나도 M3 정지는 한 번만 시도한다."""
from concurrent.futures import Future
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import MagicMock, patch

from learning.action_execution import BoundedActionExecutor, M3_OUTPUT_PROFILE
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback
from learning.m3_trial import MeasurementLimits, trial_request
from learning.m3_visual_measurement import baseline
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture, limits, request
from tests.test_m3_maintenance import NEW
from tests.test_m3_trial import proof, sample


class M3CancelTest(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'trial.db'
        old, review = proof()
        self.clock = FakeClock()
        self.clock.now = 10.2
        self.port = FakePort(self.clock)
        self.port.required_profile = M3_OUTPUT_PROFILE
        self.port.allow_rolled_history = True
        self.port.preflight = lambda _: dict(review['current']['outputs'], verifiedOffSequence=5)
        latest = review['current']['outputStatus']
        self.port.m3_preflight_status = dict(latest, state='ARMED', uptimeMs=latest['uptimeMs']+100)
        self.limits = MeasurementLimits(review)
        self.core = self.open_executor()
        self.addCleanup(lambda: self.core.close())
        self.core.journal.insert(old['commandId'], old['fingerprint'], old['request'], old['expiresAt'], {})
        self.core.journal.save(old['commandId'], old['phase'], old['result'])
        self.req = trial_request(NEW)
        self.cid = self.req['commandId']
        self.core.propose(self.req)
        self.pair = dict(sample(2, 10.1), previousPair=sample(1, 10.))
        gate = GripperDispatchGate(threading.Event(), threading.Event())
        ref = baseline([sample(i, 9.4+i*.1)['features'] for i in range(3)])
        self.monitor = MeasurementFeedback(self.req, 's', lambda: self.pair, MagicMock(), gate, 9.2, ref,
                                           clock=self.clock.monotonic, sleep=lambda _: gate.paused.set())
        self.lookup = MagicMock(return_value=Future())
        self.lookup.return_value.set_exception(TimeoutError('lookup lost'))

    def open_executor(self):
        return BoundedActionExecutor(self.path, self.port, self.limits, clock=self.clock)

    def confirm(self):
        return self.core.confirm(self.cid, confirmed_request=self.req, dispatch_guard=self.monitor.guard,
                                 motion_feedback=self.monitor, feedback_deadline=self.monitor.expiry,
                                 lookup_worker=LookupWorkerFixture(self.lookup))

    def lose_camera(self):
        self.pair = dict(fault=True)

    def disk_error(self, *, phase='outcome_unknown', occurrence=1, committed=False):
        save = self.core.journal.save
        def fail(cid, status, result):
            nonlocal occurrence
            if status == phase:
                occurrence -= 1
                if occurrence == 0:
                    if committed:
                        save(cid, status, result)
                    raise OSError('journal full')
            save(cid, status, result)
        with patch.object(self.core.journal, 'save', side_effect=fail), self.assertRaisesRegex(OSError, 'journal full'):
            self.confirm()
        self.assertTrue(self.core.failed)
        self.core.cancel(self.cid)
        self.assertEqual(self.confirm()['executionState'], 'outcome_unknown')
        self.core.close()
        self.core = self.open_executor()
        self.core.cancel(self.cid)
        self.assertTrue(self.confirm()['replayed'])
        self.assertFalse(self.core.journal.readiness()['ready'])

    def verify_one_stop(self):
        self.assertEqual((self.port.posts, self.port.cancels), ([self.req], [self.req]))
        self.assertEqual(self.core.journal.get(self.cid)['phase'], 'outcome_unknown')
        outcome = self.core.result(self.cid)
        self.assertFalse(outcome['automaticRetry'] or outcome['trainingEligible'])

    def test_visual_cancel_reservation_fails_before_io(self):
        self.port.before_submit = self.lose_camera
        self.disk_error()
        self.lookup.assert_not_called()
        self.verify_one_stop()

    def test_lost_submit_ack_and_failed_stop_are_not_replayed(self):
        self.port.failure = 'submit'
        self.disk_error()
        self.lookup.assert_not_called()
        self.verify_one_stop()

    def test_lookup_failure_and_uncertain_commit_do_not_retry(self):
        self.disk_error(committed=True)
        self.lookup.assert_called_once_with(self.req)
        self.verify_one_stop()

    def test_stop_ack_persistence_failure_does_not_send_second_stop(self):
        self.disk_error(occurrence=2)
        self.verify_one_stop()

    def test_failed_visual_cancel_reply_followed_by_disk_error(self):
        self.port.before_submit = self.lose_camera
        def lost(req):
            self.port.cancels.append(req)
            raise TimeoutError('cancel lost')
        self.port.cancel = lost
        self.disk_error(occurrence=2)
        self.verify_one_stop()

    def test_dispatch_reservation_failure_sends_nothing(self):
        self.disk_error(phase='dispatching')
        self.assertFalse(self.port.posts or self.port.cancels)

    def test_normal_failure_still_records_stop_before_io(self):
        def cancel(req):
            self.assertTrue(self.core.result(self.cid)['cancelAttempted'])
            return FakePort.cancel(self.port, req)
        self.port.cancel = cancel
        result = self.confirm()
        self.assertTrue(result['cancelConfirmed'])
        self.assertEqual(result['reason'], 'TimeoutError')
        self.verify_one_stop()

    def test_non_measurement_disk_failure_keeps_prior_behavior(self):
        port = FakePort(self.clock)
        core = BoundedActionExecutor(self.path.with_name('ordinary.db'), port, limits(), clock=self.clock)
        self.addCleanup(core.close)
        req = request()
        core.propose(req)
        save = core.journal.save
        def fail(cid, phase, result):
            if phase == 'outcome_unknown':
                raise OSError('ordinary journal full')
            save(cid, phase, result)
        with patch.object(core.journal, 'save', side_effect=fail), self.assertRaises(OSError):
            core.confirm(req['commandId'], confirmed_request=req, dispatch_guard=lambda _: None,
                         motion_feedback=lambda *_: 'cancel')
        self.assertEqual((port.posts, port.cancels), ([req], []))

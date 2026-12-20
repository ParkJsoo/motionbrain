"""실제 장치·원장 접근 없이 하강 직후의 감독 상승 한 건을 검증한다."""
from copy import deepcopy
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock

from learning.action_execution import BoundedActionExecutor, M3_RETURN_PROFILE
from learning.action_journal import digest
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback
from learning.m3_return_vision import START, baseline
from learning.m3_trial import RETURN_PURPOSE, MeasurementLimits, trial_request, verify_return_trial
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from tests.test_m3_maintenance import NEW, OLD, after, _log, _status
from tests.test_m3_return_review import return_fixture
from tests.test_m3_tracking_fault import mailbox
from tests.test_m3_trial import sample

BOOT = 'd'*32


def fresh(boot=BOOT, start=600):
    cap = dict(after()['capability'], profile=M3_RETURN_PROFILE, bootId=boot)
    return dict(after(), capability=cap, initialCapability=deepcopy(cap), outputs=_log(boot),
                initialStatus=_status(boot, 5, start), outputStatus=_status(boot, 5, start+100))


def pair(i, t):
    return dict(sample(i, t), features=dict(sideMode=START, sideX=861., sideY=621., span=69.,
        markX=896., markY=626., anchorX=1666.5, anchorY=730., gap=133.,
        leftX=90., leftY=111., rightX=223., rightY=109.))


class ReturnTrialTests(unittest.TestCase):
    def setUp(self):
        self.rows, self.res, before = return_fixture()
        report = dict(beforeCanonicalSha256=digest(before), originalOutcome='outcome_unknown',
                      journalChanged=False, executionAuthorized=False, trainingEligible=False,
                      purpose=RETURN_PURPOSE, after=fresh())
        self.proof = dict(before=before, report=report, confirmedReportSha256=digest(report),
                          sameControllerVerified=True, operatorReviewed=True, trainingEligible=False,
                          originalOutcomeChanged=False, priorCommandChanged=False, purpose=RETURN_PURPOSE,
                          poseReference=deepcopy(self.rows[-1]['request']['m3Review']['before']),
                          current=fresh(start=1200))
        self.req = trial_request(BOOT, returning=True)
        self.clock = FakeClock()
        self.clock.now = 10.2
        self.port = Mock(required_profile=M3_RETURN_PROFILE, allow_rolled_history=True)
        path = Path(self.enterContext(tempfile.TemporaryDirectory()))/'fixture.db'
        self.core = BoundedActionExecutor(path, self.port, MeasurementLimits(self.proof), clock=self.clock)
        self.addCleanup(self.core.close)
        self.journal = self.core.journal
        for r in self.rows:
            self.journal.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
            self.journal.save(r['commandId'], r['phase'], r['result'])

    def test_single_use_separate_epoch_preserves_original_block(self):
        self.assertEqual(verify_return_trial(self.rows, self.res, self.proof), self.req)
        with self.assertRaises(ValueError):
            self.core.propose(trial_request(BOOT))
        self.core.propose(self.req)
        cid = self.req['commandId']
        self.assertIsNone(self.journal.reserve(cid)[1])
        self.assertEqual(self.journal.reserve(cid)[1], 'proposal_already_consumed')
        self.assertEqual(self.journal.records()[:-1], self.rows)
        self.assertFalse(self.journal.readiness()['ready'])
        self.assertFalse(self.port.mock_calls)

    def test_no_reused_boot_or_other_profile_or_replacement_review(self):
        for boot in (OLD, NEW):
            proof = deepcopy(self.proof)
            proof['report']['after'] = fresh(boot)
            proof.update(confirmedReportSha256=digest(proof['report']), current=fresh(boot, 1200))
            with self.assertRaises(ValueError):
                verify_return_trial(self.rows, self.res, proof)
        for mutate in (lambda p:p.update(purpose=None), lambda p:p.update(priorCommandChanged=0),
                       lambda p:p.update(poseReference={}), lambda p:p.update(current=after()),
                       lambda p:p.update(current=fresh(start=700)), lambda p:p.update(operatorReviewed=False),
                       lambda p:p['current']['outputStatus']['shoulderAngle'].update(angleDeg=195.)):
            proof = deepcopy(self.proof)
            mutate(proof)
            self.core.limits = MeasurementLimits(proof)
            with self.assertRaises(ValueError):
                self.core.propose(self.req)
        self.assertEqual(self.journal.records(), self.rows)
        self.assertFalse(self.port.mock_calls)

    def test_unauthorized_reservation_and_rewritten_previous_command_block(self):
        self.core.propose(self.req)
        prior = self.rows[-1]
        self.journal.save(prior['commandId'], prior['phase'], dict(prior['result'], cancelConfirmed=False))
        self.assertEqual(self.journal.reserve(self.req['commandId'])[1], 'unresolved_outcome_unknown')
        self.assertFalse(self.port.mock_calls)

    def test_first_rise_stops_once_even_if_cancel_reply_is_lost(self):
        fake = FakePort(self.clock)
        current = self.proof['current']
        self.port.transport, self.port.host_clock_id = fake.transport, fake.host_clock_id
        self.port.m3_preflight_status = dict(current['outputStatus'], state='ARMED', uptimeMs=1600)
        self.port.preflight.return_value = dict(current['outputs'], verifiedOffSequence=5)
        self.port.submit.side_effect = fake.submit
        self.port.cancel.side_effect = TimeoutError()
        still = dict(pair(2, 10.1), previousPair=pair(1, 10.))
        gate = GripperDispatchGate(threading.Event(), threading.Event())
        reference = baseline([pair(i, 9.4+i*.1)['features'] for i in range(3)])

        def latest():
            if not self.port.submit.called:
                return still
            return dict(fault=True, trackingFailure=dict(reason='m3_return_rise_observed'))

        feedback = MeasurementFeedback(self.req, 's', latest, mailbox(), gate, 9.2, reference,
            clock=self.clock.monotonic, sleep=lambda _:gate.paused.set())
        self.addCleanup(feedback.close)
        self.core.propose(self.req)
        result = self.core.confirm(self.req['commandId'], confirmed_request=self.req, motion_feedback=feedback,
            dispatch_guard=feedback.guard, feedback_deadline=feedback.expiry, lookup_worker=LookupWorkerFixture(Mock()))
        self.assertIn('m3_return_rise_observed', feedback.abort)
        self.assertEqual(result['executionState'], 'outcome_unknown')
        self.assertTrue(result['cancelAttempted'])
        self.assertFalse(result['cancelConfirmed'])
        self.assertFalse(result['trainingEligible'])
        self.assertIsNotNone(self.journal.reserve(self.req['commandId'])[1])
        self.port.reserve_sample.assert_not_called()
        self.port.submit.assert_called_once_with(self.req)
        self.port.cancel.assert_called_once_with(self.req)
        self.assertEqual(self.journal.records()[:-1], self.rows)

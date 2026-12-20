"""가상 원장에서만 이전 두 취소와 독립 하강 한 건의 결속을 검사한다."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

from learning.action_execution import BoundedActionExecutor, M3_SAMPLE_PROFILE, canonical_request
from learning.action_journal import digest
from learning.m3_sample_vision import REGISTERED, START, baseline
from learning.m3_trial import (MeasurementLimits, RESAMPLE_PURPOSE, RETURN_PURPOSE, SAMPLE_PURPOSE,
                               trial_request, verify_sample_entry, verify_sample_trial)
from tests.test_m3_maintenance import NEW, OLD
from tests.test_m3_return_review import cancelled_fixture, return_fixture
from tests.test_m3_return_trial import BOOT, fresh
from tests.test_m3_trial import confirm_measurement, sample

FRESH = 'c' * 32


def review(rows, before, purpose, boot):
    def reading(start):
        data = fresh(boot, start)
        if purpose in (SAMPLE_PURPOSE, RESAMPLE_PURPOSE):
            for key in ('initialCapability', 'capability'):
                data[key]['profile'] = M3_SAMPLE_PROFILE
        return data

    report = dict(beforeCanonicalSha256=digest(before), originalOutcome='outcome_unknown',
                  journalChanged=False, executionAuthorized=False, trainingEligible=False,
                  purpose=purpose, after=reading(600))
    return dict(before=before, report=report, confirmedReportSha256=digest(report),
                sameControllerVerified=True, operatorReviewed=True, trainingEligible=False,
                originalOutcomeChanged=False, priorCommandChanged=False, purpose=purpose,
                poseReference=deepcopy(rows[1]['request']['m3Review']['before']), current=reading(1200))


def frame(i, ts, y=554, ack=None):
    pair = sample(i, ts, ack=ack)
    f = pair['features']
    f.update(sideMode=START, sideX=771., sideY=y+47., span=67., markX=802.85, markY=y+49.75,
             rightX=223., gap=133., anchorX=1584., anchorY=735.75)
    if ack is not None:
        pair['activeCommandId'] = trial_request(FRESH, sampling=True)['commandId']
        f.update(sideMode=REGISTERED, colorAnchorX=1584.)
    return pair


class SampleTests(unittest.TestCase):
    def setUp(self):
        rows, _, before = return_fixture()
        up = review(rows, before, RETURN_PURPOSE, BOOT)
        self.rows, self.res, self.before = cancelled_fixture(rows, up, BOOT, rise=True)
        self.proof = review(self.rows, self.before, SAMPLE_PURPOSE, FRESH)
        self.original = self.rows[0]
        self.request = trial_request(FRESH, sampling=True)
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'sample.db'
        self.port = Mock()
        self.executor = BoundedActionExecutor(path, self.port, MeasurementLimits(self.proof))
        self.addCleanup(self.executor.close)
        self.j = self.executor.journal
        for r in self.rows:
            self.j.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
            self.j.save(r['commandId'], r['phase'], r['result'])

    def test_pre_arm_capture_failure_only_with_unspent_request_and_continuous_idle(self):
        def reading(t):
            result = fresh(FRESH, t)
            for k in ('initialCapability', 'capability'):
                result[k]['profile'] = M3_SAMPLE_PROFILE
            return result
        events = dict(session='s', after=[], verifiedOff=False, disarmed=False, trainingEligible=False,
                      autonomous=False, measurementVerified=False, outputWindowVerified=False,
                      sampleStatus='incomplete', captureExit='capture_process_failed', error='ValueError')
        def check(*, rows=None, request=None, at=2000, change=None, **post):
            raw = json.dumps(dict(events, **(change or {}))).encode()
            evidence = dict(armAttempted=False, dispatchAttempted=False, read=reading(1600),
                            eventsSha256=sha256(raw).hexdigest(), snapshotSha256=digest(self.rows))
            evidence.update(post)
            return verify_sample_entry(self.rows if rows is None else rows, self.res,
                dict(self.proof, current=reading(at)), prior=self.proof, request=request or self.request,
                events_raw=raw, post=evidence)
        self.assertEqual(check(), self.request)
        for kwargs in (dict(armAttempted=True), dict(dispatchAttempted=0), dict(eventsSha256='x'),
                       dict(at=1700), dict(read=reading(1200)), dict(read=fresh(BOOT, 1600)),
                       dict(request=trial_request(NEW, sampling=True)), dict(snapshotSha256='x'),
                       dict(change=dict(armAttempt=0)), dict(change=dict(result=None)),
                       dict(change=dict(after=[{}])), dict(change=dict(entry=[]))):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                check(**kwargs)
        self.executor.propose(self.request)
        with self.assertRaises(ValueError):
            check(rows=self.j.records(), snapshotSha256=digest(self.j.records()))
        self.assertFalse(self.port.mock_calls)

    def test_new_profile_does_not_admit_old_request_boot_or_changed_prior(self):
        self.assertEqual(verify_sample_trial(self.rows, self.res, self.proof), self.request)
        for boot in (OLD, NEW, BOOT):
            with self.assertRaises(ValueError):
                verify_sample_trial(self.rows, self.res, review(self.rows, self.before, SAMPLE_PURPOSE, boot))
        for wrong in (trial_request(FRESH), trial_request(FRESH, returning=True)):
            with self.assertRaises(ValueError):
                self.executor.propose(wrong)
        for mutation in (dict(durationMs=1000), dict(pwm=-178), dict(bootId=BOOT), dict(motor=2)):
            with self.assertRaises(ValueError):
                canonical_request(dict(self.request, **mutation))
        for mutate in (lambda p: p.update(operatorReviewed=1), lambda p: p.update(purpose=RETURN_PURPOSE),
                       lambda p: p.update(current=fresh(FRESH, 1200)), lambda p: p.update(poseReference={}),
                       lambda p: p.update(priorCommandChanged=True),
                       lambda p: p['current']['initialStatus']['shoulderAngle'].update(angleDeg=195.)):
            changed = deepcopy(self.proof)
            mutate(changed)
            self.executor.limits = MeasurementLimits(changed)
            with self.assertRaises(ValueError):
                self.executor.propose(self.request)
        self.assertEqual(self.j.records(), self.rows)
        self.assertFalse(self.port.mock_calls)

    def test_rehashed_proof_does_not_bypass_cancel_stop_or_capture_evidence(self):
        for mutate in (lambda e: e.update(abort=None), lambda e: e.update(verifiedOff=1),
                       lambda e: e['result'].update(lookupOutstandingAtCancel=False),
                       lambda e: e['postRecord'].update(state='completed'),
                       lambda e: e['after'][1]['json']['entries'][-6].update(pwm=-178),
                       lambda e: e['after'][4]['json'].update(state='ARMED')):
            changed = deepcopy(self.before)
            mutate(changed['events'])
            with self.assertRaises(ValueError):
                verify_sample_trial(self.rows, {}, review(self.rows, changed, SAMPLE_PURPOSE, FRESH))

    def test_locked_reservation_rechecks_history_and_requires_feedback(self):
        self.executor.propose(self.request)
        prior = self.rows[-1]
        self.j.save(prior['commandId'], prior['phase'], dict(prior['result'], cancelConfirmed=False))
        self.assertEqual(self.j.reserve(self.request['commandId'])[1], 'unresolved_outcome_unknown')
        self.assertFalse(self.port.mock_calls)

    def test_expired_operator_confirmation_before_submit_is_unsent(self):
        self.port.reserve_sample.return_value = False
        result, _ = confirm_measurement(self, M3_SAMPLE_PROFILE, baseline, frame)
        self.port.reserve_sample.assert_called_once_with(self.request)
        self.port.submit.assert_not_called()
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertFalse(result['dispatchAttempted'])
        self.assertEqual(self.j.reserve(self.request['commandId'])[1], 'proposal_already_consumed')

    def test_single_complete_window_with_new_frames_keeps_general_lock(self):
        self.port.reserve_sample.return_value = True
        output = deepcopy(self.proof['current']['outputs'])
        for i, pwm in enumerate([*range(10, 171, 10), 178]):
            output['entries'].append(dict(sequence=6+i, actionOrdinal=1, motor=3, pwm=pwm,
                                          atMs=100001+50*i, reason='driver_write'))
        for i, motor in enumerate((3, 1, 2, 3, 4, 5)):
            output['entries'].append(dict(sequence=24+i, actionOrdinal=1, motor=motor, pwm=0,
                                          atMs=101100, reason='forced_off'))
        self.port.outputs.return_value = output
        result, feedback = confirm_measurement(self, M3_SAMPLE_PROFILE, baseline, frame)
        self.assertEqual(result['action']['record']['state'], 'completed')
        self.assertFalse(result['trainingEligible'])
        self.assertEqual([v['delta']['deltaY'] for v in feedback.trace], [2, 4, 6, 8, 10])
        self.port.submit.assert_called_once_with(self.request)
        self.port.reserve_sample.assert_called_once_with(self.request)
        self.assertEqual(self.j.records()[:-1], self.rows)
        self.assertEqual(self.j.reserve(self.request['commandId'])[1], 'proposal_already_consumed')
        with self.assertRaises(ValueError):
            self.executor.propose(self.request)

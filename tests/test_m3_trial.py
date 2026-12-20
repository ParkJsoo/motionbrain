"""실제 원장과 장치를 열지 않고 정비 후 단발의 허용 범위를 확인한다."""
import multiprocessing
from concurrent.futures import Future
from copy import deepcopy
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock

from learning.action_execution import BoundedActionExecutor, M3_OUTPUT_PROFILE
from learning.action_journal import digest
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback, stable_samples
from learning.m3_trial import MeasurementLimits, trial_request
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from tests.test_m3_maintenance import after, before, NEW


def proof():
    r, e = before()
    e.update(snapshotSha256=digest([r]), resolutionSnapshotSha256=digest({}))
    report = dict(after=after(), executionAuthorized=False, trainingEligible=False,
                  originalOutcome='outcome_unknown', journalChanged=False, beforeCanonicalSha256=digest(e))
    current = after()
    current['initialStatus']['uptimeMs'] += 600
    current['outputStatus']['uptimeMs'] += 600
    return r, dict(before=e, report=report, confirmedReportSha256=digest(report),
                   sameControllerVerified=True, operatorReviewed=True, trainingEligible=False,
                   originalOutcomeChanged=False, current=current)


class IsolationTest(unittest.TestCase):
    def setUp(self):
        self.original, p = proof()
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'j.db'
        self.port = Mock()
        self.executor = BoundedActionExecutor(path, self.port, MeasurementLimits(p))
        self.addCleanup(self.executor.close)
        self.j = self.executor.journal
        r = self.original
        self.j.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
        self.j.save(r['commandId'], r['phase'], r['result'])
        self.request = trial_request(NEW)

    def test_only_reviewed_boot_no_general_unblock_or_retry(self):
        self.assertFalse(self.j.readiness()['ready'])
        self.executor.propose(self.request)
        cid = self.request['commandId']
        self.assertIsNone(self.j.reserve(cid)[1])
        self.assertEqual(self.j.reserve(cid)[1], 'proposal_already_consumed')
        self.assertEqual(self.j.get(self.original['commandId']), self.original)
        self.assertFalse(self.j.readiness()['ready'])
        self.assertEqual(self.port.mock_calls, [])

    def test_bad_proof_before_proposal(self):
        p = self.executor.limits.proof
        for change in (lambda v:v.update(operatorReviewed=False), lambda v:v.update(sameControllerVerified=1),
                       lambda v:v.update(confirmedReportSha256='c'*64),
                       lambda v:v.update(current=v['report']['after']),
                       lambda v:v['current']['outputs']['entries'][0].update(atMs=0),
                       lambda v:v['current']['initialCapability'].update(active=True),
                       lambda v:v['current']['initialStatus']['shoulderAngle'].update(angleDeg=270),
                       lambda v:v['before'].update(snapshotSha256='f'*64)):
            v = deepcopy(p)
            change(v)
            self.executor.limits = MeasurementLimits(v)
            with self.assertRaises(ValueError):
                self.executor.propose(self.request)
        self.assertEqual(self.j.records(), [self.original])
        self.assertFalse(self.port.mock_calls)

    def test_feedback_mandatory_and_failed_proposal_stays_consumed(self):
        self.executor.propose(self.request)
        for attempt in range(2):
            result = self.executor.confirm(self.request['commandId'], confirmed_request=self.request,
                                           dispatch_guard=lambda _: None)
            self.assertFalse(result['dispatchAttempted'])
            self.assertEqual(result.get('replayed', False), bool(attempt))
        self.assertFalse(self.port.mock_calls)

    def _confirm_measurement(self, on_final_read=None):
        from learning.m3_visual_measurement import baseline
        clock = self.executor.clock = FakeClock()
        clock.now = 10.2
        self.executor.poll_interval = .2
        fake = FakePort(clock)
        current = self.executor.limits.proof['current']
        self.port.required_profile = M3_OUTPUT_PROFILE
        self.port.allow_rolled_history = True
        self.port.transport, self.port.host_clock_id = fake.transport, fake.host_clock_id
        self.port.m3_preflight_status = dict(current['outputStatus'], state='ARMED', uptimeMs=1600)
        self.port.preflight.return_value = dict(current['outputs'], verifiedOffSequence=5)
        self.port.submit.side_effect = fake.submit

        def lookup(request):
            elapsed = round((clock.now - 10.2) * 1000)
            record = dict(fake.last_record, elapsedMs=elapsed)
            if elapsed >= 1100:
                record.update(state='completed', reason='m3_stop_window', outputOff=True,
                              elapsedMs=1100, endedAtMs=record['startedAtMs'] + 1100)
            reply = Future()
            reply.set_result(record)
            return reply

        worker = LookupWorkerFixture(lookup)
        worker.check_ready = Mock(wraps=worker.check_ready)
        pair = dict(sample(2, 10.1), previousPair=sample(1, 10.))

        def latest():
            # 마지막 영상 조회는 조회 작업자 준비 확인 뒤, 전송 전에만 일어난다.
            if worker.check_ready.called and not self.port.submit.called and on_final_read:
                on_final_read(clock)
            if worker.pending is None:
                return pair
            step = round((clock.now - 10.2) / .2)
            return sample(2 + step, clock.now - .1, 554 + 2*step, ack=10.2)

        gate = GripperDispatchGate(threading.Event(), threading.Event())
        reference = baseline([sample(i, 9.4+i*.1)['features'] for i in range(3)])
        feedback = MeasurementFeedback(self.request, 's', latest, multiprocessing.Array('c', 8192),
            gate, 9.2, reference, clock=clock.monotonic, sleep=lambda _:gate.paused.set())
        self.addCleanup(feedback.close)
        self.executor.propose(self.request)
        result = self.executor.confirm(self.request['commandId'], confirmed_request=self.request,
            dispatch_guard=feedback.guard, motion_feedback=feedback, lookup_worker=worker,
            feedback_deadline=feedback.expiry)
        self.assertEqual(self.j.get(self.original['commandId']), self.original)
        self.assertFalse(self.j.readiness()['ready'])
        self.port.cancel.assert_not_called()
        return result, feedback

    def test_stop_during_final_pair_read_prevents_submit(self):
        result, _ = self._confirm_measurement(lambda _: self.executor.request_stop())
        self.assertTrue(self.executor.stop_requested.is_set())
        self.assertEqual((result['executionState'], result['reason']), ('not_sent', 'InterruptedError'))
        self.assertFalse(result['dispatchAttempted'])
        self.port.submit.assert_not_called()

    def test_confirmation_expires_during_final_read_with_fresh_images(self):
        self.executor.ttl = .1
        result, feedback = self._confirm_measurement(lambda clock: clock.sleep(.11))
        self.assertGreater(feedback.expiry() - self.executor.clock.now, .4)
        self.assertEqual((result['executionState'], result['reason']), ('not_sent', 'ValueError'))
        self.assertFalse(result['dispatchAttempted'])
        self.port.submit.assert_not_called()

    def test_single_submit_with_live_feedback_and_verified_output_window(self):
        output = deepcopy(self.executor.limits.proof['current']['outputs'])
        for i, pwm in enumerate([*range(10, 171, 10), 178]):
            output['entries'].append(dict(sequence=6+i, actionOrdinal=1, motor=3, pwm=pwm,
                                          atMs=100001+50*i, reason='driver_write'))
        for i, motor in enumerate((3, 1, 2, 3, 4, 5)):
            output['entries'].append(dict(sequence=24+i, actionOrdinal=1, motor=motor, pwm=0,
                                          atMs=101100, reason='forced_off'))
        self.port.outputs.return_value = output
        result, feedback = self._confirm_measurement()
        self.port.submit.assert_called_once_with(self.request)
        self.assertEqual((result['executionState'], result['reason']), ('known_terminal', 'controller_output_off'))
        self.assertEqual(result['action']['outputLog']['entries'], output['entries'][5:])
        self.assertEqual([v['delta']['deltaY'] for v in feedback.trace], [2, 4, 6, 8, 10])
        self.assertFalse(result['physicalArrivalVerified'])
        self.assertFalse(result['trainingEligible'])

    def test_explicit_proof_required_even_for_matching_request(self):
        import hashlib
        import json
        r = self.request
        fingerprint = hashlib.sha256(json.dumps(r, sort_keys=True).encode()).hexdigest()
        self.j.insert(r['commandId'], fingerprint, dict(executorSchema=self.original['request']['executorSchema'],
                                                      action=r, createdMonotonic=2.), 22., {})
        self.assertEqual(self.j.reserve(r['commandId'])[1], 'unresolved_outcome_unknown')


def sample(i, ts, y=554, ack=None):
    clock = dict(sourceEarliest=ts, sourceLatest=ts+.02, availableAt=ts+.03)
    registration = {} if ack is None else dict(anchorFrameId='a2', anchorMargin=.02, anchorScore=.998,
                                                colorAnchorX=1660.)
    return dict(session='s', action='observe', reason='supervised_m3', decidedAt=ts+.04,
                frameId='a'+str(i), nearFrameId='b'+str(i), extClock=clock, nearClock=clock,
                activeCommandId=None if ack is None else trial_request(NEW)['commandId'],
                activeAcknowledgedAt=ack, features=dict(sideMode='paired_markers_with_distal_yellow',
                    sideX=829., sideY=y, span=68., markX=857., markY=y+10, anchorX=1660., anchorY=729.,
                    leftX=90., leftY=111., rightX=222., rightY=109., gap=132., **registration))


class FeedbackTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.2
        self.pair = dict(sample(2, 10.1), previousPair=sample(1, 10.))
        gate = GripperDispatchGate(threading.Event(), threading.Event())
        self.req = trial_request(NEW)
        from learning.m3_visual_measurement import baseline
        ref = baseline([sample(i, 9.4+i*.1)['features'] for i in range(3)])
        self.f = MeasurementFeedback(self.req, 's', lambda:self.pair,
            multiprocessing.Array('c', 8192), gate, 9.2, ref,
            clock=lambda:self.now, sleep=lambda _:gate.paused.set())

    def test_post_ack_images_and_expiry(self):
        self.f.guard(self.req)
        self.assertEqual(self.f(self.req, 10.2), 'continue')
        self.now = 10.53
        self.pair = sample(3, 10.4, 563, ack=10.2)
        self.assertEqual(self.f(self.req, 10.2), 'continue')
        self.assertEqual(self.f.trace[0]['delta']['deltaY'], 9)
        self.now = 11.1
        self.assertEqual(self.f(self.req, 10.2), 'cancel')
        self.f.close()

    def test_reference_and_pause_required_until_submit(self):
        ref = self.f.reference
        self.f.reference = self.pair['features']
        with self.assertRaisesRegex(ValueError, 'baseline_required'):
            self.f.guard(self.req)
        self.f.close()
        self.f.gate.paused.clear()  # capture worker exits its pause
        self.f.reference = ref
        self.f.guard(self.req)
        self.assertEqual(self.f.expiry(), self.f.deadline)
        self.now += .22
        with self.assertRaisesRegex(ValueError, 'reserve_missing'):
            self.f.verify_dispatch(self.req)

    def test_no_substitute_callbacks_or_rewritten_initial_stops(self):
        _, p = proof()
        binding = dict(action=self.req, m3Review=p)
        limits = MeasurementLimits(p)
        limits.verify_monitor(binding, self.f, self.f.guard, self.f.expiry)
        for callbacks in ((self.f, lambda r: None, self.f.expiry), (lambda r, a: 'continue',
                          self.f.guard, self.f.expiry), (self.f, self.f.guard, lambda: 123.)):
            with self.assertRaises(ValueError):
                limits.verify_monitor(binding, *callbacks)
        outputs = dict(p['current']['outputs'], verifiedOffSequence=5)
        status = dict(p['current']['outputStatus'], state='ARMED', uptimeMs=1600)
        limits.verify_initial_outputs(outputs, status)
        with self.assertRaises(ValueError):
            limits.verify_initial_outputs(outputs, dict(status, shoulderAngle=dict(status['shoulderAngle'], angleDeg=270)))
        with self.assertRaises(ValueError):
            limits.verify_initial_outputs(outputs, dict(status, uptimeMs=1300))
        for entry in outputs['entries']:
            entry['atMs'] += 20
        with self.assertRaises(ValueError):
            limits.verify_initial_outputs(outputs, status)

    def test_wrong_time_or_binding_and_lost_camera_cancel(self):
        self.f.guard(self.req)
        self.f(self.req, 10.2)
        self.now = 10.5
        for p in (sample(3, 10.18, ack=10.2), sample(3, 10.3, ack=10.21),
                  sample(3, 10.3, 545, 10.2), dict(sample(3, 10.3, ack=10.2), nearFrameId='b2'),
                  dict(fault=True)):
            self.pair = p
            self.f.abort = None
            self.assertEqual(self.f(self.req, 10.2), 'cancel')
        self.assertFalse(self.f.trace)

    def test_replacing_dispatch_anchor_cancels(self):
        self.f.guard(self.req)
        self.f(self.req, 10.2)
        self.now = 10.5
        self.pair = sample(3, 10.3, ack=10.2)
        self.pair['features']['anchorFrameId'] = 'a1'
        self.assertEqual(self.f(self.req, 10.2), 'cancel')
        self.assertFalse(self.f.trace)

    def test_expired_previous_sample_refuses_dispatch(self):
        self.pair['previousPair'] = sample(1, 9.4)
        with self.assertRaises(ValueError):
            self.f.guard(self.req)

    def test_settled_samples_require_new_pair_after_off(self):
        seq = iter([sample(1, 10.1), sample(2, 10.3), sample(3, 10.4), sample(4, 10.5)])
        v = stable_samples(lambda:next(seq), 's', 10.2, 3, clock=lambda:10.6, sleep=lambda _:None)
        self.assertEqual(len(v), 3)
        self.assertEqual(v[0]['frameId'], 'a2')

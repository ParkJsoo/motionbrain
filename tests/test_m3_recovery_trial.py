"""가상 원장의 세 번째 취소 이후에만 새 상승과 별도 부팅의 하강을 심사한다."""
from copy import deepcopy
from functools import lru_cache
from hashlib import sha256
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, call

from learning.action_execution import BoundedActionExecutor, M3_RETURN_PROFILE
from learning.action_journal import digest
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback
from learning.m3_return_review import verify_recovery_before, verify_resample_before
from learning.m3_trial import (MeasurementLimits, RECOVERY_PURPOSE, RESAMPLE_PURPOSE,
                               RETURN_PURPOSE, SAMPLE_PURPOSE, trial_request, verify_measurement,
                               verify_recovery_trial, verify_resample_trial)
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from tests.test_m3_maintenance import OLD, NEW
from tests.test_m3_return_review import cancelled_fixture
from tests.test_m3_return_trial import BOOT
from tests.test_m3_sample_trial import FRESH, review
from tests.test_m3_tracking_fault import mailbox
from tests.test_m3_trial import proof, sample


RISE = '1' * 32
DESCENT = '2' * 32


def reference(boot, *, returning):
    idle = dict(boot=boot, session='capture', firstFrameId='capture:0',
                pairsSha256='6'*64, firstGraySha256='7'*64)
    background = dict(firstGraySha256='7'*64, tracked=120, candidates=140, quadrants=[30]*4,
                      matrix=[[1., 0., .25], [0., 1., 0.]],
                      measurementDrift=.25, relativeDrift=0., cornerDrift=.25)
    return dict(sideMode='m3_pose_return_start' if returning else 'm3_sample_start',
                pairCount=4, idleReference=idle, background=background)


def history(*, prefix=0):
    unknown, down = proof()
    rows = []
    for i in range(prefix):
        action = dict(unknown['request']['action'], motor=1, commandId='historical-'+str(i))
        rows.append(dict(unknown, commandId=action['commandId'], phase='not_sent', result={},
                         request=dict(unknown['request'], action=action),
                         fingerprint=sha256(json.dumps(action, sort_keys=True).encode()).hexdigest()))
    rows.append(unknown)
    down['before']['snapshotSha256'] = digest(rows)
    down['report']['beforeCanonicalSha256'] = digest(down['before'])
    down['confirmedReportSha256'] = digest(down['report'])
    rows, _, before = cancelled_fixture(rows, down, NEW, rise=False)
    up = review(rows[-2:], before, RETURN_PURPOSE, BOOT)
    rows, _, before = cancelled_fixture(rows, up, BOOT, rise=True)
    sample = review(rows[-3:], before, SAMPLE_PURPOSE, FRESH)
    rows, _, before = cancelled_fixture(rows, sample, FRESH, rise=False, sampling=True)
    events = before['events']
    ref = reference(FRESH, returning=False)
    ref['background'] = dict(firstGraySha256='7'*64, cornerDrift=.4)
    events.update(abort='ValueError m3_tracking_failed_m3_sample_marker_changed',
                  session='capture', reference=ref, idleReference=deepcopy(ref['idleReference']),
                  outputWindowVerified=False, sampleStatus='incomplete')
    rows[-1]['result']['lookupOutstandingAtCancel'] = True
    events['result'] = deepcopy(rows[-1]['result'])
    before['snapshotSha256'] = digest(rows)
    return rows, before


@lru_cache(maxsize=1)
def recovery_observations():
    from learning import m3_pose_return_vision as vision
    from learning.open_side_approach import LEGACY_SIDE_VIEW as VIEW
    from tests.test_m3_pose_return_vision import scene
    side, near = scene()
    idle = vision.IdleReference('s', RISE, 7.)
    for i in range(4):
        item = sample(i, 8.+.1*i)
        del item['features']
        idle.add(side, near, VIEW, item, clock=lambda: item['decidedAt'])
    features = vision.measure(side, near, VIEW, idle=idle)
    entry = [dict(sample(4+i, 9.+.1*i), features=deepcopy(features)) for i in range(4)]
    start = [dict(sample(8+i, 9.81+.07*i), features=deepcopy(features)) for i in range(4)]
    reference = vision.baseline([p['features'] for p in start])
    dispatch = dict(sample(12, 10.1), features=deepcopy(features), previousPair=deepcopy(start[-1]))
    anchor = vision.FixedAnchor(side, dispatch['frameId'], features)
    cid = trial_request(RISE, returning=True)['commandId']
    last = dict(sample(13, 10.62, ack=10.25), activeCommandId=cid,
                features=vision.measure(side, near, VIEW, idle=idle, anchor=anchor))
    failure = dict(sample(14, 11., ack=10.25), activeCommandId=cid, action='hold',
                   reason='m3_tracking_failed', fault=True, evidenceOnly=True,
                   controlEligible=False, trainingEligible=False)
    del failure['features']
    failure['trackingFailure'] = dict(reason='m3_return_rise_observed', commandId=cid,
                                      frameId=failure['frameId'], nearFrameId=failure['nearFrameId'])
    delta = vision.check_motion(reference, last['features'], dispatch['features'])
    return dict(session='s', idleBoundary=7., idleReference=deepcopy(reference['idleReference']),
                reference=reference, entry=entry, start=start, lastPair=last, dispatchPair=deepcopy(dispatch),
                feedbackDeadline=10.62+.69, trace=[dict(pair=deepcopy(last), acceptedAt=10.7, delta=delta)],
                failurePair=failure, failureReceivedAt=11.08), dispatch


def recovered(*, count=13, outstanding=True):
    rows, before = history()
    climb = review(rows, before, RECOVERY_PURPOSE, RISE)
    rows, _, before = cancelled_fixture(rows, climb, RISE, rise=True, count=count)
    rows[-1]['result']['lookupOutstandingAtCancel'] = outstanding
    before['events'].update(deepcopy(recovery_observations()[0]), result=deepcopy(rows[-1]['result']))
    before['snapshotSha256'] = digest(rows)
    return rows, before


class RecoveryTrialTests(unittest.TestCase):
    def executor(self, rows, proof):
        path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'synthetic.db'
        executor = BoundedActionExecutor(path, Mock(), MeasurementLimits(proof))
        self.addCleanup(executor.close)
        for r in rows:
            executor.journal.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
            executor.journal.save(r['commandId'], r['phase'], r['result'])
        return executor

    def test_exact_four_row_suffix_on_147_row_journal_preserves_general_lock(self):
        rows, before = history(prefix=143)
        self.assertEqual(len(rows), 147)
        self.assertEqual(verify_recovery_before(rows, {}, before), trial_request(FRESH, sampling=True))
        value = review(rows[-4:], before, RECOVERY_PURPOSE, RISE)
        command = trial_request(RISE, returning=True)
        self.assertEqual(verify_recovery_trial(rows, {}, value), command)
        core = self.executor(rows, value)
        core.propose(command)
        self.assertIsNone(core.journal.reserve(command['commandId'])[1])
        self.assertEqual(core.journal.reserve(command['commandId'])[1], 'proposal_already_consumed')
        self.assertEqual(core.journal.records()[:-1], rows)
        self.assertIn(dict(commandId=rows[-4]['commandId'], reason='unresolved_outcome_unknown'),
                      core.journal.readiness()['blockers'])
        with self.assertRaises(ValueError):
            core.propose(command)
        self.assertFalse(core.port.mock_calls)

    def test_recovery_rejects_prior_profiles_stale_boot_changed_rows_or_freshly_rehashed_evidence(self):
        rows, before = history()
        for boot in (OLD, NEW, BOOT, FRESH):
            with self.subTest(boot=boot), self.assertRaises(ValueError):
                verify_recovery_trial(rows, {}, review(rows, before, RECOVERY_PURPOSE, boot))
        for purpose in (RETURN_PURPOSE, SAMPLE_PURPOSE, RESAMPLE_PURPOSE):
            with self.subTest(purpose=purpose), self.assertRaises(ValueError):
                verify_measurement(rows, {}, review(rows, before, purpose, RISE),
                                   trial_request(RISE, returning=True)['commandId'])
        for change in (lambda b: b['events'].update(abort='ValueError m3_camera_lost'),
                       lambda b: b['events'].update(sampleStatus='complete'),
                       lambda b: b['events']['reference']['idleReference'].update(boot=NEW),
                       lambda b: b['events']['reference']['background'].update(firstGraySha256='8'*64),
                       lambda b: b['current']['capability'].update(recordCount=0),
                       lambda b: b['current']['initialStatus'].update(uptimeMs=3000),
                       lambda b: b['current']['outputStatus']['shoulderAngle'].update(angleDeg=191),
                       lambda b: b['current']['outputs']['entries'][-1].update(pwm=1)):
            bad = deepcopy(before)
            change(bad)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_recovery_trial(rows, {}, review(rows, bad, RECOVERY_PURPOSE, RISE))
        for i in range(len(rows)):
            bad = deepcopy(rows)
            bad[i]['phase'] = 'not_sent'
            with self.subTest(i=i), self.assertRaises(ValueError):
                verify_recovery_before(bad, {}, dict(before, snapshotSha256=digest(bad)))
            res = {rows[i]['commandId']: {}}
            with self.subTest(res=i), self.assertRaises(ValueError):
                verify_recovery_before(rows, res, dict(before, resolutionSnapshotSha256=digest(res)))

    def test_recovery_cancellation_requires_real_negative_ramp_and_five_synchronous_stops(self):
        for n in (1, 9, 18):
            rows, before = recovered(count=n, outstanding=n != 9)
            self.assertEqual(verify_resample_before(rows, {}, before), trial_request(RISE, returning=True))
        rows, before = recovered(count=0)
        with self.assertRaises(ValueError):
            verify_resample_before(rows, {}, before)
        rows, before = recovered()
        for change in (lambda e: e.update(abort='ValueError m3_camera_lost'),
                       lambda e: e.update(disarmed=False),
                       lambda e: e['reference']['background'].update(relativeDrift=.5),
                       lambda e: e['reference'].update(sideMode='m3_return_start'),
                       lambda e: e['postRecord'].update(outputOff=False)):
            bad = deepcopy(before)
            change(bad['events'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_resample_before(rows, {}, bad)
        for index, change in ((5, dict(pwm=10)), (-6, dict(pwm=-178)), (-3, dict(pwm=-1)),
                              (-1, dict(motor=1))):
            bad_rows, bad = deepcopy((rows, before))
            log = bad['current']['outputs']
            log['entries'][index].update(change)
            bad['events']['after'][1]['json'] = deepcopy(log)
            bad_rows[-1]['result']['action']['outputLog']['entries'] = deepcopy(log['entries'][5:])
            bad['events']['result'] = deepcopy(bad_rows[-1]['result'])
            bad['snapshotSha256'] = digest(bad_rows)
            with self.subTest(index=index), self.assertRaises(ValueError):
                verify_resample_before(bad_rows, {}, bad)

    def test_only_after_recovery_one_distinct_sample_reservation_with_unchanged_history(self):
        rows, before = recovered()
        for boot in (OLD, NEW, BOOT, FRESH, RISE):
            with self.subTest(boot=boot), self.assertRaises(ValueError):
                verify_resample_trial(rows, {}, review(rows, before, RESAMPLE_PURPOSE, boot))
        value = review(rows, before, RESAMPLE_PURPOSE, DESCENT)
        command = trial_request(DESCENT, sampling=True)
        self.assertEqual(verify_resample_trial(rows, {}, value), command)
        for rewrite in (False, True):
            core = self.executor(rows, value)
            with self.assertRaises(ValueError):
                core.propose(trial_request(DESCENT, returning=True))
            core.propose(command)
            if rewrite:
                r = rows[-1]
                core.journal.save(r['commandId'], r['phase'], dict(r['result'], cancelConfirmed=False))
            reason = core.journal.reserve(command['commandId'])[1]
            self.assertEqual(reason, 'unresolved_outcome_unknown' if rewrite else None)
            self.assertFalse(core.journal.readiness()['ready'])
            self.assertFalse(core.port.mock_calls)

    def test_only_first_fresh_rise_fault_can_support_another_sample(self):
        rows, before = recovered()
        for change in (lambda e: e.pop('failurePair'),
                       lambda e: e['idleReference'].update(boot=OLD),
                       lambda e: e['entry'].pop(),
                       lambda e: e['start'].pop(),
                       lambda e: e['entry'][1].update(session='other'),
                       lambda e: e['start'][1]['features']['idleReference'].update(boot=OLD),
                       lambda e: e['entry'][1].update(fault=True),
                       lambda e: e['start'][2].update(activeCommandId='other'),
                       lambda e: e['start'][2].update(decidedAt=10.3),
                       lambda e: e['entry'][2].update(frameId=e['entry'][0]['frameId']),
                       lambda e: e['lastPair'].update(frameId='other'),
                       lambda e: e.pop('dispatchPair'),
                       lambda e: e['dispatchPair'].update(frameId='other'),
                       lambda e: e['dispatchPair']['previousPair'].update(session='other'),
                       lambda e: e['dispatchPair']['previousPair'].update(frameId=e['failurePair']['frameId']),
                       lambda e: e['dispatchPair']['previousPair'].update(nearFrameId=e['lastPair']['nearFrameId']),
                       lambda e: e['trace'][-1]['delta'].update(deltaY=-1),
                       lambda e: e['trace'][-1].update(acceptedAt=10.1+.69),
                       lambda e: e.update(feedbackDeadline=11.4),
                       lambda e: e['trace'].clear(),
                       lambda e: e['trace'][-1].update(acceptedAt=11.1),
                       lambda e: e.update(failureReceivedAt=11.01),
                       lambda e: e.update(failureReceivedAt=11.13),
                       lambda e: e['failurePair'].update(frameId='later'),
                       lambda e: e['failurePair'].update(nearFrameId='later'),
                       lambda e: e['failurePair'].update(activeCommandId='other'),
                       lambda e: e['failurePair'].update(activeAcknowledgedAt=10.24),
                       lambda e: e['failurePair'].update(session='other'),
                       lambda e: e['failurePair'].update(evidenceOnly=False),
                       lambda e: e['failurePair']['trackingFailure'].update(reason='m3_camera_lost'),
                       lambda e: e['failurePair']['trackingFailure'].update(commandId='other'),
                       lambda e: e['failurePair']['extClock'].update(sourceEarliest=10.25),
                       lambda e: e['failurePair']['nearClock'].update(sourceEarliest=10.63),
                       lambda e: e['failurePair']['extClock'].update(availableAt=11.05),
                       lambda e: e['failurePair']['nearClock'].update(availableAt=11.05)):
            bad = deepcopy(before)
            change(bad['events'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_resample_before(rows, {}, bad)
        for key in ('frameId', 'nearFrameId'):
            bad = deepcopy(before)
            fault = bad['events']['failurePair']
            fault[key] = fault['trackingFailure'][key] = bad['events']['lastPair'][key]
            with self.subTest(key=key), self.assertRaises(ValueError):
                verify_resample_before(rows, {}, bad)

    def test_a_late_submission_cannot_justify_resampling(self):
        from learning.m3_return_review import _recovery_pairs
        rows, before = recovered()
        with self.assertRaisesRegex(ValueError, 'm3_dispatch_reserve_missing'):
            _recovery_pairs(before['events'], rows[-1]['request']['action'],
                            dict(earliest=10.45, latest=10.46), dict(earliest=11.12))

    def test_first_active_pair_may_be_the_fault_but_dispatch_observation_cannot_expire(self):
        rows, before = recovered()
        e = before['events']
        e.update(lastPair=deepcopy(recovery_observations()[1]), trace=[], failureReceivedAt=10.7,
                 feedbackDeadline=10.1+.69)
        fault = e['failurePair']
        fault.update(decidedAt=10.67)
        for key in ('nearClock', 'extClock'):
            fault[key] = dict(sourceEarliest=10.6, sourceLatest=10.62, availableAt=10.65)
        verify_resample_before(rows, {}, before)
        e['failureReceivedAt'] = e['feedbackDeadline']
        with self.assertRaisesRegex(ValueError, 'fault_time'):
            verify_resample_before(rows, {}, before)

    def test_active_trace_replays_motion_with_the_same_anchor_and_each_deadline(self):
        from learning.m3_pose_return_vision import check_motion
        rows, before = recovered()
        e = before['events']
        first = e['trace'][0]
        second = dict(sample(15, 10.81, ack=10.25), activeCommandId=rows[-1]['commandId'],
                      features=deepcopy(first['pair']['features']))
        delta = check_motion(e['reference'], second['features'], first['delta'])
        e['trace'].append(dict(pair=second, acceptedAt=10.9, delta=delta))
        e.update(lastPair=second, feedbackDeadline=10.81+.69)
        verify_resample_before(rows, {}, before)
        for key in ('anchorFrameId', 'activeCommandId', 'deltaY', 'feedbackDeadline'):
            bad = deepcopy(before)
            events = bad['events']
            item = events['trace'][-1]
            if key == 'anchorFrameId':
                item['delta'][key] = item['pair']['features'][key] = 'other'
            elif key == 'activeCommandId':
                item['pair'][key] = 'other'
            elif key == 'deltaY':
                item['delta'][key] = -1.
            else:
                events[key] = 10.62+.69
            self.assertEqual(item['pair'], events['lastPair'])
            with self.subTest(key=key), self.assertRaises(ValueError):
                verify_resample_before(rows, {}, bad)

    def test_previous_return_proof_cannot_enable_the_new_view(self):
        rows, _ = history()
        proposal = rows[-2]['request']
        limits = MeasurementLimits(proposal['m3Review'])
        feedback = MeasurementFeedback(proposal['action'], 'capture', None, None, None, 10.,
                                       reference(BOOT, returning=True))
        with self.assertRaisesRegex(ValueError, 'm3_return_view_required'):
            limits.verify_monitor(proposal, feedback, feedback.guard, feedback.expiry)
        with self.assertRaisesRegex(ValueError, 'm3_return_view_required'):
            limits.verify_dispatch_view(feedback)

    def test_recovery_requires_one_positive_reservation_before_submit(self):
        from learning import m3_pose_return_vision as vision
        from learning.open_side_approach import LEGACY_SIDE_VIEW as VIEW
        from tests.test_m3_current_view import pair
        from tests.test_m3_pose_return_vision import scene
        rows, before = history()
        value = review(rows, before, RECOVERY_PURPOSE, RISE)
        command = trial_request(RISE, returning=True)
        side, near = scene()
        idle = vision.IdleReference('s', RISE, 9.)
        for i in range(4):
            item = pair(i)
            idle.add(side, near, VIEW, item, clock=lambda: item['decidedAt'])
        def observation(i):
            return dict(pair(i), features=vision.measure(side, near, VIEW, idle=idle))
        vision.verify_idle_entry(idle.pairs, [observation(i) for i in range(4, 8)], 's', RISE, 9.)
        start = vision.baseline([observation(i)['features'] for i in range(8, 12)])
        last = dict(observation(13), previousPair=observation(12))
        for reserved, delay in ((False, 0), (1, 0), (True, .2), (True, 0)):
            core = self.executor(rows, value)
            clock = core.clock = FakeClock()
            clock.now = 11.4
            port = core.port
            port.required_profile, port.allow_rolled_history = M3_RETURN_PROFILE, True
            port.transport = FakePort(clock).transport
            port.m3_preflight_status = dict(value['current']['outputStatus'], state='ARMED', uptimeMs=1600)
            port.preflight.return_value = dict(value['current']['outputs'], verifiedOffSequence=5)
            def reserve(request):
                clock.sleep(delay)
                return reserved
            port.reserve_sample.side_effect = reserve
            port.submit.side_effect = port.cancel.side_effect = TimeoutError()
            gate = GripperDispatchGate(threading.Event(), threading.Event())
            feedback = MeasurementFeedback(command, 's', lambda: last, mailbox(), gate, 10.75, start,
                                           clock=clock.monotonic, sleep=lambda _: gate.paused.set())
            self.addCleanup(feedback.close)
            core.propose(command)
            result = core.confirm(command['commandId'], confirmed_request=command, motion_feedback=feedback,
                                  dispatch_guard=feedback.guard, feedback_deadline=feedback.expiry,
                                  lookup_worker=LookupWorkerFixture(Mock()))
            port.reserve_sample.assert_called_once_with(command)
            if reserved is True and not delay:
                port.assert_has_calls([call.reserve_sample(command), call.submit(command)])
                port.submit.assert_called_once_with(command)
                self.assertEqual(result['executionState'], 'outcome_unknown')
            else:
                port.submit.assert_not_called()
                port.cancel.assert_not_called()
                self.assertEqual(result['executionState'], 'not_sent')
                self.assertFalse(result['dispatchAttempted'])
                if delay:
                    # TTL은 남았지만 예약 중 영상 여유가 0.59초에서 0.39초로 줄었다.
                    self.assertAlmostEqual(feedback.expiry() - clock.now, .39)
                    self.assertLess(clock.now, core.journal.get(command['commandId'])['expiresAt'])
            self.assertEqual(core.journal.reserve(command['commandId'])[1], 'proposal_already_consumed')

    def test_new_monitors_bind_start_mode_session_boot_background_and_final_pair_chain(self):
        for returning, boot, purpose, setup in ((True, RISE, RECOVERY_PURPOSE, history),
                                                (False, DESCENT, RESAMPLE_PURPOSE, recovered)):
            rows, before = setup()
            value = review(rows, before, purpose, boot)
            limits = MeasurementLimits(value)
            command = trial_request(boot, returning=returning, sampling=not returning)
            start = reference(boot, returning=returning)
            feedback = MeasurementFeedback(command, 'capture', None, None, None, 10., start)
            proposal = dict(action=command, m3Review=value)
            pair = dict(session='capture', features=deepcopy(start))
            feedback.last = dict(pair, previousPair=deepcopy(pair))
            def monitor():
                limits.verify_monitor(proposal, feedback, feedback.guard, feedback.expiry)
            monitor()
            limits.verify_dispatch_view(feedback)
            for change in (lambda s: s.update(sideMode='m3_return_start'),
                           lambda s: s.update(pairCount=3),
                           lambda s: s.update(sourceSide={}),
                           lambda s: s['idleReference'].update(session='other'),
                           lambda s: s['idleReference'].update(boot=FRESH),
                           lambda s: s['idleReference'].update(firstFrameId=''),
                           lambda s: s['background'].update(firstGraySha256='a'*64),
                           lambda s: s['background']['matrix'][0].__setitem__(2, .51),
                           lambda s: s['background'].pop('relativeDrift'),
                           lambda s: s['background'].update(relativeDrift=True),
                           lambda s: s['background'].update(relativeDrift=.5),
                           lambda s: s['background'].update(measurementDrift=float('nan'))):
                feedback.reference = deepcopy(start)
                change(feedback.reference)
                with self.subTest(returning=returning, change=change), self.assertRaises(ValueError):
                    monitor()
            feedback.reference = start
            for key in ('previousPair', None):
                current = feedback.last[key] if key else feedback.last
                current['features']['idleReference']['pairsSha256'] = 'b'*64
                with self.subTest(key=key), self.assertRaises(ValueError):
                    limits.verify_dispatch_view(feedback)
                current['features'] = deepcopy(start)

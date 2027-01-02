"""모의 제어기와 실제 조회 작업자·V2 원장으로 취소부터 새 부팅까지 검증한다."""
from contextlib import contextmanager
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from threading import Thread
import time
from types import SimpleNamespace
from unittest.mock import Mock

from learning.action_lookup_worker import ActionLookupWorker

from learning.dual_view_policy import VisualControl, _VisualStep
from learning.dual_view_capture import _previous_vote
from learning.joint_timing import ONSET_MS, PREEMPTIVE_PROFILE, SIDE_PROFILE, pulse_timing
from learning.m3_sequence_maintenance import check_entry, verify_cancelled_before
from learning.v2_stream_maintenance import check_stream_plan, http_receipts_enabled
from tests import test_v2_execution as v2
from tests import test_m3_sequence_maintenance as maintenance
from tests.test_m3_sequence_maintenance import BOOT, evidence, _status
from tests.test_v2_read_stream import _worker, _peer, _wire, ORIGIN, CAP


def _http_plan(**kwargs):
    profiles = {label: v2.profile(label, 204 if label == 'base/right' else 178, pulse_timing(label)['durationMs'])
                for label in ONSET_MS}
    plan = dict(v2.PLAN, profiles=profiles, captureStorage='local', jointTiming=SIDE_PROFILE,
                overlapPoseWithCapture=True, maxActions=1)
    return dict(plan, **kwargs)


@contextmanager
def _http_peer(port, *, timeout, second):
    paths = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            paths.append(self.path)
            if not second or len(paths) > 1:
                if timeout:
                    time.sleep(.25)
                return  # 응답 없이 연결 종료
            body = json.dumps(port.last_record).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    with ThreadingHTTPServer(('127.0.0.1', 0), Handler) as server:
        thread = Thread(target=server.serve_forever, args=(.01,), daemon=True)
        thread.start()
        try:
            origin = port.transport.bases['controller'] = 'http://127.0.0.1:' + str(server.server_port)
            with ActionLookupWorker(origin, http_receipts=True) as worker:
                yield paths, worker
        finally:
            server.shutdown()
            thread.join()


class StreamMaintenanceTest(v2.SequenceFixture):
    def setUp(self):
        super().setUp()
        self.db = self.core.journal
        self.port.transport.bases['controller'] = ORIGIN
        self.port.host_clock_id = 'a'*32
        self.core.clock = time
        self.core.async_feedback_interval = .02
        self.menu = self.core.limits = v2.live_catalog(v2.PLAN, {'elbow/up': v2.profile('elbow/up', 178, 1000)})
        self.helper = maintenance.MaintenanceSequenceTests()
        self.helper.setUp()
        self.addCleanup(self.helper.doCleanups)

    @staticmethod
    def active_vote(prior, cid, ack, delay):
        clock = dict(sourceEarliest=ack+.001, sourceLatest=ack+.005, availableAt=ack+delay)
        previous = _previous_vote(prior, measure_m3=False, session=None, response=True,
                                  sequence_v2=True, candidates=True, agreement=False)
        return dict(prior, extClock=clock, nearClock=clock.copy(), frameId='ext2', nearFrameId='near2',
                    activeCommandId=cid, activeAcknowledgedAt=ack, decidedAt=ack+delay+.002,
                    previousPair=previous, motionDecision='continue', reason='visual_continue')

    def http_catalog(self, **options):
        plan = _http_plan(**options)
        self.menu = self.core.limits = v2.live_catalog(plan, plan['profiles'], policy=SimpleNamespace(center_band=10.))

    def trial(self, *, timeout=False, second=False, refresh=False, consumed=False, http=False):
        if http:
            self.http_catalog()
        label = 'elbow/up'
        trace, decisions = [], []
        host = {}
        def guard(request):
            time.sleep(.62 if refresh else .06)
            now = time.monotonic()
            boundary = now-.5 if refresh else now-1.
            for i in range(2):
                t = now-.4+i*.2
                clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.1)
                decisions.append(dict(action=label, modelAction=label, frameId='ext'+str(i), nearFrameId='near'+str(i),
                    candidateVerifiedOffAt=boundary, activeCommandId=None, activeAcknowledgedAt=None,
                    closeCommandId=None, unsafeMotionCommandId=None, extClock=clock, nearClock=clock.copy(),
                    lastUnsafeHold=boundary, lastDissent={}, reason='clear_before_descent', decidedAt=t+.12,
                    features=dict(sideTracking='paired_markers', sideBox=[500, 500, 50, 150],
                                  sx=0., sy=-108., objectHeight=65., nx=4., ny=36., gap=139.)))
            decisions[1]['previousPair'] = deepcopy(_previous_vote(decisions[0], measure_m3=False, session=None,
                response=True, sequence_v2=True, candidates=True, agreement=False))
            admission = [[d['frameId'], d['nearFrameId']] for d in decisions]
            host.update(actionLabel=label, streamProfile=SIDE_PROFILE, gripperPauseConfirmedAt=now, gripperPausedAt=now-.02,
                        offConfirmedAt=boundary, observedRunningPairs=0, motionFeedback=trace,
                        earlyReviewMs=440, clearanceReviewMs=440, dispatchVisualRemainingMs=495.,
                        admissionPairs=admission, alignedPoseAdmissions=[admission],
                        startPoseChecks=[dict(shoulderDeg=210., queryStartedAt=t, offConfirmedAt=t+.04)
                                         for t in (now-.8, now-.05)])
            if http:
                host['lookupProfile'] = host.pop('streamProfile')
            if refresh:
                host['startPoseChecks'].insert(1, dict(shoulderDeg=210., queryStartedAt=now-.55, offConfirmedAt=boundary))
                host['dispatchRefresh'] = dict(offConfirmedAt=boundary, expiredPairs=[['old1','old2'],['old3','old4']],
                                               pairs=admission)
            self.feedback = VisualControl(lambda: decisions[-1], .69, .69).feedback(
                label, boundary, trace, sequence_v2=True, near_review_ms=440)
        def feedback(req, ack):
            host.setdefault('gripperReleaseAfterAckAt', time.monotonic())
            if consumed and len(decisions) == 2 and time.monotonic() > ack+.012:
                decisions.append(self.active_vote(decisions[-1], req['commandId'], ack, .01))
                host['observedRunningPairs'] = 1
            return self.feedback(req, ack)
        submit = self.port.submit
        def accept(req):
            self.began = time.monotonic()
            return submit(req)
        def cancel(req):
            self.port.cancels.append(req.copy())
            elapsed = round((time.monotonic()-self.began)*1000)
            self.port.last_record.update(state='cancelled', reason='cancelled', outputOff=True,
                                         elapsedMs=elapsed, endedAtMs=100000+elapsed)
            return dict(self.port.last_record, cancelApplied=True)
        self.port.submit, self.port.cancel = accept, cancel
        def reply(line, i):
            if i == 1:
                return _wire(line, CAP)
            wire = _wire(line, self.port.last_record)
            if second and i == 2:
                return wire
            if timeout:
                time.sleep(.24)
            return wire[:-2]
        def run(worker):
            return v2.SequenceTest.step(self, 1, lookup_worker=worker, motion_feedback=feedback,
                dispatch_guard=guard, feedback_deadline=lambda: host['gripperPauseConfirmedAt']+.47)
        if http:
            with _http_peer(self.port, timeout=timeout, second=second) as (paths, worker):
                result = run(worker)
            self.assertEqual(len(paths), 2 if second else 1)
            self.assertTrue(all(result['commandId'] in path and BOOT in path for path in paths))
        else:
            with _peer(reply) as lines, _worker() as worker:
                result = run(worker)
            self.assertEqual(len(lines), 3 if second else 2)
        self.assertTrue(result.get('cancelConfirmed'), result)
        self.assertEqual((len(self.port.posts), len(self.port.cancels)), (1, 1))
        failure = result['lookupFailure']
        self.assertEqual(failure['cause'], 'deadline' if timeout else 'unverified')
        self.assertEqual(failure['poll'], 2 if second else 1)
        data = evidence()
        for name in ('initialCapability','capability'):
            data[name].update(sequenceLocked=True,recordCount=1)
        ring = self.port.outputs()
        last = len(ring['entries'])
        owners = self.helper.powered_reader(BOOT).idle_owners()
        owners['leases'].update(opsArmed=False, opsManual=1)
        raw = dict(result['cancelRecord'], taskSuccess=None, visuallySettled=None)
        data.update(initialStatus=_status(BOOT,last,101200), outputStatus=_status(BOOT,last,101300),
                    outputs=ring, terminalRecord=raw, owners=owners, captureDecisions=decisions,
                    hostAction=dict(host, **result), afterDisarm=deepcopy(dict(
                        at=time.monotonic(), boot=BOOT, cap=data['capability'], ring=ring, cursor=last,
                        state=_status(BOOT,last,101100), terminalRecord=raw, owners=owners)))
        return data

    def test_dispatch_rejects_missing_or_drifting_pose_on_both_timed_routes(self):
        step = Mock(gripper_gate=None, published=False)
        executor = Mock()
        executor.confirm.side_effect = lambda cid, **kw: kw['dispatch_guard'](kw['confirmed_request'])
        for stream in (False, True):
            worker = SimpleNamespace(stream=stream, http_receipts=not stream)
            for angles in ([210.], [210., 210.41], [210., 210.2, 209.79], [210., float('nan')]):
                step.pose_checks = [dict(shoulderDeg=angle) for angle in angles]
                with self.subTest(stream=stream, angles=angles), self.assertRaisesRegex(ValueError, 'stream_pose_changed'):
                    _VisualStep.execute(step, executor, worker, False)
            step.pose_checks = [dict(shoulderDeg=210.), dict(shoulderDeg=210.39)]
            _VisualStep.execute(step, executor, worker, False)

    def test_http_first_deadline_replays_without_case_exemption(self):
        before = self.trial(http=True, timeout=True, consumed=True)
        host = before['hostAction']
        failure = host['lookupFailure']
        self.assertEqual(failure['stage'], 'http-v2')
        self.assertGreaterEqual(failure['failedAt'], failure['startedAt']+.16)
        self.assertEqual(host['observedRunningPairs'], 1)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaisesRegex(ValueError, 'stream_originals_required'):
            self.helper.maintain(evidence('7'*32), db=self.db, cancelled_before=before)
        self.assertEqual(self.db.records(), rows)

    def test_http_later_disconnect_rejects_mixed_transport_and_changed_identity(self):
        before = self.trial(http=True, second=True)
        verify_cancelled_before(self.db.connection, self.db.records(), {}, before)
        for change in (
            lambda r: r['lookupAck'].update(ordinal=2),
            lambda r: r['lookupAck'].update(startedAtMs=0),
            lambda r: r.update(streamAck=r['lookupAck']),
            lambda r: r['lookupFailure'].update(stage='mbr1'),
            lambda r: r['lookupFailure'].update(stage='headers'),
            lambda r: r['lookupFailure'].update(http=dict(cause='other', stage='headers', elapsedUs=34)),
            lambda r: r['lookupFailure'].update(http=dict(cause='reset', stage='body', elapsedUs=200000)),
            lambda r: r['lookupFailure'].update(armed=True),
            lambda r: r['cancelHostBounds'].update(clockId='b'*32)):
            rows = self.db.records()
            bad = deepcopy(before)
            change(rows[-1]['result'])
            bad['hostAction'].update(deepcopy(rows[-1]['result']))
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, bad)

    def test_http_receipts_only_for_async_six_pulse_v4_and_v10(self):
        for timing in (SIDE_PROFILE, PREEMPTIVE_PROFILE):
            plan = _http_plan(jointTiming=timing, motionReferences=['existing'])
            if timing == SIDE_PROFILE:
                plan['approachSelection'] = dict(excluded=[], stopAtSideWindow=True)
            self.assertTrue(http_receipts_enabled(plan, plan['profiles']))
            for patch in (dict(v2ReadStream=True), dict(asyncActionLookup=False), dict(controllerProfile='other'),
                          dict(gripperSerial={}), dict(jointTiming='other'), dict(m3Agreement={}),
                          dict(m3ApproachMeasurement=True), dict(phase1M3Pilot=True), dict(maxSkew=.8),
                          dict(useDevicePoseLimits=False), dict(overlapPoseWithCapture=False)):
                self.assertFalse(http_receipts_enabled(dict(plan, **patch), plan['profiles']))
            self.assertFalse(http_receipts_enabled(plan, dict(plan['profiles'], shoulder=v2.profile('shoulder/up'))))
        self.assertFalse(http_receipts_enabled(dict(plan, maxActions=2), plan['profiles']))
        for patch in (dict(stream=True), dict(timeout=.2), dict(http_receipts=1)):
            with self.assertRaises(ValueError):
                ActionLookupWorker(ORIGIN, **dict({'http_receipts': True}, **patch))

    def test_timed_catalog_may_not_fall_back_to_old_http_worker_or_lease(self):
        self.http_catalog()
        with ActionLookupWorker(ORIGIN) as old:
            # worker와 실제 예약 객체가 서로 다른 전송 방식을 보고하는 경우도 포함한다.
            mixed = SimpleNamespace(http_receipts=True, reserve=old.reserve)
            for i, worker in enumerate((old, mixed), 1):
                result = v2.SequenceTest.step(self, i, lookup_worker=worker)
                self.assertEqual((result['executionState'], result['dispatchAttempted']), ('not_sent', False))
        self.assertEqual((self.port.posts, self.port.cancels), ([], []))

    def test_http_receipts_block_missing_contract_or_capacity_before_submit(self):
        with _http_peer(self.port, timeout=False, second=False) as (paths, worker):
            for i in range(3):
                if i == 1:
                    self.http_catalog()
                    self.core.poll_interval = .04
                if i == 2:
                    self.core.poll_interval = .05
                    self.port.logbook['dropped'] = 1
                result = v2.SequenceTest.step(self, i+1, lookup_worker=worker)
                self.assertEqual(result['executionState'], 'not_sent')
            self.assertEqual((paths, self.port.posts, self.port.cancels), ([], [], []))

    def test_new_prediction_fields_do_not_replace_pose_or_visual_evidence(self):
        before = self.trial(http=True)
        before['hostAction']['candidateShoulderDeg'] = 210.
        for vote in before['captureDecisions']:
            vote.update(motionEstimate={'samples': 2}, candidateShoulderDeg=210.)
        first, second = before['captureDecisions']
        second['previousPair'] = _previous_vote(first, measure_m3=False, session=None, response=True,
                                                 sequence_v2=True, candidates=True, agreement=False)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        for change in (
            lambda b: b['hostAction']['startPoseChecks'][-1].update(shoulderDeg=210.41),
            lambda b: b['hostAction'].update(dispatchVisualRemainingMs=399.9),
            lambda b: b['captureDecisions'][0].update(action='hold')):
            bad = deepcopy(before)
            change(bad)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, bad)

    def test_deadline_requires_originals_even_with_matching_receipts(self):
        before = self.trial(timeout=True)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 11)
        for boot, disconnected in ((BOOT, True), ('7'*32, False)):
            with self.assertRaises(ValueError):
                self.helper.maintain(evidence(boot), db=self.db, disconnected=disconnected, cancelled_before=before)
        with self.assertRaisesRegex(ValueError, 'stream_originals_required'):
            self.helper.maintain(evidence('7'*32), db=self.db, cancelled_before=before)
        self.assertEqual(self.db.records(), rows)

    def test_consumed_pair_must_match_replay(self):
        before = self.trial(timeout=True, consumed=True)
        host = before['hostAction']
        self.assertTrue(any(t['postAckPair'] for t in host['motionFeedback']))
        verify_cancelled_before(self.db.connection, self.db.records(), {}, before)
        host['observedRunningPairs'] = 0
        with self.assertRaisesRegex(ValueError, 'stream_pair_count_changed'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_late_stale_pair_is_archived_only_as_unconsumed_unsafe_hold(self):
        from learning.dual_view_capture import effective_vote
        before = self.trial(timeout=True)
        host, decisions = before['hostAction'], before['captureDecisions']
        ack = host['startHostBounds']['latest']
        late = self.active_vote(decisions[-1], host['commandId'], ack, .8)
        effective_vote(late, {}, .69, .69, stops={}, sequence_v2=True)
        decisions.append(late)
        before['afterDisarm']['at'] = ack+1.
        self.assertEqual(host['observedRunningPairs'], 0)
        verify_cancelled_before(self.db.connection, self.db.records(), {}, before)
        for patch in (dict(action=host['actionLabel']), dict(unsafeMotionCommandId=None),
                      dict(lastUnsafeHold=ack), dict(decidedAt=ack+.05), dict(decidedAt=ack+1.)):
            bad = deepcopy(before)
            bad['captureDecisions'][-1].update(patch)
            with self.subTest(patch=patch), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, self.db.records(), {}, bad)
        host['motionFeedback'][-1]['frames'] = [late['frameId'], late['nearFrameId']]
        with self.assertRaisesRegex(ValueError, 'stream_trace_changed'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_refresh_must_match_intermediate_pose_receipt(self):
        before = self.trial(refresh=True)
        verify_cancelled_before(self.db.connection, self.db.records(), {}, before)
        before['hostAction']['dispatchRefresh']['offConfirmedAt'] += .01
        with self.assertRaisesRegex(ValueError,'stream_refresh_changed'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_disconnect_after_running_requires_exact_receipts_trace_and_owners(self):
        before = self.trial(second=True)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        for change in (
            lambda b: b['hostAction']['lookupFailure'].update(stage='headers'),
            lambda b: b['hostAction']['streamAck'].update(ordinal=2),
            lambda b: b['hostAction']['motionFeedback'][0].update(decision='cancel'),
            lambda b: b['hostAction'].update(observedRunningPairs=1),
            lambda b: b['hostAction'].update(streamProfile='unknown'),
            lambda b: b['hostAction']['startPoseChecks'][0].update(offConfirmedAt=b['hostAction']['gripperPausedAt']),
            lambda b: b['hostAction'].update(dispatchVisualRemainingMs=399.),
            lambda b: b['owners']['leases'].update(opsArmed=True),
            lambda b: b['afterDisarm']['owners']['leases']['motors'][2].update(active=True),
            lambda b: b['afterDisarm']['terminalRecord'].update(startedAtMs=1),
            lambda b: b['afterDisarm']['ring']['entries'][-1].update(pwm=10),
            lambda b: b['afterDisarm'].update(at=0.),
            lambda b: b['captureDecisions'][0].update(frameId='other'),
            lambda b: b['captureDecisions'][1]['previousPair'].update(reason='other'),
            lambda b: b['captureDecisions'][1].update(decidedAt=0.),
            lambda b: b['capability'].update(sequenceLocked=False)):
            bad = deepcopy(before)
            change(bad)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, bad)

    def test_cross_clock_or_contradictory_receipts_rejected_even_when_host_matches(self):
        before = self.trial()
        for change in (
            lambda r: r.update(cancelApplied=False),
            lambda r: r['streamAck'].update(startedAtMs=1234),
            lambda r: r['lookupFailure'].update(elapsedUs=160000),
            lambda r: r['lookupFailure'].update(cause='deadline'),
            lambda r: r['lookupFailure'].update(poll=True),
            lambda r: r['cancelHostBounds'].update(clockId='b'*32),
            lambda r: r['cancelHostBounds'].update(earliest=r['lookupFailure']['startedAt']-.01),
            lambda r: r['cancelHostBounds'].update(latest=r['cancelHostBounds']['earliest']-1)):
            bad = deepcopy(before)
            rows = self.db.records()
            change(rows[-1]['result'])
            bad['hostAction'].update(deepcopy(rows[-1]['result']))
            with self.subTest(change=change), self.assertRaisesRegex(ValueError,'stream_'):
                verify_cancelled_before(self.db.connection, rows, {}, bad)

    def test_wrist_reentry_above_near_window_uses_510ms(self):
        from learning.v2_stream_maintenance import _review_time
        last = dict(reason='wrist_reentry', features=dict(sy=-41))
        self.assertEqual(_review_time('wrist/down', last), 510)
        self.assertIsNone(_review_time('wrist/down', dict(last, reason='visual_direction_gain')))

    def test_reject_unsupported_plan_before_device_access(self):
        plan = dict(v2.PLAN, captureStorage='local', jointTiming=SIDE_PROFILE, overlapPoseWithCapture=True)
        profiles = {k:v2.profile(k,204 if k == 'base/right' else 178,pulse_timing(k)['durationMs']) for k in ONSET_MS}
        check_stream_plan(plan, profiles)
        for change in (dict(jointTiming='other'),dict(gripperSerial={}),dict(ackAlignedGripperCapture=False),
                       dict(maxAge=.7),dict(minDispatchVisualReserve=0)):
            with self.assertRaises(ValueError):
                check_stream_plan(dict(plan,**change),profiles)
        profiles['elbow/up']['command']['pwm']=-153
        with self.assertRaises(ValueError):
            check_stream_plan(plan, profiles)

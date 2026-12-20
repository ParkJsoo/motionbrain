"""Offline only. Exercise live capture, the host journal and native firmware together.

The host advances a virtual clock. Each capture iteration consumes one simulated
UART frame and the latest external packet. Pose, model votes and transport
are fixtures. The camera helper and external pixel decoder are not launched.
The native service owns its own driver log, timer, IDs and cancellation replies.
"""
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import ExitStack
import hashlib
import json
import multiprocessing
from pathlib import Path
import queue
import select
import subprocess
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
from urllib.parse import parse_qs

from learning.action_execution import BoundedActionExecutor, SEQUENCE_PROFILE
from learning.action_port import BoundedActionHTTP
from learning.artifacts import ArtifactStore
from learning import dual_view_capture as views
from learning.dual_view_policy import Catalog, VisualControl, run_actions
from learning.grasp_observation import GripperObservationSource
from learning.gripper_uart import GripperUart
from learning.live_recorder import LiveRecorder
from tests.test_action_execution import FakeClock, LookupWorkerFixture
from tests.test_action_port import status
from tests.test_action_recorder import plan as external_plan
from tests.test_bounded_service_native import NativeServiceFixture
from tests.test_grasp_observation import BOOT, SCENE
from tests.test_gripper_uart import Camera, CONFIG
from tests.test_live_recorder import send_frame
from tools.run_dual_view_policy import IdlePose


SESSION = 'test-session'
LABEL = 'elbow/down'
COMMAND = dict(kind='pulse', motor=3, pwm=95, durationMs=550, percent=0, targetDegrees=0)


class LiveSequenceTest(NativeServiceFixture, unittest.TestCase):
    variants = ('sequence',)

    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.root = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.clock = FakeClock()
        self.origin = self.clock.now
        self.device = self.stack.enter_context(subprocess.Popen(
            [self.binaries['sequence'], 'sequence-feedback'], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, text=True))
        self.boot = self.exchange()[0]['bootId']
        self.posts, self.cancels, self.rows = [], [], []
        self.port = BoundedActionHTTP('http://unused.invalid', token_provider=lambda: 'fixture',
                                      clock=self.clock, writes_enabled=True, allow_rolled_history=True,
                                      required_profile=SEQUENCE_PROFILE)
        self.port.reader = Mock()
        self.port.reader.capability.side_effect = lambda: self.exchange()[0]
        self.port.reader.status.side_effect = status
        self.port.reader.outputs.side_effect = self.outputs
        self.port.transport.get = self.collection
        self.port._post = Mock(side_effect=self.post)
        self.pose = IdlePose(self.port, self.boot)
        self.plan = dict(controllerProfile=SEQUENCE_PROFILE, controllerBootId=self.boot,
                         poseAwareCandidates=True, responsePolicy={}, asyncActionLookup=True,
                         seconds=8, maxAge=.69, maxSkew=.69, gripperBootId=BOOT, gripperSerial=CONFIG,
                         scene=SCENE, helper=__file__, helperSha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                         external=dict(deviceUniqueId='test-device', viewConfigurationId='test-view',
                                       width=8, height=8, videoMirrored=False, videoRotationAngle=0,
                                       configurationSha256=hashlib.sha256(b'{}').hexdigest()))
        # Exercise the historical firmware waveform in simulation only.
        self.catalog = Catalog({LABEL: dict(command=COMMAND)})
        self.catalog.sequence_mode = True
        self.db = self.root/'actions.sqlite'
        self.core = self.executor()
        ctx = multiprocessing.get_context('spawn')
        self.mail, self.active, self.candidates = [ctx.Array('c', 8192) for _ in range(3)]
        self.control = VisualControl(self.latest, .69, .69, clock=self.clock.monotonic)
        self.blocked, self.release, self.fault = threading.Event(), threading.Event(), threading.Event()
        self.pending = Future()
        self.scenario = None
        self.start_stream()

    def latest(self):
        packet = self.mail.value
        return json.loads(packet) if packet else None

    def executor(self):
        core = BoundedActionExecutor(self.db, self.port, self.catalog, clock=self.clock,
                                     async_feedback_interval=.02)
        self.stack.callback(core.close)
        return core

    def exchange(self, op='R', cid='-'):
        ms = round(1000*(self.clock.now-self.origin))
        self.device.stdin.write(f'{ms} {op} {cid}\n')
        self.device.stdin.flush()
        self.assertTrue(select.select([self.device.stdout], [], [], 3)[0], 'native service stalled')
        return json.loads(self.device.stdout.readline())

    def collection(self, source, path):
        self.assertEqual((source, path), ('controller', '/collection_status'))
        cap, _, log = self.exchange()
        self.assertFalse(cap['active'])
        cursor = log['entries'][-1]['sequence']
        s = status()
        s['shoulderAngle'].update(manualCalibrationUnlock=False, manualGuardBlocked=False,
                                  manualDownBoundaryDeg=124, manualUpBoundaryDeg=300)
        s.update(schemaVersion='collection.v1', motorEnabled=False, outputProof=dict(
            schemaVersion='driver_cursor.v1', bootId=self.boot, stable=True,
            sequenceBefore=cursor, sequenceAfter=cursor))
        if self.posts and self.scenario == 'active_axis':
            s['motors']['M5']['enabled'] = True
        return dict(status=200, json=s, receivedMonotonic=self.clock.now), None

    def post(self, request):
        payload = parse_qs(request.data.decode())
        cid = payload['commandId'][0]
        (self.posts if request.selector == '/actions' else self.cancels).append(cid)
        self.assertEqual(payload['bootId'], [self.boot])
        row = self.core.journal.get(cid)
        if request.selector == '/actions':
            self.assertEqual(row['phase'], 'dispatching')
            self.assertEqual(payload, {k: [str(v)] for k, v in row['request']['action'].items()})
            self.started = self.clock.now
            self.frames_sent = 0
            ack = self.exchange('S', cid)[1]
            return dict(accepted=True, code='accepted', record=ack)
        self.assertEqual(request.selector, '/actions/cancel')
        self.assertTrue(row['result']['cancelAttempted'])
        reply = self.exchange('C', cid)[1]
        self.cancel_reply = reply
        if self.scenario == 'lost_reply':
            raise TimeoutError('lost cancellation reply')
        return reply

    def outputs(self):
        _, record, log = self.exchange()
        if self.posts and self.scenario in ('missing_off', 'gap'):
            self.before_corruption = dict(record=record, outputLog=dict(log, entries=log['entries'].copy()))
            del log['entries'][-1 if self.scenario == 'missing_off' else 6]
        return log

    def start_stream(self):
        # Step the real capture loop at its loop boundary. The archive writer
        # and fault monitor keep running even when no further pair is requested.
        self.steps, self.ready = queue.Queue(), threading.Event()
        self.side = LiveRecorder(self.root/'external-stream', __file__, external_plan(), clock=self.clock)
        r = self.side
        r.started = self.origin
        r.offset_low = r.offset_high = 0.
        r.store = ArtifactStore(r.root/'host-ingress')
        r.archive = ArtifactStore(r.root/'archive')
        r.process = Mock()
        r.start = Mock()
        r._persist = self.persist
        r.writer = threading.Thread(target=r._write_loop, daemon=True)
        r.writer.start()
        self.external_frame()
        r.watch = lambda notify: LiveRecorder.watch(r, lambda: (notify(), self.fault.set()))
        r.close = self.close_stream
        # Camera.read must not advance the host clock from a worker thread.
        self.camera = Camera(Mock())
        wire = GripperUart(CONFIG, BOOT, clock=self.clock, open_device=lambda _: self.camera)

        def source(*args, **kwargs):
            self.near = GripperObservationSource(*args, clock=self.clock, **kwargs)
            return self.near

        policy = Mock()
        policy.predict.side_effect = lambda *a, **kw: dict(action=LABEL, features={})
        self.stack.enter_context(patch('learning.live_recorder.LiveRecorder', return_value=r))
        self.stack.enter_context(patch.multiple(views, GripperUart=Mock(return_value=wire),
                                                GripperObservationSource=source, time=self.clock,
                                                load_policy=Mock(return_value=policy)))
        worker = self.stack.enter_context(ThreadPoolExecutor(max_workers=1))
        self.capture = worker.submit(views.capture, self.plan, self.root, SESSION, self, self.mail,
                                     active_mailbox=self.active, candidate_mailbox=self.candidates,
                                     live_observation=True)
        self.stack.callback(self.stop_stream)
        self.await_step()

    def is_set(self):
        self.ready.set()
        return self.steps.get(timeout=5)

    def await_step(self):
        if not self.ready.wait(3):
            self.capture.result(timeout=1)
            self.fail('capture stopped before next iteration')
        self.ready.clear()

    def close_stream(self):
        self.side._finish_storage()
        return dict(status='failed' if self.side.fault else 'completed', clockBridge=True)

    def stop_stream(self):
        self.release.set()
        self.steps.put(True)
        if self.scenario in ('stall', 'lost_reply'):
            with self.assertRaisesRegex(ValueError, 'external_capture_closure_unverified'):
                self.capture.result(timeout=5)
        elif self.scenario == 'near_write_error':
            with self.assertRaisesRegex(OSError, 'gripper archive failure'):
                self.capture.result(timeout=5)
        elif self.scenario == 'late_vote':
            with self.assertRaisesRegex(ValueError, 'live_observation_fault'):
                self.capture.result(timeout=5)
        else:
            self.capture.result(timeout=5)
        receipt = json.loads((self.side.store.root/'live-archive.json').read_bytes())
        self.assertEqual(receipt['unconfirmed'], [])
        self.assertEqual(receipt['fault'], self.side.fault)
        self.assertFalse(receipt['controlEligible'] or receipt['trainingEligible'])

    def external_frame(self):
        now = self.clock.now
        send_frame(self.side, len(self.side.published), now,
                   convertedHostPtsSeconds=now, callbackHostSeconds=now)
        if self.posts and self.scenario in ('stall', 'lost_reply'):
            self.assertTrue(self.blocked.wait(2))
        else:
            # Don't turn test machine scheduling delays into simulated disk faults.
            self.drain_side()

    def drain_side(self):
        until = time.monotonic()+2
        while time.monotonic() < until:
            with self.side.lock:
                if not self.side.outstanding:
                    return
            time.sleep(.001)
        self.fail('external archive did not drain')

    def persist(self, frame, meta, image, start):
        if self.posts and self.scenario in ('stall', 'lost_reply'):
            self.blocked.set()
            if not self.release.wait(3):
                raise TimeoutError('test failed to release archive')
        LiveRecorder._persist(self.side, frame, meta, image, start)

    def pair(self):
        if self.scenario != 'side_loss' or not self.posts:
            self.external_frame()
        if self.scenario != 'near_loss' or not self.posts:
            self.steps.put(False)
            self.await_step()
            if self.near._pending and not (self.posts and self.scenario == 'near_write_error'):
                self.near._pending[-1].result(timeout=2)

    def off(self, labels, boundary):
        views.publish_candidates(self.candidates, SESSION, self.boot, labels, boundary)
        for _ in range(2):
            self.clock.now += .125
            self.pair()
        # Simulate a slow final readback. A single remaining stream must not
        # extend the 690 ms deadline of the last complete admission pair.
        if self.scenario in ('side_loss', 'near_loss'):
            self.clock.now += .38
        if self.scenario in ('between_polls', 'late_terminal', 'renewed'):
            # Admission expires 505 ms after dispatch, before the 540 ms stop
            # but between the normal 500 and 550 ms status lookups.
            self.clock.now += .185

    def tick(self, seconds):
        self.clock.now += seconds
        if self.scenario in ('between_polls', 'late_terminal'):
            return
        elapsed = self.clock.now-self.started
        if self.frames_sent < 2 and elapsed >= .06 + self.frames_sent*.125:
            if self.scenario == 'near_write_error' and self.frames_sent == 1:
                self.block_next_uart_read()
            else:
                self.pair()
            self.frames_sent += 1
        if self.blocked.is_set() and self.side.outstanding:
            if self.clock.now-min(self.side.outstanding.values()) > .25:
                self.assertTrue(self.fault.wait(1))

    def lookup(self, request):
        if self.scenario in ('stall', 'side_loss', 'near_loss', 'lost_reply', 'near_write_error'):
            return self.pending
        if self.scenario == 'late_terminal' and self.clock.now-self.started >= .49:
            self.clock.now += .06
        future = Future()
        future.set_result(self.exchange()[1])
        return future

    def episode(self, scenario):
        self.scenario = scenario
        if scenario in ('between_polls', 'late_terminal', 'renewed'):
            self.core.async_feedback_interval = None
        self.clock.sleep = self.tick

        def record(row):
            self.rows.append(row)
            if row['executionState'] == 'known_terminal' and 'transitionOutputError' not in row:
                self.pose.cursor = row['action']['outputSequenceBounds']['last']

        activity = views.CaptureActivity(self.active, None, SESSION, self.boot, None, self.control)
        return run_actions(self.control, self.catalog, self.core, self.boot, self.pose, 2, record,
                           on_active=activity, on_off_pose=self.off, sleep=self.clock.sleep,
                           lookup_worker=LookupWorkerFixture(self.lookup))

    def check_stop(self, action):
        self.assertTrue(action['record']['outputOff'])
        self.assertEqual([(e['motor'], e['pwm'], e['reason']) for e in action['outputLog']['entries'][-5:]],
                         [(i, 0, 'forced_off') for i in range(1, 6)])

    def test_next_command_uses_new_pairs_after_verified_five_axis_stop(self):
        self.assertEqual(self.episode('normal'), 'action_budget', self.rows)
        self.assertEqual(len(set(self.posts)), 2)
        self.assertFalse(self.cancels)
        for row in self.rows:
            self.check_stop(row['action'])
            self.assertEqual(row['action']['record']['elapsedMs'], 540)
            self.assertEqual(row['observedRunningPairs'], 2)
        first, second = self.rows
        self.assertEqual(first['action']['outputSequenceBounds']['last']+1,
                         second['action']['outputSequenceBounds']['first'])

        self.assertEqual([row['transitionOffSequence'] for row in self.rows], [5, 21])
        self.assertEqual([row['commandId'] for row in self.rows], self.posts)
        decisions = [json.loads(line) for line in (self.root/'decisions.jsonl').read_text().splitlines()]
        second_pairs = [d for d in decisions if [d['frameId'], d['nearFrameId']] in second['admissionPairs']]
        self.assertEqual(len(second_pairs), 2)
        for vote in second_pairs:
            for view in ('extClock', 'nearClock'):
                self.assertGreater(vote[view]['sourceEarliest'], first['action']['outputOffHostBounds']['latest'])
        self.core.close()
        reopened = self.executor()
        for row in self.rows:
            self.assertEqual(reopened.result(row['commandId'])['action'], row['action'])

    def check_cancel(self):
        self.assertEqual(len(self.posts), 1)
        self.assertEqual(self.cancels, self.posts)
        self.assertFalse(self.pending.done())
        self.assertFalse(self.active.value)
        row, = self.rows
        self.assertTrue(row['lookupOutstandingAtCancel'])
        self.assertTrue(self.cancel_reply['cancelApplied'])
        self.assertEqual(self.cancel_reply['commandId'], row['commandId'])
        self.assertEqual(self.cancel_reply['state'], 'cancelled')
        last = row['motionFeedback'][-1]
        self.assertEqual(last['reason'], 'observation_expired_or_camera_stopped')
        self.assertEqual(last['decision'], 'cancel')
        if self.scenario != 'lost_reply':
            self.assertTrue(row['cancelConfirmed'])
            self.assertEqual(row['action']['record']['state'], 'cancelled')
            self.check_stop(row['action'])
        return row

    def stall_archive(self, scenario):
        outcome = self.episode(scenario)
        row = self.check_cancel()
        self.assertEqual(self.side.fault, 'storage_budget_exceeded')
        self.assertEqual(row['observedRunningPairs'], 2)
        self.assertEqual(len(self.side.outstanding), 2)
        start = min(self.side.outstanding.values())
        cancel = row['motionFeedback'][-1]['at']-start
        self.assertGreater(cancel, .250)
        self.assertLessEqual(cancel, .271)
        self.clock.now = start+.400
        self.release.set()
        self.drain_side()
        receipt = json.loads((self.side.store.root/'0003.json').read_bytes())
        self.assertAlmostEqual(receipt['persistenceMs'], 400)
        self.assertTrue(self.control.latest()['fault'])
        return outcome

    def test_400ms_archive_delay_allows_pairs_then_cancels_during_pending_lookup(self):
        self.assertEqual(self.stall_archive('stall'), 'action_cancelled')

    def check_loss(self, scenario):
        self.assertEqual(self.episode(scenario), 'action_cancelled')
        row = self.check_cancel()
        self.assertEqual(row['observedRunningPairs'], 0)
        last_pair = self.control.latest()
        self.assertEqual([last_pair['frameId'], last_pair['nearFrameId']], row['admissionPairs'][-1])
        expiry = min(last_pair[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + .69
        self.assertEqual(row['motionFeedback'][-1]['at'], expiry)
        self.assertEqual(self.clock.now, expiry)
        self.assertEqual(self.near.count, 4 if scenario == 'side_loss' else 2)
        self.assertEqual(len(self.side.published), 3 if scenario == 'side_loss' else 5)

    def test_side_loss_while_uart_continues(self):
        self.check_loss('side_loss')

    def test_uart_loss_while_side_continues(self):
        self.check_loss('near_loss')

    def test_expiry_between_lookups_cancels_before_native_stop(self):
        self.assertEqual(self.episode('between_polls'), 'action_cancelled')
        row, = self.rows
        self.assertEqual(self.posts, [row['commandId']])
        self.assertEqual(self.cancels, self.posts)
        self.assertTrue(row['cancelConfirmed'])
        self.assertEqual(row['action']['record']['elapsedMs'], 505)
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'observation_expired_or_camera_stopped')
        self.check_stop(row['action'])

    def test_terminal_read_crossing_expiry_blocks_next_without_late_cancel(self):
        self.assertEqual(self.episode('late_terminal'), 'observation_expired_at_terminal')
        row, = self.rows
        self.assertEqual(self.posts, [row['commandId']])
        self.assertFalse(self.cancels)
        self.assertEqual(row['observedRunningPairs'], 0)
        self.assertEqual(row['action']['record']['state'], 'completed')
        self.assertAlmostEqual(row['observationExpiredAt']-self.started, .505)
        self.check_stop(row['action'])

    def test_fresh_running_pair_extends_deadline_past_native_stop(self):
        self.assertEqual(self.episode('renewed'), 'action_budget')
        self.assertEqual(len(self.posts), 2)
        self.assertFalse(self.cancels)
        for row in self.rows:
            self.assertEqual(row['observedRunningPairs'], 2)
            self.assertNotIn('observationExpiredAt', row)

    def block_next_uart_read(self):
        read = self.camera.read

        def wait_for_release(size):
            self.reading.set()
            if not self.release.wait(3):
                raise TimeoutError('UART test not released')
            return read(size)

        self.camera.read = wait_for_release
        self.steps.put(False)
        self.assertTrue(self.reading.wait(1))
        error = self.near._pending[0].exception(timeout=1)
        self.assertEqual(str(error), 'gripper archive failure')
        until = time.monotonic()+1
        while not self.latest().get('fault') and time.monotonic() < until:
            time.sleep(.001)

    def test_gripper_archive_error_cancels_while_next_uart_read_is_blocked(self):
        self.reading = threading.Event()
        archive = GripperObservationSource._archive

        def fail_first_running_write(source, *args):
            if not self.posts:
                return archive(source, *args)
            if not self.reading.wait(2):
                raise TimeoutError('next UART read never started')
            raise OSError('gripper archive failure')

        with patch.object(GripperObservationSource, '_archive', fail_first_running_write):
            outcome = self.episode('near_write_error')
        self.assertTrue(self.latest().get('fault'), 'archive fault hidden by pending UART read')
        self.assertEqual(outcome, 'action_cancelled')
        row = self.check_cancel()
        self.assertEqual(row['observedRunningPairs'], 1)
        self.assertLess(row['action']['record']['elapsedMs'], 250)
        self.assertFalse(self.release.is_set())

    def test_fault_between_storage_check_and_mailbox_write_rejects_late_vote(self):
        self.scenario = 'late_vote'
        views.publish_candidates(self.candidates, SESSION, self.boot, [LABEL], self.clock.now)
        self.clock.now += .125
        self.external_frame()

        def serialize(value, **kwargs):
            packet = json.dumps(value, **kwargs)
            if value.get('session') == SESSION and value.get('action') == LABEL:
                self.near._on_storage_fault()
            return packet

        with patch.object(views, 'json', dumps=serialize):
            self.steps.put(False)
            with self.assertRaisesRegex(ValueError, 'live_observation_fault'):
                self.capture.result(timeout=3)
        self.assertTrue(self.latest()['fault'])
        self.assertEqual((self.root/'decisions.jsonl').read_bytes(), b'')

    def check_unresolved(self):
        self.assertEqual(len(self.posts), 1)
        self.assertEqual(self.cancels, self.posts)
        self.core.close()
        self.port._post.reset_mock()
        self.core = self.executor()
        cid, = self.posts
        self.assertEqual(self.core.result(cid)['executionState'], 'outcome_unknown')
        self.core.cancel(cid)
        other = self.catalog.request(LABEL, 234, self.boot, 'seq-m3-'+'f'*32)
        self.core.propose(other)
        result = self.core.confirm(other['commandId'], confirmed_request=other, dispatch_guard=lambda _: None)
        self.assertEqual(result['reason'], 'unresolved_outcome_unknown')
        self.port._post.assert_not_called()
        self.assertEqual((self.posts, self.cancels), ([cid], [cid]))

    def test_lost_cancel_reply_blocks_even_after_restart(self):
        self.assertEqual(self.stall_archive('lost_reply'), 'outcome_unknown')
        self.assertEqual(self.rows[0]['reason'], 'TimeoutError')
        self.assertFalse(self.rows[0]['cancelConfirmed'])
        self.check_unresolved()

    def check_corrupt_output(self, scenario):
        self.assertEqual(self.episode(scenario), 'outcome_unknown')
        self.check_stop(self.before_corruption)
        terminal = self.before_corruption['record']
        self.assertEqual((terminal['state'], terminal['elapsedMs']), ('completed', 540))
        self.assertEqual(self.rows[0]['reason'], 'ValueError')
        self.assertFalse(self.cancel_reply['cancelApplied'])
        self.assertEqual(self.rows[0]['cancelRecord']['state'], 'completed')
        self.check_unresolved()

    def test_incomplete_five_axis_stop_blocks_even_after_restart(self):
        self.check_corrupt_output('missing_off')

    def test_missing_driver_write_blocks_even_after_restart(self):
        self.check_corrupt_output('gap')

    def test_new_pose_must_still_be_off_after_valid_terminal(self):
        with self.assertRaisesRegex(ValueError, 'all_off_epoch_unverified'):
            self.episode('active_axis')
        self.assertEqual(len(self.posts), 1)
        self.check_stop(self.rows[0]['action'])
        self.assertFalse(self.cancels)

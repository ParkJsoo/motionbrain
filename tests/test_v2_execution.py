"""실제 정비·호스트 원장과 모의 V2 전송 경로를 함께 검증한다."""
from contextlib import closing
from copy import deepcopy
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import (BoundedActionExecutor, SEQUENCE_V2, V2_CLOSE_PREFIX, canonical_request,
                                       check_v2_shoulder, selected_output_window)
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from learning.m3_sequence_maintenance import append_maintenance, check_entry, _progress
from learning.dual_view_policy import GripperDispatchGate, VisualControl, _stop_reason, run_actions
from learning.phase1_m3 import EARLY_MODE, TARGET, USB_MODE
from learning.pick_approach_audit import policy_digest
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from tests.test_autonomous_output import profile
from tests.test_dual_view_policy import pair
from tests.test_m3_sequence_maintenance import BOOT, evidence, recovered
from tools.run_dual_view_policy import live_catalog


PLAN = dict(controllerProfile=SEQUENCE_V2, poseAwareCandidates=True, useDevicePoseLimits=True,
            ackAlignedGripperCapture=True, asyncActionLookup=True, responsePolicy={},
            minDispatchVisualReserve=.4, maxAge=.69, maxSkew=.69)


class SequencePort(FakePort):
    required_profile = SEQUENCE_V2
    allow_rolled_history = True
    count = 0

    def __init__(self, clock):
        super().__init__(clock)
        self.logbook = evidence()['outputs']
        self.stops = 0

    def preflight(self, request):
        self.sequence_count = self.count
        return dict(deepcopy(self.logbook), verifiedOffSequence=len(self.logbook['entries']))

    def submit(self, request):
        result = super().submit(request)
        self.count += 1
        self.last_record['ordinal'] = result['record']['ordinal'] = self.count
        return result

    def planned_stop(self, request):
        self.stops += 1
        if self.failure == 'lost':
            raise TimeoutError()
        self.last_record.update(state='completed', reason='planned_stop', endedAtMs=100100, elapsedMs=100,
                                outputOff=True, cancelApplied=self.failure != 'race')
        return self.last_record

    def outputs(self):
        rec = self.last_record
        rows = self.logbook['entries']
        for i, motor in enumerate([rec['motor'], 1, 2, 3, 4, 5]):
            rows.append(dict(sequence=len(rows)+1, actionOrdinal=rec['ordinal'], motor=motor,
                             pwm=0 if i else (10 if rec['requestedPwm'] > 0 else -10),
                             reason='forced_off' if i else 'driver_write',
                             atMs=100050 if not i else rec['endedAtMs']))
        return deepcopy(self.logbook)


class SequenceFixture(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        clock = FakeClock()
        self.port = SequencePort(clock)
        self.menu = live_catalog(PLAN, {'elbow/up': profile('elbow/up', 178, 1200)})
        self.core = self.enterContext(closing(BoundedActionExecutor(root/'actions.db', self.port, self.menu, clock=clock)))
        rows, prior = recovered()
        db = self.core.journal
        for row in rows:
            db.insert(row['commandId'], row['fingerprint'], row['request'], row['expiresAt'], {})
            db.save(row['commandId'], row['phase'], row['result'])
        data = evidence()
        data['initialCapability']['fullScalePwm'] = data['capability']['fullScalePwm'] = 255
        reader = Mock()
        reader.capability.side_effect = [data['initialCapability'], data['capability']]
        reader.output_status.side_effect = [data['initialStatus'], data['outputStatus']]
        reader.outputs.return_value = data['outputs']
        with patch('learning.m3_maintenance.time') as t:
            t.monotonic.side_effect = [10., 10.3]
            append_maintenance(db, prior, reader, motor_disconnected=True, devices_connected=True)


class M3PilotTest(SequenceFixture):
    def setUp(self):
        super().setUp()
        self.profiles = {TARGET: profile(TARGET, 178, 1100), 'elbow/up': profile('elbow/up', 178)}
        fixed = dict(PLAN, maxActions=1, controllerBootId=BOOT, profiles=self.profiles)
        self.plan = dict(fixed, phase1M3Pilot=True)
        self.enterContext(patch('learning.phase1_m3.POLICY', policy_digest(fixed)))
        self.policy = Mock()
        self.policy.decide.return_value = dict(action=TARGET, reason='direction')
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)
        self.clock = self.core.clock
        self.gate = GripperDispatchGate(threading.Event(), threading.Event(), paused_at=SimpleNamespace(value=0.))
        self.features = dict(sx=0, sy=-55, nx=0, ny=10, width=50, height=150, gap=130,
                             leftMargin=20, rightMargin=30, sideTracking='paired_markers',
                             sideBox=[500, 500, 50, 150], distalDepth=[-34]*3)

    def use_usb(self):
        camera = 'c'*32
        serial = dict(port='/dev/test-camera', hardwareMac='0123456789ab',
                      retainedPty=dict(path='/dev/pts/4', device=42, boot=camera))
        fixed = dict(self.plan, gripperBootId=camera, gripperSerial=serial)
        del fixed['phase1M3Pilot']
        self.usb_digest = policy_digest(fixed)
        self.enterContext(patch('learning.phase1_m3.USB_POLICY', self.usb_digest))
        self.plan = dict(fixed, phase1M3Pilot=USB_MODE)
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)

    def use_early_review(self):
        from learning.joint_timing import NEAR_PROFILE, pulse_timing
        self.profiles = {k: profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                         for k in ('base/left', 'base/right', 'elbow/up', TARGET, 'wrist/up', 'wrist/down')}
        self.plan.update(phase1M3Pilot=EARLY_MODE, jointTiming=NEAR_PROFILE, profiles=self.profiles)
        self.early_digest = policy_digest(self.plan)
        self.enterContext(patch('learning.phase1_m3.EARLY_POLICY', self.early_digest))
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)

    def pilot(self, change=None, label=TARGET, *, after='progress', camera_stall=False, review=False,
              decorate=None, expect_empty=False):
        def sample(i, boundary):
            vote = dict(pair(label, boundary+i*.1, i + 3*len(self.port.posts)),
                        features=self.features.copy(), reason='direction',
                        candidateVerifiedOffAt=boundary, eligibleActions=sorted(self.profiles), modelAction=label,
                        unsafeMotionCommandId=None)
            if getattr(self.menu, 'edge_clearance', False) is True:
                from tests.test_edge_clearance import withdrawn
                if self.port.posts and after == 'withdrawn':
                    vote['features'] = withdrawn(vote['features'])
                vote.update(self.policy.decide(vote['features'], eligible=sorted(self.profiles)))
                vote['modelAction'] = vote['action']
            if 'gripperSerial' in self.plan:
                vote['nearFrameId'] = self.plan['gripperBootId'] + ':' + str(i + 3*len(self.port.posts))
            if self.port.posts and after == 'progress':
                vote['features']['sy'] += 10
            if self.port.posts and after == 'centered':
                vote.update(action=TARGET, modelAction=TARGET)
                vote['features']['nx'] = 0
            if label == 'hold':
                vote.update(reason='preclose_ready', profile='observed_deep')
            if decorate:
                decorate(vote)
            return vote

        def publish(menu, boundary):
            if self.port.posts and after == 'missing':
                return
            self.current = dict(sample(2, boundary), previousPair=sample(1, boundary))

        def active(req, vote, ack):
            if req:
                if camera_stall:
                    self.clock.sleep(.70)
                    return
                if review:
                    delay = .44 if getattr(self.menu, 'edge_clearance', False) is True else .59
                    self.clock.sleep(.30 if review == 'pending' else delay)
                    self.current = dict(pair(label, ack+.3, 3), modelAction=label,
                                        motionDecision='continue', reason='visual_continue', lastUnsafeHold=0.,
                                        activeCommandId=req['commandId'], activeAcknowledgedAt=ack)
                    return
                self.clock.sleep(.1)
                self.current = dict(pair('hold', self.clock.monotonic(), 3), modelAction='hold',
                                    motionDecision='planned_stop', reason='visual_brake', lastUnsafeHold=0.,
                                    activeCommandId=req['commandId'], activeAcknowledgedAt=ack)

        def record(row):
            rows.append(row)
            if row['executionState'] == 'known_terminal':
                pose.cursor = row['action']['outputSequenceBounds']['last']

        def pose():
            if self.gate.requested.is_set():
                self.gate.paused.set()
                self.gate.paused_at.value = self.clock.monotonic()
            return 210., self.clock.monotonic()
        pose.cursor = 5

        pending = (lambda _: SimpleNamespace(done=lambda: False)) if review == 'pending' else None
        lookup = self.lookup = LookupWorkerFixture(pending)
        if change:
            lookup.check_ready = lambda _: change()
        control = VisualControl(lambda: deepcopy(self.current), .69, .69,
                                clock=self.clock.monotonic, dispatch_reserve=.4)
        rows = []
        self.outcome = run_actions(control, self.menu, self.core, BOOT, pose, 1, record, sleep=self.clock.sleep,
                                   gripper_gate=self.gate, overlap_pose_with_capture=True, on_active=active,
                                   on_off_pose=publish, lookup_worker=lookup, refresh_expired_dispatch=True)
        self.assertFalse(self.gate.requested.is_set())
        if label == 'hold' or expect_empty:
            self.assertFalse(rows)
            return
        self.assertEqual(len(rows), 1)
        return rows[0]

    def lateral_trial(self):
        from learning.joint_timing import NEAR_PROFILE, ONSET_MS, pulse_timing
        self.profiles = {k: profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                         for k in ONSET_MS}
        self.plan = dict(PLAN, maxActions=1, lateralOnlyTrial=True, jointTiming=NEAR_PROFILE,
                         profiles=self.profiles)
        self.policy.center_band = 5.7
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)

    def left_review(self):
        self.lateral_trial()
        self.plan.update(lateralOnlyTrial='left_review_v1', overlapPoseWithCapture=True)
        self.enterContext(patch('tools.run_dual_view_policy.LEFT_REVIEW_POLICY', policy_digest(self.plan)))
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)
        self.features.update(nx=-6.2, sy=-44, distalDepth=[-24]*3)

    def test_left_review_keeps_full_menu_and_rejects_right_without_substitution(self):
        self.left_review()
        self.assertEqual(set(self.menu.eligible_at(210.)), set(self.profiles))
        for invalid in (dict(self.plan, maxAge=.68), dict(self.plan, overlapPoseWithCapture=False)):
            with self.assertRaisesRegex(ValueError, 'left_review_policy_mismatch'):
                live_catalog(invalid, self.profiles, policy=self.policy)
        self.features.update(nx=6.2)
        row = self.pilot(label='base/right')
        self.assertEqual(row['reason'], 'left_review_requires_base_left')
        self.assertFalse(self.port.posts)

    def test_left_review_refuses_unknown_tip_depth(self):
        self.left_review()
        self.features.update(distalDepth=None)
        row = self.pilot(label='base/left')
        self.assertEqual(row['finalAdmissionError'], 'left_review_start_unverified')
        self.assertFalse(self.port.posts)

    def assert_left_review_blocked(self, change):
        self.left_review()
        row = self.pilot(change, label='base/left')
        self.assertEqual(row['executionState'], 'not_sent')
        self.assertFalse(self.port.posts)
        self.assertFalse(row['dispatchAttempted'])
        return row['finalAdmissionError']

    def test_left_review_rechecks_after_lookup_delay(self):
        self.assertEqual(self.assert_left_review_blocked(lambda: self.clock.sleep(.71)),
                         'left_review_expired')

    def test_left_review_rechecks_visual_reserve(self):
        self.assertEqual(self.assert_left_review_blocked(lambda: self.clock.sleep(.31)),
                         'insufficient_visual_time_before_submit')

    def test_left_review_rechecks_camera_fault(self):
        self.assertEqual(self.assert_left_review_blocked(lambda: self.current.update(fault='camera stopped')),
                         'left_review_admission_changed')

    def test_left_review_rechecks_both_frames_and_pause(self):
        self.assertEqual(self.assert_left_review_blocked(
            lambda: self.current['previousPair'].update(nearFrameId='changed')), 'left_review_admission_changed')

    def test_left_review_rechecks_pause(self):
        self.assertEqual(self.assert_left_review_blocked(self.gate.paused.clear), 'left_review_admission_changed')

    def test_left_review_stops_on_continue_and_does_not_repeat_if_stationary(self):
        self.left_review()
        row = self.pilot(label='base/left', review=True, after='unchanged')
        self.assertAlmostEqual(row['lateralReviewAt'], row['gripperPauseConfirmedAt']+.5)
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'lateral_stop_review')
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual(self.outcome, 'visual_progress_unverified')
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))

    def test_left_review_accepts_earlier_brake_and_only_observes_next_vote(self):
        self.left_review()
        row = self.pilot(label='base/left', after='centered')
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'visual_brake')
        self.assertEqual(self.outcome, 'action_budget')
        self.assertEqual(self.current['action'], TARGET)
        self.assertEqual([r['motor'] for r in self.port.posts], [5])

    def test_lateral_trial_rejects_selected_descent_without_replacement(self):
        self.lateral_trial()
        self.assertEqual(set(self.menu.eligible_at(210.)), set(self.profiles))
        row = self.pilot()
        self.assertEqual((row['actionLabel'], row['executionState'], row['reason']),
                         (TARGET, 'not_sent', 'lateral_trial_requires_base'))
        self.assertFalse(self.port.posts)
        self.assertFalse(row['dispatchAttempted'])
        check_entry(self.core.journal, BOOT, 5)

    def test_lateral_trial_reads_new_descent_vote_without_dispatching_it(self):
        self.lateral_trial()
        self.features.update(nx=-10)
        row = self.pilot(label='base/left', after='centered')
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual(self.outcome, 'action_budget')
        self.assertEqual(self.current['action'], TARGET)
        self.assertEqual([r['motor'] for r in self.port.posts], [5])

    def test_lateral_trial_no_progress_blocks_continuation(self):
        self.lateral_trial()
        self.features.update(nx=10)
        self.pilot(label='base/right', after='unchanged')
        self.assertEqual(self.outcome, 'visual_progress_unverified')
        self.assertEqual([r['motor'] for r in self.port.posts], [5])

    def test_lateral_trial_context_rejects_budget_change(self):
        self.lateral_trial()
        with self.assertRaisesRegex(ValueError, 'invalid_lateral_trial_context'):
            run_actions(None, self.menu, self.core, BOOT, None, 2, None)
        self.assertFalse(self.port.posts)

    def test_single_completed_action_and_new_observations(self):
        row = self.pilot()
        self.assertEqual(row['executionState'], 'known_terminal')
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual(self.port.posts, [row['phase1M3Pilot']['request']])
        self.assertEqual(self.outcome, 'phase1_m3_observed')

    def use_edge(self):
        from learning.edge_clearance import MODE
        from learning.joint_timing import SIDE_PROFILE
        from tests.test_edge_clearance import edge_policy, edge_scene
        self.use_early_review()
        self.plan.update(phase1M3Pilot=MODE, jointTiming=SIDE_PROFILE)
        self.enterContext(patch('learning.phase1_m3.EDGE_POLICY', policy_digest(self.plan)))
        self.features, self.policy = edge_scene(), edge_policy()
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)
        self.policy.timings = self.menu.timings

    def test_edge_only_admits_single_up_and_verifies_after_off(self):
        self.use_edge()
        for change in (dict(maxActions=2), dict(jointTiming='approach_near_brake_v3')):
            with self.assertRaisesRegex(ValueError, 'phase1_m3_policy_mismatch'):
                live_catalog(dict(self.plan, **change), self.profiles, policy=self.policy)
        with self.assertRaisesRegex(ValueError, 'phase1_m3_target_required'):
            self.menu.request(TARGET, 214., BOOT, self.menu.command_id(TARGET, 'a'*32))
        row = self.pilot(label='elbow/up', after='withdrawn')
        self.assertEqual(row['clearanceReviewMs'], 440)
        self.assertEqual(row['earlyReviewMs'], 440)
        self.assertEqual(row['phase1M3Pilot']['direction'], 'elbow/up')
        cid, before, after = self.menu.edge_observations
        self.assertEqual(cid, row['commandId'])
        self.assertEqual([[t['frameId'], t['nearFrameId']] for t in before], row['admissionPairs'])
        self.assertTrue(all(t['candidateVerifiedOffAt'] > before[-1]['candidateVerifiedOffAt'] for t in after))
        self.assertEqual([req['pwm'] for req in self.port.posts], [-178])
        self.assertEqual(self.outcome, 'phase1_m3_observed')

    def test_edge_unchanged_after_off(self):
        self.use_edge()
        row = self.pilot(label='elbow/up', after='unchanged', review=True)
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'side_clearance_review')
        self.assertEqual(self.outcome, 'visual_progress_unverified')
        self.assertEqual(len(self.port.posts), 1)

    def test_edge_motion_missing_observation_cancels(self):
        self.use_edge()
        row = self.pilot(label='elbow/up', camera_stall=True)
        self.assertTrue(row['cancelAttempted'])
        self.assertNotEqual(self.outcome, 'phase1_m3_observed')
        self.assertEqual(len(self.port.posts), 1)

    def test_early_review_stops_even_with_continue_and_observes_once(self):
        self.use_early_review()
        self.features.update(height=199, sy=-79, distalDepth=None)
        row = self.pilot(review=True)
        self.assertEqual(row['phase1M3Pilot']['policySha256'], self.early_digest)
        self.assertEqual(row['phase1M3Pilot']['nearReviewMs'], 590)
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'near_descent_review')
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))
        self.assertEqual(self.outcome, 'phase1_m3_observed')

    def test_normal_near_m3_wakes_before_next_pending_poll(self):
        self.use_early_review()
        del self.plan['phase1M3Pilot']
        self.policy.center_band = 5.7
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)
        self.features.update(sy=9, distalDepth=[37]*3)
        row = self.pilot(review='pending', after='missing')
        last = row['motionFeedback'][-1]
        self.assertEqual(last['reason'], 'near_descent_review')
        self.assertAlmostEqual(last['at']-last['acknowledged'], .59)
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))

    def test_early_review_does_not_delay_visual_braking(self):
        self.use_early_review()
        row = self.pilot(after='unchanged')
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'visual_brake')
        self.assertEqual(self.outcome, 'visual_progress_unverified')
        self.assertEqual(len(self.port.posts), 1)

    def test_early_review_only_inside_fixed_window(self):
        self.use_early_review()
        self.features.update(sy=-76, distalDepth=None)
        self.assert_blocked('phase1_m3_review_window_required')
        for change in (dict(maxActions=2), dict(jointTiming='approach_m5_brake_v2')):
            with self.assertRaisesRegex(ValueError, 'phase1_m3_policy_mismatch'):
                live_catalog(dict(self.plan, **change), self.profiles, policy=self.policy)

    def test_usb_single_action_records_distinct_policy(self):
        self.use_usb()
        row = self.pilot()
        self.assertEqual(self.outcome, 'phase1_m3_observed')
        self.assertEqual(row['phase1M3Pilot']['policySha256'], self.usb_digest)
        self.assertEqual(self.port.posts, [row['phase1M3Pilot']['request']])
        self.assertTrue(row['plannedStopConfirmed'])

    def test_usb_rejects_wrong_transport_camera_or_budget(self):
        wifi = self.plan
        self.use_usb()
        serial = self.plan['gripperSerial']
        for bad in (dict(wifi, phase1M3Pilot=USB_MODE), dict(self.plan, phase1M3Pilot=True),
                    dict(self.plan, gripperBootId='d'*32), dict(self.plan, maxActions=2),
                    dict(self.plan, gripperSerial=dict(serial, hardwareMac='0123456789ac')),
                    dict(self.plan, gripperSerial={k:v for k,v in serial.items() if k != 'retainedPty'})):
            with self.subTest(plan=bad), self.assertRaises(ValueError):
                live_catalog(bad, self.profiles, policy=self.policy)
        self.assertFalse(self.port.posts)

    def test_usb_rejects_frame_from_different_boot(self):
        self.use_usb()
        self.plan['gripperBootId'] = 'e'*32
        self.assert_blocked('phase1_m3_camera_boot_mismatch')

    def test_usb_stale_before_dispatch(self):
        self.use_usb()
        self.assert_blocked('insufficient_visual_time_before_submit', lambda: self.clock.sleep(.31))

    def test_usb_stall_after_dispatch_cancels_once(self):
        self.use_usb()

        def cancel(request):
            self.port.cancels.append(deepcopy(request))
            self.port.last_record.update(state='cancelled', reason='cancelled', outputOff=True,
                                         elapsedMs=700, endedAtMs=100700)
            return dict(self.port.last_record, cancelApplied=True)

        with patch.object(self.port, 'cancel', cancel):
            row = self.pilot(camera_stall=True)
        self.assertTrue(row['cancelConfirmed'])
        self.assertTrue(row['action']['record']['outputOff'])
        self.assertEqual(row['motionFeedback'][-1]['reason'], 'observation_expired_or_camera_stopped')
        self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.stops), (1, 1, 0))
        self.assertNotEqual(self.outcome, 'phase1_m3_observed')

    def test_usb_unverified_cancel_never_resubmits(self):
        self.use_usb()
        row = self.pilot(camera_stall=True)
        self.assertEqual(row['executionState'], 'outcome_unknown')
        self.assertFalse(row['cancelConfirmed'])
        self.assertEqual(row['motionFeedback'][-1]['decision'], 'cancel')
        self.assertEqual((len(self.port.posts), len(self.port.cancels), self.port.stops), (1, 1, 0))
        self.assertNotEqual(self.outcome, 'phase1_m3_observed')

    def test_initial_preclose_does_not_complete_pilot(self):
        self.pilot(label='hold')
        self.assertFalse(self.port.posts)
        self.assertEqual(self.outcome, 'close_projection_unverified')

    def test_no_new_pair_after_off(self):
        self.pilot(after='missing')
        self.assertEqual(len(self.port.posts), 1)
        self.assertEqual(self.outcome, 'scene_unstable_or_unobserved')

    def test_no_visual_progress_after_off(self):
        self.pilot(after='unchanged')
        self.assertEqual(self.outcome, 'visual_progress_unverified')

    def test_only_target_once_even_when_submit_reply_lost(self):
        self.port.failure = 'submit'
        row = self.pilot()
        proof = row['phase1M3Pilot']
        self.assertEqual(proof['pairs'], row['admissionPairs'])
        self.assertEqual(self.port.posts, [proof['request']])
        self.assertLessEqual(proof['predictedAt'], proof['verifiedAt'])
        self.assertFalse(proof['evaluationEligible'])
        self.assertEqual(self.policy.decide.call_count, 2)
        self.assertEqual(self.policy.decide.call_args.kwargs['eligible'], sorted(self.profiles))
        with self.assertRaisesRegex(ValueError, 'prediction_required'):
            self.menu.verify_prediction(proof['request'])

    def assert_blocked(self, reason, change=None):
        row = self.pilot(change)
        self.assertEqual(row['executionState'], 'not_sent')
        self.assertFalse(row['dispatchAttempted'])
        self.assertFalse(self.port.posts)
        self.assertEqual(row['finalAdmissionError'], reason)

    def test_first_camera_id_changed_after_prediction(self):
        self.assert_blocked('phase1_m3_prediction_changed',
                            lambda: self.current['previousPair'].update(frameId='replaced'))

    def test_second_near_id_changed_after_prediction(self):
        self.assert_blocked('phase1_m3_prediction_changed', lambda: self.current.update(nearFrameId='other'))

    def test_feature_change_with_identical_ids(self):
        self.assert_blocked('phase1_m3_prediction_changed', lambda: self.current['features'].update(sy=-56))

    def test_lost_camera_pause(self):
        self.assert_blocked('phase1_m3_prediction_changed', self.gate.paused.clear)

    def test_changed_command_id_after_prediction(self):
        self.assert_blocked('phase1_m3_prediction_changed',
                            lambda: self.lookup.request.update(commandId='seq-v2-' + 'd'*32))

    def test_prediction_cost_consumes_reserve_without_refresh(self):
        self.assert_blocked('insufficient_visual_time_before_submit', lambda: self.clock.sleep(.31))

    def test_expired_first_frame(self):
        self.assert_blocked('phase1_m3_prediction_changed', lambda: self.clock.sleep(.60))

    def test_separation_required(self):
        self.features.update(sy=-34, distalDepth=[-14]*3)
        self.assert_blocked('phase1_m3_start_unverified')

    def test_missing_depth_inside_sweep_window_blocks_pilot(self):
        self.features.update(distalDepth=None)
        self.assert_blocked('phase1_m3_start_unverified')

    def test_changed_direction_prediction(self):
        self.policy.decide.return_value = dict(action='elbow/up', reason='direction')
        self.assert_blocked('phase1_m3_prediction_mismatch')

    def test_other_direction_is_never_replaced(self):
        self.assertEqual(self.pilot(label='elbow/up')['reason'], 'phase1_m3_target_required')
        self.assertFalse(self.port.posts)

    def test_plan_changes_and_unbound_dispatch(self):
        for change in (dict(maxActions=2), dict(phase1M3Pilot=False), dict(pickTrial={}), dict(maxAge=.68)):
            with self.assertRaisesRegex(ValueError, 'phase1_m3_policy_mismatch'):
                live_catalog(dict(self.plan, **change), self.profiles, policy=self.policy)
        cid = self.menu.command_id(TARGET, 'b'*32)
        req = self.menu.request(TARGET, 210., BOOT, cid)
        self.core.propose(req)
        result = self.core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                                   lookup_worker=LookupWorkerFixture(None), motion_feedback=lambda *_: 'planned_stop',
                                   feedback_deadline=lambda: 101.)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertFalse(self.port.posts)


class SequenceTest(SequenceFixture):
    def step(self, n, decision='planned_stop', **options):
        cid = self.menu.command_id('elbow/up', f'{n:032x}')
        request = self.menu.request('elbow/up', 220, BOOT, cid)
        self.core.propose(request)
        args = dict(dispatch_guard=lambda _: None, lookup_worker=LookupWorkerFixture(None),
                    motion_feedback=lambda *_: decision, feedback_deadline=lambda: 101.)
        return self.core.confirm(cid, confirmed_request=request, **dict(args, **options))

    def test_wrong_shoulder_scale_consumes_only_the_unsent_id(self):
        label = 'shoulder/down'
        menu = live_catalog(PLAN, {label: profile(label, 204, 1500)})
        self.core.limits = menu
        cid = menu.command_id(label, 'e'*32)
        req = menu.request(label, 200., BOOT, cid)
        self.core.propose(req)
        result = self.core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                                   lookup_worker=LookupWorkerFixture(None), motion_feedback=lambda *_: 'planned_stop',
                                   feedback_deadline=lambda: 101.)
        self.assertEqual((result['executionState'], result['dispatchAttempted']), ('not_sent', False))
        self.assertFalse(self.port.posts)
        check_entry(self.core.journal, BOOT, 5)
        self.core.limits = self.menu
        self.assertTrue(self.step(1)['plannedStopConfirmed'])

    def test_full_scale_shoulder_stop_replays_with_its_own_multiplier(self):
        label = 'shoulder/down'
        menu = live_catalog(PLAN, {label: profile(label, 255, 1500)})
        self.core.limits = menu
        cid = menu.command_id(label, 'f'*32)
        req = menu.request(label, 200., BOOT, cid)
        self.assertEqual((cid, req['percent']), ('auto-m4-255-' + 'f'*32, 100))
        self.port.m4_preflight_evidence = dict(
            request=req, verified=True, schemaVersion='motionbrain.m4_preflight.v1',
            fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=dict(motorDefaultSpeed=255, angleDeg=200.))))
        original = self.port.outputs

        def outputs():
            log = original()
            rows = log['entries']
            rows.insert(-5, dict(rows[-5], motor=4))
            for index, row in enumerate(rows, 1):
                row['sequence'] = index
            return log

        self.core.propose(req)
        with patch.object(self.port, 'outputs', outputs):
            result = self.core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                                       lookup_worker=LookupWorkerFixture(None), motion_feedback=lambda *_: 'planned_stop',
                                       feedback_deadline=lambda: 101.)
        self.assertEqual(self.port.posts, [req])
        self.assertTrue(result['plannedStopConfirmed'])
        check_entry(self.core.journal, BOOT, 12)
        row = self.core.journal.records()[-1]
        _progress([row], BOOT)  # 정상 종료 뒤 다른 부팅의 정비에서 같은 원행을 검증할 수 있다.
        with self.assertRaisesRegex(ValueError, 'v2_pwm_contract_changed'):
            _progress([row], BOOT, initial=evidence())  # 과거 204 전용 부팅과 섞지 않는다.
        row['result']['m4PreflightEvidence']['fullStatusReceipt']['json']['shoulderAngle']['motorDefaultSpeed'] = 204
        with self.assertRaisesRegex(ValueError, 'v2_speed_changed'):
            _progress([row], BOOT)

    def test_two_new_ids_and_late_five_off(self):
        first = self.step(1)
        self.assertTrue(first['plannedStopConfirmed'], first)
        self.assertNotIn('cancelAttempted', first)
        self.assertEqual(self.step(2)['action']['record']['ordinal'], 2)
        self.assertEqual((self.port.stops, len(self.port.posts)), (2, 2))
        record = first['action']['record']
        log = first['action']['outputLog']
        log['entries'][-1]['atMs'] += 1000
        record.update(elapsedMs=1100, endedAtMs=101100)
        with self.assertRaisesRegex(ValueError, 'sequence_stop'):
            selected_output_window(dict(log, dropped=5), record, 5, 5)

    def test_lost_stop_does_not_send_cancel_or_replacement(self):
        self.port.failure = 'lost'
        result = self.step(1)
        self.assertEqual(result['executionState'], 'outcome_unknown')
        self.assertFalse(result['plannedStopConfirmed'])
        self.core.cancel(result['commandId'])
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((self.port.stops, len(self.port.posts), self.port.cancels), (1, 1, []))

    def test_stop_race_does_not_continue(self):
        self.port.failure = 'race'
        self.assertFalse(self.step(1)['plannedStopConfirmed'])
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def test_cancelled_is_not_planned(self):
        result = self.step(1, 'cancel')
        self.assertTrue(result['cancelAttempted'])
        self.assertNotIn('plannedStopConfirmed', result)
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def timer_race(self, applied=False, *, planned=False):
        def feedback(*_):
            self.port.clock.sleep(1.078 if planned else 1.231)
            return 'planned_stop' if planned else 'cancel'

        def cancel(request):
            if planned:
                self.port.stops += 1
            else:
                self.port.cancels.append(request)
            self.port.clock.sleep(.055)
            self.port.last_record.update(state='completed', reason='duration_elapsed', outputOff=True,
                                         elapsedMs=1101, endedAtMs=101101, cancelApplied=applied)
            if applied is None:
                del self.port.last_record['cancelApplied']
            return self.port.last_record

        def outputs():
            log = original()
            entries = log['entries']
            entries.insert(-5, dict(entries[-5], motor=3, atMs=101100))
            for index, entry in enumerate(entries, 1):
                entry['sequence'] = index
            return log

        original = self.port.outputs
        with patch.object(self.port, 'planned_stop' if planned else 'cancel', cancel), patch.object(self.port, 'outputs', outputs):
            return self.step(1, motion_feedback=feedback)

    def test_timer_off_window_never_extends_the_drive_budget(self):
        action = self.timer_race(planned=True)['action']
        log, rec = dict(action['outputLog'], dropped=5), action['record']
        for offset in (1097, 1098, 1099, 1100, 1096, 1101):
            log['entries'][-6]['atMs'] = rec['startedAtMs'] + offset
            if 1097 <= offset <= 1100:
                selected_output_window(log, rec, 5, 0)
            else:
                with self.assertRaisesRegex(ValueError, 'sequence_stop'):
                    selected_output_window(log, rec, 5, 0)
        log['entries'][-7]['atMs'] = log['entries'][-6]['atMs'] = rec['startedAtMs'] + 1097
        with self.assertRaisesRegex(ValueError, 'sequence_drive'):
            selected_output_window(log, rec, 5, 0)

    def test_timer_during_planned_stop_preserves_off_proof_and_checks_for_next_action(self):
        result = self.timer_race(planned=True)
        self.assertEqual(result['executionState'], 'known_terminal')
        self.assertEqual(result['action']['record']['reason'], 'duration_elapsed')
        self.assertTrue(result['plannedStopAttempted'])
        self.assertIs(result['plannedStopConfirmed'], False)
        self.assertIs(result['plannedStopApplied'], False)
        self.assertEqual((len(self.port.posts), self.port.stops, self.port.cancels), (1, 1, []))
        step = Mock(sequence_v2=True, timing={}, label='elbow/up', close_id=None,
                    trace=[dict(postAckPair=True, decision='planned_stop')])
        def outcome():
            return _stop_reason(step, result, closing=False, intentional=False,
                                finish_after=None, more_actions=True)
        self.assertIsNone(outcome())
        step.timing['observationExpiredAt'] = 101.1
        self.assertEqual(outcome(), 'observation_expired_at_terminal')
        step.timing.clear()
        step.trace[-1]['decision'] = 'continue'
        self.assertEqual(outcome(), 'visual_termination_unverified')
        check_entry(self.core.journal, BOOT, 12)
        row = self.core.journal.records()[-1]
        for mutate in (lambda r: r.update(plannedStopApplied=True),
                       lambda r: r.update(plannedStopConfirmed=True),
                       lambda r: r.pop('stopHostBounds'),
                       lambda r: r['stopHostBounds'].update(clockId='other'),
                       lambda r: r['action']['outputLog']['entries'][-1].update(pwm=1)):
            bad = deepcopy(row)
            mutate(bad['result'])
            with self.assertRaises(ValueError):
                _progress([bad], BOOT)

    def test_timer_without_explicit_stop_disposition_is_not_confirmed(self):
        self.assertEqual(self.timer_race(applied=None, planned=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((self.port.stops, len(self.port.posts)), (1, 1))

    def test_timer_cannot_also_claim_a_planned_stop(self):
        self.assertEqual(self.timer_race(applied=True, planned=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def test_timer_before_cancel_still_ends_episode_but_preserves_next_cursor(self):
        result = self.timer_race()
        self.assertIs(result['cancelApplied'], False)
        step = Mock(sequence_v2=True, timing={})
        self.assertEqual(_stop_reason(step, result, closing=False, intentional=False,
                                      finish_after=None, more_actions=True), 'timer_completed_before_cancel')
        check_entry(self.core.journal, BOOT, 12)
        self.assertTrue(self.core.stop_requested.is_set())
        row = self.core.journal.records()[-1]
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((len(self.port.posts), len(self.port.cancels)), (1, 1))
        # 이전 호스트는 응답의 적용 여부를 별도로 보존하지 않았다.
        del row['result']['cancelApplied']
        self.assertEqual(_progress([row], BOOT), (12, 2))
        for mutate in (lambda r: r.update(cancelConfirmed=True),
                       lambda r: r.update(cancelApplied=True),
                       lambda r: r.update(plannedStopConfirmed=True),
                       lambda r: r['cancelHostBounds'].update(earliest=100.2),
                       lambda r: r['cancelHostBounds'].update(clockId='other'),
                       lambda r: r['cancelHostBounds'].update(latest=float('nan')),
                       lambda r: r['action']['outputOffHostBounds'].update(latest=104.),
                       lambda r: r['action']['outputLog']['entries'][-1].update(pwm=1)):
            bad = deepcopy(row)
            mutate(bad['result'])
            with self.assertRaises(ValueError):
                _progress([bad], BOOT)

    def test_timer_with_contradictory_cancel_response_stays_locked(self):
        self.assertEqual(self.timer_race(applied=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual(len(self.port.cancels), 1)

    def test_monitor_and_ordinal_required_before_submit(self):
        for i, change in enumerate((dict(lookup_worker=None), dict(motion_feedback=None),
                                    dict(feedback_deadline=None), dict(recover_cancel_reads=True))):
            self.assertFalse(self.step(i, **change)['dispatchAttempted'])
        self.port.count = 1
        self.assertFalse(self.step(5)['dispatchAttempted'])
        self.assertFalse(self.port.posts)


class PlanTest(unittest.TestCase):
    def test_close_id_and_exact_pulse_are_exclusive(self):
        cid = 'seq-v2-c105e001' + 'a'*24
        self.assertEqual(cid, V2_CLOSE_PREFIX + 'a'*24)
        req = dict(profile('gripper/close', 153, 1500)['command'], commandId=cid, bootId=BOOT)
        self.assertEqual(canonical_request(req), req)
        ramp = dict(req, commandId='seq-v2-c105e002'+'a'*24)
        self.assertEqual(canonical_request(ramp), ramp)
        for change in [dict(pwm=-154), dict(pwm=153), dict(motor=2), dict(durationMs=1499)]:
            with self.assertRaises(ValueError):
                canonical_request(dict(ramp, **change))
        for changes in (dict(commandId='seq-v2-'+'a'*32), dict(commandId=cid[:-1]),
                        dict(commandId=cid+'a'), dict(commandId=cid[:-1]+'A'),
                        dict(motor=2), dict(pwm=153), dict(pwm=-154), dict(durationMs=1499),
                        dict(motor=4, kind='shoulder', pwm=0, percent=75, targetDegrees=215.)):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, 'invalid_sequence_v2_request'):
                canonical_request(dict(req, **changes))
        opened = dict(req, commandId='seq-v2-'+'a'*32, pwm=153)
        self.assertEqual(canonical_request(opened), opened)

    def test_contract(self):
        profiles = {'shoulder/down': profile('shoulder/down', 204, 1500)}
        menu = live_catalog(PLAN, profiles)
        self.assertFalse(menu.eligible_at(196.2))
        self.assertEqual(menu.eligible_at(197), ['shoulder/down'])
        for changes in (dict(asyncActionLookup=False), dict(useDevicePoseLimits=False), dict(maxAge=.70),
                        dict(minDispatchVisualReserve=.39), dict(recoverCancelledReads=True)):
            with self.assertRaises(ValueError):
                live_catalog(dict(PLAN, **changes), profiles)
        with self.assertRaises(ValueError):
            live_catalog(PLAN, {'gripper/close': profile('gripper/close')})

    def test_lowering_duration_and_settlement_are_independent(self):
        rec = dict(motor=4, state='completed', targetReached=True, startedAtMs=1000, elapsedMs=1250)
        off = [dict(motor=m, pwm=0, reason='forced_off', atMs=1650) for m in (4,1,2,3,4,5)]
        drive = dict(motor=4, pwm=-20)
        check_v2_shoulder(rec, [drive, *off])
        for bad in ([drive, dict(off[0], atMs=1651), *off[1:]], [drive, off[0], drive, *off]):
            with self.assertRaises(ValueError):
                check_v2_shoulder(rec, bad)
        with self.assertRaises(ValueError):
            check_v2_shoulder(dict(rec, elapsedMs=1249), [drive, *off])

    def test_locked_or_wrong_profile_no_http_submit(self):
        req = dict(profile('elbow/down')['command'], commandId='seq-v2-'+'c'*32, bootId=BOOT)
        port = BoundedActionHTTP('http://localhost', required_profile=SEQUENCE_V2, writes_enabled=True,
                                 token_provider=lambda: 'test', allow_rolled_history=True)
        port.reader = Mock()
        for changes in (dict(sequenceLocked=True), dict(stopOverrun=True), dict(shoulderDownCutoffMs=651),
                        dict(profile='dual_view_sequence_v1')):
            port.reader.capability.return_value = dict(evidence()['capability'], **changes)
            with self.assertRaises(DeviceReadError):
                port.preflight(req)
            with self.assertRaises(DeviceReadError):
                port.planned_stop(req)
        for changes in (dict(pwm=0), dict(durationMs=1510), dict(motor=1, pwm=-178)):
            with self.assertRaises(ValueError):
                canonical_request(dict(req, **changes))

"""실물 없이 촬영 루프, 취소와 정지 후 원본 보존의 경계를 재현한다."""
from contextlib import nullcontext
from copy import deepcopy
import hashlib
import json
import ctypes
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import M3_OUTPUT_PROFILE, M3_RETURN_PROFILE
from learning.dual_view_capture import capture, _send_context
from learning.dual_view_policy import GripperDispatchGate
from learning.m3_feedback import MeasurementFeedback, stable_samples
from learning.m3_visual_measurement import baseline
from learning.m3_trial import trial_request
from learning.open_side_approach import LEGACY_SIDE_VIEW
from tests.test_m3_trial import NEW, sample
from tests.test_m3_visual_measurement import _read, _views


def mailbox():
    # Tests run both sides synchronously and need no OS process semaphores.
    buf = ctypes.create_string_buffer(8192)
    buf.get_lock = Mock(return_value=threading.RLock())
    buf.get_obj = Mock(return_value=buf)
    return buf


class TrackingFaultTests(unittest.TestCase):
    def setUp(self):
        self.stop = threading.Event()
        self.box, self.active = mailbox(), mailbox()
        self.gate = GripperDispatchGate(threading.Event(), threading.Event())
        self.req = trial_request(NEW)
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        helper = self.root/'helper'
        helper.write_bytes(b'fixture')
        self.plan = dict(helper=str(helper), helperSha256=hashlib.sha256(b'fixture').hexdigest(),
            seconds=10, sideSampleFps=8, maxAge=.69, maxSkew=.69, maxActions=1,
            controllerBootId=NEW, controllerProfile=M3_OUTPUT_PROFILE, gripperBootId='b'*32,
            gripperUrl='http://unused', scene={}, external=dict(deviceUniqueId='id', viewConfigurationId=LEGACY_SIDE_VIEW))

    def collect(self, *, failure=None, anchor_box=(1645, 713, 1674, 746), powered=False):
        if self.plan.get('returnCurrentView'):
            from tests.test_m3_pose_return_vision import scene
            from learning.m3_pose_return_vision import baseline as powered_baseline
            side, near = scene()
            hidden, _ = scene(dy=-3)
        elif self.plan['controllerProfile'] == M3_RETURN_PROFILE:
            from learning import m3_return_vision
            from tests.test_m3_return_vision import scene
            side, near = scene()
            hidden, _ = scene(dy=-3)
            before = m3_return_vision.measure(side, near, LEGACY_SIDE_VIEW)
            reference = m3_return_vision.baseline([before]*3)
        else:
            side, near = _views()
            hidden, _ = _views()
            hidden.paste((225, 225, 225), anchor_box)
            before = _read()
            reference = baseline([before]*3)
        if not self.plan.get('returnCurrentView'):
            powered_baseline = baseline
        camera = Mock(lock=nullcontext())
        camera.close.return_value = dict(status='partial', clockBridge=True)
        source = Mock(count=0, max_captures=100, _bindings={})
        source.store.root = self.root
        self.snapshots = []
        offset = 7 if powered else 0  # four calibration pairs, then four distinct IDLE observations
        def bind():
            start = json.loads(self.box.value)['features'] if powered else before
            _send_context(self.active, dict(session='s', boot=NEW, commandId=self.req['commandId'],
                supervisedMotor=3, after=time.monotonic()-.001,
                reference=powered_baseline([start]*4) if powered else reference, last=start,
                anchorFrameId='wrong' if failure == 'binding' else 'side'+str(1+offset)))
        def camera_check():
            if source.count == 1+offset:
                bind()
            if source.count == 3+offset:
                _send_context(self.active, None)
        camera.check.side_effect = camera_check
        def take(**_):
            source.count += 1
            i = source.count
            if powered and i <= 5:
                self.assertFalse(self.box.value)
            elif i > 1:
                self.snapshots.append(json.loads(self.box.value))
            if i == 2 and failure in ('clear', 'delayed'):
                _send_context(self.active, None)
            if i == 4 and failure == 'transport':
                raise OSError('camera disconnected')
            last = (8 if failure == 'late' else 7)+offset
            if i == last:
                self.stop.set()
            self.assertLessEqual(i, last)
            t = time.monotonic()
            fid = 'near'+str(i)
            source._bindings[fid] = dict(folder=str(i))
            if i != 2 or failure != 'delayed':
                camera.frames = [dict(frameIndex=i, frameId='side'+str(i), sourceEarliest=t, sourceLatest=t, stdoutReadAt=t)]
            return dict(frame=dict(frameId=fid), sourceEarliest=t, sourceLatest=t, persistedAt=t)
        source.capture.side_effect = take
        def image(*_):
            if failure == 'pre':
                return hidden
            if failure == 'late':
                return hidden if source.count == 8 else side
            return hidden if source.count == 2+offset and failure != 'normal' else side
        for name, obj in [('ActionRecorder',camera), ('GripperObservationSource',source), ('gripper_image',near)]:
            self.enterContext(patch('learning.dual_view_capture.'+name, return_value=obj))
        self.enterContext(patch('learning.dual_view_capture.side_image',side_effect=image))
        expected = (self.assertRaisesRegex(ValueError, 'm3_tracking_failed_evidence_only')
                    if failure in (None, 'late', 'clear') else nullcontext())
        with expected:
            capture(self.plan, self.root, 's', self.stop, self.box, active_mailbox=self.active,
                    gripper_gate=self.gate, measure_m3=True,
                    sample_idle_after=time.monotonic() if powered else None)
        return list(map(json.loads, (self.root/'decisions.jsonl').read_text().splitlines()))

    def test_current_return_binds_idle_camera_feedback_and_latches_rise(self):
        from learning import m3_pose_return_vision as vision
        from learning.m3_feedback import _vision

        self.plan.update(controllerProfile=M3_RETURN_PROFILE, returnCurrentView=True)
        self.req = trial_request(NEW, returning=True)
        rows = self.collect(powered=True)
        ref = vision.baseline([row['features'] for row in rows[:4]])
        self.assertIs(_vision(self.req, ref), vision)
        self.assertEqual(ref['idleReference']['firstFrameId'], 'side1')
        self.assertEqual(rows[4]['trackingFailure']['frameId'], 'side9')
        # 두 번째 활성 실패도 디스크에 보존하되 첫 중단 원본을 덮어쓰지 않는다.
        self.assertEqual([p['frameId'] for p in rows[4:7]], ['side9', 'side10', 'side11'])
        self.assertEqual([p['frameId'] for p in self.snapshots[4:7]], ['side9', 'side9', 'side11'])
        self.assertIsNone(self.snapshots[6]['activeCommandId'])
        for pair in rows[4:]:
            self.assertEqual(pair['trackingFailure']['reason'], 'm3_return_rise_observed')
            self.assertFalse(pair['trainingEligible'] or pair['controlEligible'])

    def test_current_return_excludes_other_profiles_and_historical_registration(self):
        for profile, boundary, extra in ((M3_OUTPUT_PROFILE, 1, {}), (M3_RETURN_PROFILE, None, {}),
                (M3_RETURN_PROFILE, 1, dict(sampleRegistration={})),
                (M3_RETURN_PROFILE, 1, dict(sampleCurrentView=True))):
            plan = dict(self.plan, controllerProfile=profile, returnCurrentView=True, **extra)
            with self.assertRaisesRegex(ValueError, 'invalid_m3_'):
                capture(plan, self.root, 's', self.stop, self.box, active_mailbox=self.active,
                        gripper_gate=self.gate, measure_m3=True, sample_idle_after=boundary)

    def test_rise_stops_and_cannot_be_cleared_by_later_still_pairs(self):
        self.plan['controllerProfile'] = M3_RETURN_PROFILE
        self.req = trial_request(NEW, returning=True)
        rows = self.collect()
        self.assertEqual(rows[0]['features']['sideMode'], 'm3_return_start')
        for row in rows[1:]:
            self.assertEqual(row['trackingFailure']['reason'], 'm3_return_rise_observed')
            self.assertEqual(row['trackingFailure']['commandId'], self.req['commandId'])
            self.assertFalse(row['controlEligible'] or row['trainingEligible'])
        self.assertEqual([r['activeCommandId'] for r in rows[3:]], [None]*4)

    def test_descent_binding_cannot_start_return(self):
        self.plan['controllerProfile'] = M3_RETURN_PROFILE
        with self.assertRaisesRegex(ValueError, 'm3_'):
            self.collect(failure='normal')

    def test_first_tracking_fault_is_latched_across_new_images_and_context_clear(self):
        rows = self.collect()
        self.assertEqual(len(rows), 7)
        self.assertEqual(rows[0]['action'], 'observe')
        cause = rows[1]['trackingFailure']
        self.assertEqual((cause['frameId'],cause['nearFrameId'],cause['commandId']),
                         ('side2','near2',self.req['commandId']))
        self.assertIn('yellow_patch', cause['reason'])
        for pair in rows[1:] + self.snapshots[1:]:
            self.assertEqual(pair['trackingFailure'], cause)
            self.assertTrue(pair['fault'] and pair['evidenceOnly'])
            self.assertFalse(pair['trainingEligible'] or pair['controlEligible'])
            self.assertNotIn('features', pair)
            self.assertEqual(pair['action'], 'hold')
        self.assertEqual(json.loads(self.box.value)['trackingFailure'], cause)
        self.assertEqual([r['activeCommandId'] for r in rows[3:]], [None]*4)
        self.assertEqual(len({r['nearFrameId'] for r in rows[3:]}), 4)

    def test_real_capture_binding_and_normal_tracking_with_mocked_devices(self):
        rows = self.collect(failure='normal')
        self.assertEqual(len(rows), 7)
        self.assertTrue(all(row['action']=='observe' for row in rows))
        self.assertTrue(all(row['features']['anchorFrameId']=='side1' for row in rows[1:]))

    def test_failed_source_is_not_a_successful_archive(self):
        with self.assertRaisesRegex(OSError,'disconnected'):
            self.collect(failure='transport')
        self.assertTrue(json.loads(self.box.value)['fault'])
        self.assertEqual(len((self.root/'decisions.jsonl').read_text().splitlines()),3)

    def test_fault_in_flight_during_shutdown_fails_capture_even_after_context_clear(self):
        rows = self.collect(failure='late')
        self.assertTrue(all(r['action'] == 'observe' for r in rows[:-1]))
        self.assertIsNone(rows[-1]['activeCommandId'])
        self.assertEqual(rows[-1]['trackingFailure']['frameId'], 'side8')
        self.assertTrue(json.loads(self.box.value)['fault'])

    def test_first_post_ack_capture_keeps_its_binding_when_cancel_finishes_during_get(self):
        rows = self.collect(failure='clear')
        self.assertEqual(rows[1]['trackingFailure']['commandId'], self.req['commandId'])
        self.assertTrue(all(row['fault'] for row in rows[1:]))
        self.assertTrue(all(row['activeCommandId'] is None for row in rows[2:]))

    def test_delayed_external_frame_during_cancel_cannot_reset_template(self):
        rows = self.collect(failure='delayed')
        self.assertEqual(rows[1]['frameId'], 'side3')
        self.assertIsNone(rows[1]['activeCommandId'])
        self.assertTrue(all(r['features']['anchorFrameId'] == 'side1' for r in rows[1:]))

    def test_bad_initial_observation_and_wrong_binding_still_stop_capture(self):
        for case, error in [('pre','yellow_patch'), ('binding','unbound_frame')]:
            with self.subTest(case=case):
                self.root = self.root / case
                self.root.mkdir()
                with self.assertRaisesRegex(ValueError,error):
                    self.collect(failure=case)
                packet = json.loads(self.box.value)
                self.assertTrue(packet['fault'])
                self.assertNotIn('evidenceOnly',packet)

    def fault(self, i, ts):
        p = sample(i, ts)
        p.pop('features')
        return dict(p, fault=True, action='hold', evidenceOnly=True, controlEligible=False,
                    trainingEligible=False, trackingFailure=dict(reason='m3_anchor_registration'))

    def test_owner_cancels_without_waiting_for_post_stop_capture(self):
        current = dict(sample(2, 10.1), previousPair=sample(1, 10.))
        latest = Mock(side_effect=[current,current,self.fault(3,10.2),current])
        ref = baseline([sample(i, 9.4+i*.1)['features'] for i in range(3)])
        monitor = MeasurementFeedback(self.req,'s',latest,self.active,self.gate,9.2,ref,
            clock=lambda:10.2,sleep=lambda _:self.gate.paused.set())
        monitor.guard(self.req)
        self.assertEqual(monitor(self.req,10.2),'cancel')
        self.assertIn('m3_anchor_registration',monitor.abort)
        self.assertEqual(monitor(self.req,10.2),'cancel')
        self.assertEqual(latest.call_count,3)
        self.assertEqual(monitor.failure_pair, self.fault(3,10.2))
        self.assertEqual(monitor.failure_received_at, 10.2)
        self.assertEqual(monitor.last, current)
        self.assertEqual(monitor.dispatch_pair, current)
        self.assertFalse(monitor.trace)
        monitor.close()

    def test_end_wait_never_accepts_archived_pairs_as_a_success(self):
        rows = [self.fault(i, 10+i*.06) for i in range(9)]
        rows[2]['activeCommandId'] = self.req['commandId']
        rows[5]['nearFrameId'] = rows[3]['nearFrameId']
        rows[6]['extClock'] = deepcopy(rows[4]['extClock'])
        read = Mock(side_effect=rows)
        with self.assertRaisesRegex(ValueError,'evidence_only'):
            stable_samples(read,'s',10.07,clock=lambda:10.55,sleep=lambda _:None)
        self.assertEqual(read.call_count,9)
        with self.assertRaisesRegex(ValueError,'interrupted'):
            stable_samples(Mock(side_effect=[rows[0],sample(1,10.2)]),'s',10.07,clock=lambda:10.55,sleep=lambda _:None)
        now = [10.55]
        def tick(_):
            now[0] += 1
        with self.assertRaisesRegex(ValueError,'archive_incomplete'):
            stable_samples(lambda:rows[0],'s',10.07,clock=lambda:now[0],sleep=tick)

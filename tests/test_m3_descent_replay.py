"""실제 V2 선택·전송·종료 검사와 모의 포트에서 가림 보정을 대조한다."""
from copy import deepcopy
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from learning.dual_view_policy import GripperDispatchGate, VisualControl, run_actions
from learning.joint_timing import NEAR_PROFILE, ONSET_MS, pulse_timing
from learning.m3_brake_observer import M3BrakeObserver
from learning.m3_descent_replay import LABEL, M3DescentReplay
from learning.occluded_jaw import JawCorrespondence
from tests import test_v2_execution as v2
from tests.test_autonomous_output import profile
from tests.test_dual_view_policy import pair
from tests.test_jaw_body_flow import pair as anchor, scene
from tools.run_dual_view_policy import live_catalog


class ReplayTest(v2.SequenceFixture):
    def simulate(self, observer, initial, moving, after, *, failure=None):
        clock = self.core.clock
        profiles = {k: profile(k, 204 if k == 'base/right' else 178, pulse_timing(k)['durationMs'])
                    for k in ONSET_MS}
        plan = dict(v2.PLAN, maxActions=1, jointTiming=NEAR_PROFILE)
        catalog = self.core.limits = live_catalog(plan, profiles, policy=observer.policy)
        self.bridge = bridge = M3DescentReplay(observer)
        self.rows, self.samples = [], []
        gate = GripperDispatchGate(Event(), Event(), paused_at=SimpleNamespace(value=0.))

        def pose():
            if gate.requested.is_set():
                gate.paused.set()
                gate.paused_at.value = clock.monotonic()
            return 214.98, clock.monotonic()
        pose.cursor = 5

        def feed(data):
            rgb, features = data
            clock.sleep(.1)
            stamp = clock.monotonic()
            index = observer.next_index
            sample = dict(pair('hold', stamp, index), decidedAt=stamp)
            if bridge.ack is not None and bridge.off is None:
                if failure == 'camera':
                    sample['fault'] = True
                if failure == 'unbound':
                    sample['activeCommandId'] = 'other'
            if failure == 'reused' and self.rows:
                sample['nearFrameId'] = self.samples[0]['nearFrameId']
            if failure == 'stale' and self.rows:
                sample['extClock']['sourceEarliest'] = bridge.off
            try:
                vote = bridge.pair(index, rgb, features, sample, self.labels, self.boundary)
            except ValueError as exc:
                vote = dict(action='hold', fault=True, reason=str(exc))
            self.samples.append(vote)
            return vote

        def publish(labels, boundary):
            self.labels, self.boundary = labels, boundary
            self.waiting = iter(after if self.rows else initial)
            self.current = None

        def latest():
            if self.waiting is not None and not (self.current or {}).get('fault'):
                data = next(self.waiting, None)
                if data is None:
                    self.waiting = None
                else:
                    self.current = feed(data)
            return deepcopy(self.current)

        def active(request, vote, ack):
            bridge.active(request, vote, ack)
            if request:
                self.waiting = None
                if failure == 'timeout':
                    clock.sleep(.70)
                else:
                    self.current = feed(moving)

        def record(result):
            self.rows.append(result)
            if result.get('plannedStopConfirmed') and 'transitionOutputError' not in result:
                try:
                    bridge.terminal(result, pose.cursor)
                except ValueError as exc:
                    self.terminal_error = str(exc)
                pose.cursor = result['action']['outputSequenceBounds']['last']

        control = VisualControl(latest, .69, .69, clock=clock.monotonic, dispatch_reserve=.4)
        lookup = v2.LookupWorkerFixture(lambda _: SimpleNamespace(done=lambda: False))
        return run_actions(control, catalog, self.core, v2.BOOT, pose, 1, record, sleep=clock.sleep,
                           gripper_gate=gate, overlap_pose_with_capture=True, on_active=active,
                           on_off_pose=publish, lookup_worker=lookup,
                           refresh_expired_dispatch=True)

    def replay(self, failure=None):
        def predict(f, *, eligible, active_action=None):
            if active_action:
                if failure == 'no_progress':
                    return dict(action=LABEL, motionDecision='continue', reason='visual_continue')
                return dict(action='hold', motionDecision='planned_stop', reason='visual_brake')
            if f['sy'] > 26:
                return dict(action='hold', reason='preclose_ready', profile='observed_deep')
            return dict(action=LABEL, reason='visual_direction_gain')

        policy = Mock(center_band=5.7)
        policy.decide.side_effect = predict
        observer = M3BrakeObserver(policy, JawCorrespondence(anchor(850, 600), anchor(865, 630)),
                                   Mock(slope=np.array([.06, .1])))
        for i in range(3):
            observer.advance(i, anchor(865, 630))

        def data(y):
            rgb = scene(865+y//2, 630+y, cover=True)
            features = dict(sideBox=[822, 620, 55, 190], sideTracking='paired_markers',
                            sx=0, sy=-2, nx=0, ny=20+y/3, gap=130, distalDepth=[35+y]*3)
            return rgb, features

        moving = data(8)
        if failure == 'depth':
            moving[1]['distalDepth'] = None
        if failure == 'tracking':
            moving[0].fill(0)
        if failure == 'lost':
            self.port.failure = 'lost'
        if failure == 'missing_axis':
            outputs = self.port.outputs

            def incomplete():
                log = outputs()
                log['entries'].pop()
                return log

            self.port.outputs = incomplete
        if failure == 'no_progress':
            moving = data(0)
        return self.simulate(observer, [data(0), data(0)], moving,
                             [data(12), data(20), data(20)], failure=failure)

    def test_stop_then_wait_for_stable_new_pairs_without_authorizing_close(self):
        # M3 재생은 원래 목표 투표를 보존하지만 양안 닫기 단면을 제공하지 않는다.
        self.assertEqual(self.replay(), 'close_projection_unverified')
        self.assertEqual([v['reason'] for v in self.samples[-2:]], ['preclose_ready']*2)
        self.assertTrue(all(v['action'] == 'hold' for v in self.samples[-2:]))
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))
        self.assertTrue(self.rows[0]['plannedStopConfirmed'])
        self.assertNotIn('previousPair', self.samples[-2])
        self.assertIn('previousPair', self.samples[-1])
        self.assertFalse(any(v['controlEligible'] for v in self.samples))

    def test_tracking_loss(self):
        self.assert_cancel('tracking')

    def test_camera_fault(self):
        self.assert_cancel('camera')
        self.assertEqual(self.samples[-1]['reason'], 'm3_replay_camera_fault')

    def test_unbound_feedback(self):
        self.assert_cancel('unbound')
        self.assertEqual(self.samples[-1]['reason'], 'm3_replay_context_mismatch')

    def test_depth_loss(self):
        self.assert_cancel('depth')

    def test_timeout(self):
        self.assert_cancel('timeout')

    def test_no_progress_review(self):
        self.assertNotEqual(self.replay('no_progress'), 'preclose_ready')
        self.assertEqual(self.terminal_error, 'unconfirmed_m3_brake')
        last = self.rows[0]['motionFeedback'][-1]
        self.assertEqual(last['reason'], 'near_descent_review')
        self.assertAlmostEqual(last['at']-last['acknowledged'], .59)

    def assert_cancel(self, mode):
        self.assertNotEqual(self.replay(mode), 'preclose_ready')
        self.assertEqual((len(self.port.posts), len(self.port.cancels)), (1, 1))
        self.assertIsNone(self.bridge.off)

    def test_lost_stop(self):
        self.assertNotEqual(self.replay('lost'), 'preclose_ready')
        self.assertIsNone(self.bridge.off)
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))

    def test_missing_axis_does_not_enter_post_stop(self):
        self.assertNotEqual(self.replay('missing_axis'), 'preclose_ready')
        self.assertIsNone(self.bridge.off)
        self.assertEqual(len(self.port.posts), 1)
        self.assertEqual(len(self.samples), 3)

    def test_stale_after_off(self):
        self.assertEqual(self.replay('stale'), 'camera_stopped')
        self.assertEqual(self.samples[-1]['reason'], 'stale_m3_replay_pair')

    def test_duplicate_after_off(self):
        self.assertEqual(self.replay('reused'), 'camera_stopped')
        self.assertEqual(self.samples[-1]['reason'], 'reused_m3_replay_pair')

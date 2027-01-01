"""M3 단발 접근의 합의, 전송 직전 재확인과 감시 중단 조건."""
from threading import Event, Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from learning.dual_view_policy import GripperDispatchGate, PoseRejected, VisualControl
from learning.m3_agreement import (AgreementMonitor, BodyRegistration, LABEL, _alternate,
                                   stable_agreement, validate_plan)
from learning.pick_approach_audit import policy_digest
from tests import test_v2_execution as v2
from tests.test_sequence_approach import policy
from tools.run_dual_view_policy import live_catalog


def start():
    return dict(sx=0, sy=9, nx=-1.7, ny=22, gap=130, width=65, height=200,
                leftMargin=33, rightMargin=35, sideTracking='paired_markers',
                sideBox=[868, 650, 65, 200], distalDepth=[37]*3)


class MonitorTest(unittest.TestCase):
    def setUp(self):
        self.monitor = m = AgreementMonitor.__new__(AgreementMonitor)
        m.policy, m.body, m.registration = Mock(), Mock(), Mock()
        m.failed = False
        m.command = m.start = m.brake = None
        m.body.next_index = 0
        m.body.record = dict(estimatedRear=[900.5, 659], covered=True)
        m.body.compare.return_value = dict(features=start())
        m.registration.estimate.return_value = np.array([900.5, 659.])
        m.policy.decide.return_value = dict(action=LABEL, reason='visual_direction_gain')
        self.vote = dict(features=start(), action='hold', reason='approach_depth_unverified')

    def check(self, active=None):
        frame = dict(frameId='f', frameIndex=0)
        camera = SimpleNamespace(frames=[frame], lock=Lock())
        return self.monitor.compare(camera, frame, Image.new('RGB', (1, 1)), self.vote,
                                    active, dict(labels=[LABEL], after=1.), 4.)

    def test_second_estimate_has_own_depth_check(self):
        _alternate(start(), np.array([902.5, 659]))
        with self.assertRaisesRegex(ValueError, 'estimates_disagree'):
            _alternate(start(), np.array([902.51, 659]))
        with self.assertRaisesRegex(ValueError, 'depth_unverified'):
            _alternate(dict(start(), distalDepth=[44]*3), np.array([900, 658]))

    def test_unpaired_frame_also_vetoes(self):
        m = self.monitor
        m.read_side = Mock(return_value=Image.new('RGB', (1, 1)))
        m.config = {}
        m.registration.estimate.side_effect = [np.array([904, 659]), np.array([900, 659])]
        frame = dict(frameId='f', frameIndex=1)
        camera = SimpleNamespace(frames=[dict(frameIndex=0), frame], root='r', lock=Lock())
        with self.assertRaisesRegex(ValueError, 'estimates_disagree'):
            m.compare(camera, frame, None, self.vote, None, None, 4.)
        with self.assertRaisesRegex(ValueError, 'agreement_ended'):
            self.check()

    def test_two_stable_estimates_required(self):
        a = self.check()
        self.assertTrue(stable_agreement(a, a))
        self.assertFalse(stable_agreement(dict(a, m3Rear=[899., 659]),
                                          dict(a, m3Rear=[902., 659])))

    def test_action_disagreement_before_entry(self):
        self.monitor.policy.decide.side_effect = [dict(action=LABEL, reason='visual_direction_gain'),
                                                  dict(action='hold', reason='no_visual_direction_gain')]
        with self.assertRaisesRegex(ValueError, 'policies_disagree'):
            self.check()

    def active(self):
        self.check()
        self.vote.update(activeCommandId='a')
        return dict(commandId='a', action=dict(label=LABEL, startFeatures=start()), after=3.)

    def test_motion_missing_registration_latches(self):
        active = self.active()
        self.monitor.registration.estimate.side_effect = ValueError('missing')
        with self.assertRaisesRegex(ValueError, 'missing'):
            self.check(active)
        with self.assertRaisesRegex(ValueError, 'agreement_ended'):
            self.check(active)

    def test_original_reversal_cannot_be_overruled(self):
        active = self.active()
        self.vote['reason'] = 'visual_motion_reversed'
        self.monitor.policy.decide.return_value = dict(action=LABEL, motionDecision='continue',
                                                      reason='visual_continue')
        with self.assertRaisesRegex(ValueError, 'motion_veto'):
            self.check(active)

    def test_stale_ack_fails(self):
        with self.assertRaisesRegex(ValueError, 'ack_mismatch'):
            self.check(dict(self.active(), after=4.))

    def test_pending_off_readback_needs_two_new_pairs(self):
        m = self.monitor
        m.command = ('a', .5)
        self.vote.update(reason='await_pair_after_candidate_readback', features={})
        with patch.object(m, '_advance', return_value=(np.array([900.5, 659]), m.body.record)):
            result = m.compare(None, None, None, self.vote, None, dict(after=1.), 1.)
        self.assertFalse(m.failed)
        self.assertFalse(stable_agreement(result, result))
        self.assertEqual(result['action'], 'hold')
        m.body.compare.assert_not_called()

    def test_pending_readback_never_discards_active_failure(self):
        active = self.active()
        self.vote.update(reason='await_pair_after_candidate_readback', features={})
        with self.assertRaisesRegex(ValueError, 'input_unavailable'):
            self.check(active)

    def test_reversal_after_brake_is_not_hidden(self):
        active = self.active()
        self.monitor.brake = 'visual_brake'
        self.vote['reason'] = 'visual_motion_reversed'
        with self.assertRaisesRegex(ValueError, 'original_motion_veto'):
            self.check(active)

    def test_post_brake_hold_is_not_hidden(self):
        active = self.active()
        self.monitor.brake = 'visual_brake'
        self.monitor.policy.decide.return_value = dict(action='hold', reason='visual_motion_reversed')
        with self.assertRaisesRegex(ValueError, 'dissent_after_brake'):
            self.check(active)

    def test_registration_requires_texture(self):
        with self.assertRaisesRegex(ValueError, 'texture_missing'):
            BodyRegistration(np.zeros((1080, 1920, 3), np.uint8), [901, 659])

    def test_late_first_pair_cannot_restore_review(self):
        current = v2.pair(LABEL, 1.595, 2)
        current.update(activeCommandId='a', activeAcknowledgedAt=1., lastUnsafeHold=0.,
                       motionDecision='continue', modelAction=LABEL)
        clock = v2.FakeClock()
        clock.now = 1.
        check = VisualControl(lambda: current, .69, .69, clock=clock.monotonic).feedback(
            LABEL, 0, admitted_pair=v2.pair(LABEL, .93, 1), sequence_v2=True,
            near_review_ms=590, m3_agreement=True)
        clock.now = 1.60
        self.assertEqual(check(dict(commandId='a'), 1.), 'cancel')

    def test_calibration_not_replaceable(self):
        p = dict(m3Agreement=dict(idleEnd=dict(frame={}, root='r')), responsePolicy={})
        with self.assertRaisesRegex(ValueError, 'plan_changed'):
            validate_plan(p)


class DispatchTest(v2.SequenceFixture):
    use_early_review = v2.M3PilotTest.use_early_review
    pilot = v2.M3PilotTest.pilot

    def configure(self):
        self.plan = dict(v2.PLAN, maxActions=1, controllerBootId=v2.BOOT)
        self.policy = Mock()
        self.clock = self.core.clock
        self.use_early_review()
        del self.plan['phase1M3Pilot']
        self.plan.update(m3Agreement={}, overlapPoseWithCapture=True)
        self.enterContext(patch('learning.m3_agreement.POLICY', policy_digest(self.plan)))
        self.policy = policy()
        self.policy.decide = Mock(return_value=dict(action=LABEL, reason='visual_direction_gain'))
        self.menu = self.core.limits = live_catalog(self.plan, self.profiles, policy=self.policy)
        self.features = start()
        self.gate = GripperDispatchGate(Event(), Event(), paused_at=SimpleNamespace(value=0.))

    def test_non_m3_submission_blocked(self):
        self.configure()
        with self.assertRaisesRegex(PoseRejected, 'agreement_target'):
            self.menu.request('wrist/down', 215., v2.BOOT, self.menu.command_id('wrist/down', 'a'*32))

    def test_missing_second_estimate_never_posts(self):
        self.configure()
        self.pilot(expect_empty=True)
        self.assertEqual(self.outcome, 'scene_unstable_or_unobserved')
        self.assertFalse(self.port.posts)

    @staticmethod
    def decorate(vote):
        vote.update(m3Rear=[900.5, 659], reason='visual_direction_gain')

    def test_changed_after_last_check_blocks_submission(self):
        self.configure()
        row = self.pilot(change=lambda: self.current.update(m3Rear=[910, 659]),
                         decorate=self.decorate)
        self.assertEqual(row['executionState'], 'not_sent')
        self.assertFalse(self.port.posts)

    def test_fault_during_reprediction_blocks_submission(self):
        self.configure()

        def lose_camera(*args, **kwargs):
            self.gate.paused.clear()
            self.current = dict(fault=True, action='hold')
            return dict(action=LABEL, reason='visual_direction_gain')

        self.policy.decide.side_effect = lose_camera
        row = self.pilot(decorate=self.decorate)
        self.assertEqual(row['executionState'], 'not_sent')
        self.assertFalse(self.port.posts)

    def test_one_brake_and_no_replacement_if_off_pair_missing(self):
        self.configure()
        row = self.pilot(decorate=self.decorate, after='missing')
        self.assertTrue(row['plannedStopConfirmed'])
        self.assertEqual((len(self.port.posts), self.port.stops), (1, 1))
        self.assertEqual(self.outcome, 'scene_unstable_or_unobserved')

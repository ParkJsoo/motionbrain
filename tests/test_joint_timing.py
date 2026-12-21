"""관절별 V2 기동 시간, 출력 상한 및 기동 중 영상 정지를 검증한다."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.dual_view_capture import load_policy, response_vote
from learning.joint_timing import BRAKE_PROFILE, PROFILE, pulse_timing
from learning.open_side_approach import LEGACY_SIDE_VIEW
from tests.test_autonomous_output import profile
from tests.test_relative_response_policy import artifact
from tests.test_sequence_approach import scene
from tests.test_v2_execution import PLAN
from tools.run_dual_view_policy import execution_profiles, live_catalog


class TimingTest(unittest.TestCase):
    def setUp(self):
        self.times = {'wrist/up': 1200, 'wrist/down': 1050, 'elbow/up': 1000,
                      'elbow/down': 1100, 'base/left': 1500, 'base/right': 1500}
        profiles = {k: profile(k, 204 if k == 'base/right' else 178, ms) for k, ms in self.times.items()}
        model = artifact()
        for label in profiles:
            model['responses'][label].update(profile(label, 105, 950))
        path = Path(self.enterContext(tempfile.TemporaryDirectory()))/'model.json'
        path.write_text(json.dumps(model))
        ref = dict(artifact=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                   approachEvaluation='close_coordinates')
        self.plan = dict(PLAN, responsePolicy=ref, profiles=profiles, jointTiming=PROFILE,
                         external=dict(viewConfigurationId=LEGACY_SIDE_VIEW))

    def test_plan_and_submission_use_same_durations(self):
        catalog = live_catalog(self.plan, execution_profiles(self.plan))
        self.assertEqual(load_policy(self.plan).timings, catalog.timings)
        for label, ms in self.times.items():
            with self.subTest(label=label):
                command = catalog.request(label, 219., 'b'*32, catalog.command_id(label, 'a'*32))
                self.assertEqual(command['durationMs'], ms)
                self.assertEqual(catalog.timings[label]['cutoffMs'], ms-103)
                self.assertEqual(catalog.timings[label]['borrowedDirection'], label == 'base/right')
                self.assertEqual(command['pwm'], self.plan['profiles'][label]['command']['pwm'])
                with self.assertRaisesRegex(ValueError, 'outside_catalog'):
                    catalog.validate(dict(command, durationMs=1300))

    def test_braking_is_opt_in_and_does_not_change_commands(self):
        plan = dict(self.plan, jointTiming=BRAKE_PROFILE)
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(catalog.brake_band, load_policy(plan).center_band)
        self.assertEqual(catalog.timings, load_policy(plan).timings)
        for label, timing in catalog.timings.items():
            expected = pulse_timing(label)
            if label.startswith('base/'):
                expected['visualBrake'] = True
            self.assertEqual(timing, expected)
        for label in ('base/left', 'base/right'):
            invalid = deepcopy(plan)
            invalid['profiles'][label]['command']['pwm'] += 1
            with self.assertRaisesRegex(ValueError, 'joint_timing_m5'):
                load_policy(invalid)
            del invalid['profiles'][label]
            with self.assertRaisesRegex(ValueError, 'joint_timing_m5'):
                live_catalog(invalid, invalid['profiles'])

    def test_small_shift_can_only_request_a_stop_with_consistent_edges(self):
        from learning.sequence_approach import observed_progress
        policy = load_policy(dict(self.plan, jointTiming=BRAKE_PROFILE))
        for sign, label in ((1, 'base/right'), (-1, 'base/left')):
            start = scene(nx=sign*13.18)
            active = dict(label=label, startFeatures=start)
            def vote(**kw):
                return policy.decide(dict(start, **kw), active_action=active)
            shifted = dict(nx=sign*12.60, leftMargin=start['leftMargin']-sign)
            brake = vote(**shifted)
            self.assertEqual((brake['reason'], brake['motionDecision']), ('visual_brake', 'planned_stop'))
            self.assertFalse(observed_progress(start, brake['features'], label))
            self.assertEqual(load_policy(self.plan).decide(brake['features'], active_action=active)['action'], label)
            self.assertEqual(vote(nx=sign*12.60)['action'], label)
            self.assertEqual(vote(**shifted, rightMargin=start['rightMargin']-sign)['action'], label)
            self.assertEqual(vote(**dict(shifted, nx=sign*13.0))['action'], label)
            self.assertEqual(vote(nx=sign*11.)['reason'], 'visual_brake')
            self.assertEqual(vote(nx=sign*17.)['reason'], 'visual_motion_reversed')
            self.assertEqual(vote(**shifted, distalDepth=[1])['reason'], 'visual_motion_context_changed')
            self.assertEqual(vote(**shifted, gap=70)['reason'], 'unsupported_open_approach')
            self.assertEqual(vote(nx=sign*3.)['reason'], 'visual_alignment')

    def test_return_view_only_allows_inward_direction_or_active_lateral_stop(self):
        policy = load_policy(dict(self.plan, jointTiming=BRAKE_PROFILE))
        policy.bounds[0, 2] = -.093
        after = dict(scene(sx=-18, sy=-70, nx=-29, ny=11, gap=132.7),
                     width=58, height=182, leftMargin=9, rightMargin=71,
                     objectWidth=36, objectHeight=51, distalDepth=[-49])
        start = dict(after, nx=13.18, leftMargin=55, rightMargin=29)
        self.assertEqual(policy.decide(after)['action'], 'base/left')
        self.assertEqual(policy.decide(after, eligible=['base/right', 'wrist/down'])['action'], 'hold')
        for change in (dict(nx=-32), dict(ny=100), dict(gap=129), dict(leftMargin=6),
                       dict(distalDepth=[0]), dict(sy=-30), dict(objectWidth=41), dict(sx=50)):
            self.assertEqual(policy.decide(dict(after, **change))['action'], 'hold')
        ctx = dict(label='base/right', startFeatures=start)
        stop = policy.decide(after, active_action=ctx)
        self.assertEqual((stop['reason'], stop['motionDecision']), ('visual_alignment','planned_stop'))
        self.assertEqual(policy.decide(after, active_action=dict(ctx, label='wrist/up'))['reason'],
                         'visual_motion_context_changed')
        left = dict(label='base/left', startFeatures=after)
        self.assertEqual(policy.decide(after, active_action=left)['motionDecision'], 'continue')
        self.assertEqual(policy.decide(dict(after, nx=-26), active_action=left)['reason'], 'visual_brake')
        policy.timings = {}
        self.assertEqual(policy.decide(after)['reason'], 'outside_demonstrated_visual_extent')

    def test_no_silent_extension_or_non_v2_fallback(self):
        original = deepcopy(self.plan)
        original['profiles']['base/right']['command']['durationMs'] = 1200
        for plan in (original, dict(self.plan, jointTiming='unknown'),
                     dict(self.plan, controllerProfile='dual_view_sequence_v1')):
            with self.assertRaisesRegex(ValueError, 'joint_timing'):
                load_policy(plan)
            with self.assertRaisesRegex(ValueError, 'joint_timing'):
                live_catalog(plan, execution_profiles(plan))
        del original['jointTiming']
        self.assertFalse(load_policy(original).timings)
        self.assertEqual(execution_profiles(original)['base/right']['command']['durationMs'], 1200)
        for other in ('shoulder/down', 'gripper/close'):
            with self.assertRaisesRegex(ValueError, 'unsupported_joint_timing'):
                pulse_timing(other)

    def test_late_or_early_progress_never_masks_reversal_or_alignment(self):
        policy = load_policy(self.plan)
        for sign, label in ((1, 'base/right'), (-1, 'base/left')):
            ctx = dict(label=label, startFeatures=scene(nx=sign*14))
            active = dict(action=ctx, commandId='abc', after=100.)
            def observe(nx, age):
                with patch.object(policy, 'observe', return_value=scene(nx=sign*nx)):
                    return response_vote(policy, None, None, 100.+age, active, None)
            self.assertEqual(observe(14, .125)['onsetPhase'], 'starting')
            self.assertEqual(observe(14, 1.125)['onsetPhase'], 'no_progress_yet')
            for age in (.125, 1.125):
                self.assertEqual(observe(17, age)['reason'], 'visual_motion_reversed')
                self.assertEqual(observe(12, age)['motionDecision'], 'continue')
                stop = observe(9, age)
                self.assertEqual((stop['motionDecision'], stop['reason'], stop['onsetPhase']),
                                 ('planned_stop', 'visual_waypoint', 'progress'))
                self.assertEqual(observe(3, age)['reason'], 'visual_alignment')
            self.assertNotIn('observedAfterAckMs', ctx)
            legacy = deepcopy(self.plan)
            del legacy['jointTiming']
            self.assertEqual(load_policy(legacy).decide(scene(nx=sign*9), active_action=ctx)['action'], label)

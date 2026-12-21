"""관절별 V2 기동 시간, 출력 상한 및 기동 중 영상 정지를 검증한다."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.dual_view_capture import load_policy, response_vote
from learning.joint_timing import PROFILE, pulse_timing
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

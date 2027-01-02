"""관절별 V2 기동 시간, 출력 상한 및 기동 중 영상 정지를 검증한다."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from learning.close_goal import candidate_exclusion
from learning.dual_view_capture import effective_vote, load_policy, response_vote
from learning.dual_view_policy import VisualControl, _VisualStep
from learning.joint_timing import (BRAKE_PROFILE, CENTER_PROFILE, DEPTH_PROFILE, NEAR_PROFILE, PREEMPTIVE_PROFILE,
                                   PROFILE, SHOULDER_ONSET_PROFILE,
                                   SHOULDER_PROFILE, SIDE_PROFILE, pulse_timing)
from learning.open_side_approach import LEGACY_SIDE_VIEW
from tests.test_autonomous_output import profile
from tests.test_dual_view_policy import pair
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
        model['responses']['elbow/down'].update(delta=[8,31,2.84,8.11,-.17], progressChannels=[1,3])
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

    def test_lateral_trial_preserves_votes_and_rechecks_axis_at_submission(self):
        from learning.dual_view_policy import PoseRejected
        plan = dict(self.plan, jointTiming=NEAR_PROFILE, lateralOnlyTrial=True, maxActions=1)
        plain = dict(self.plan, jointTiming=NEAR_PROFILE, maxActions=1)
        catalog = live_catalog(plan, execution_profiles(plan))
        ordinary = live_catalog(plain, execution_profiles(plain))
        for nx in (-10., 0., 10.):
            f = scene(sy=-70, nx=nx, ny=14.)
            self.assertEqual(load_policy(plan).decide(f, eligible=catalog.eligible_at(215.)),
                             load_policy(plain).decide(f, eligible=ordinary.eligible_at(215.)))
        for label in self.times:
            command = ordinary.request(label, 215., 'b'*32, ordinary.command_id(label, 'c'*32))
            if label.startswith('base/'):
                self.assertEqual(catalog.validate(command), command)
            else:
                with self.assertRaisesRegex(PoseRejected, 'lateral_trial_requires_base'):
                    catalog.validate(command)
        for change in (dict(lateralOnlyTrial=1), dict(maxActions=True), dict(maxActions=2),
                       dict(jointTiming=PROFILE), dict(phase1M3Pilot=True), dict(tableGrip={}),
                       dict(profiles={k: v for k, v in plan['profiles'].items() if k != 'elbow/down'})):
            invalid = dict(plan, **change)
            with self.assertRaisesRegex(ValueError, 'invalid_lateral_trial'):
                live_catalog(invalid, execution_profiles(invalid))

    def test_lateral_trial_requires_both_plan_and_flag(self):
        from contextlib import redirect_stderr
        from io import StringIO
        from tools.run_dual_view_policy import main
        path = Path(self.enterContext(tempfile.TemporaryDirectory()))/'plan.json'
        for body, flags in (({}, ['--lateral-only-trial']), ({'lateralOnlyTrial': True}, []),
                            ({'lateralOnlyTrial': True}, ['--lateral-only-trial', '--phase1-m3-pilot'])):
            path.write_text(json.dumps(body))
            with redirect_stderr(StringIO()) as err, self.assertRaises(SystemExit):
                main(['--plan', str(path), *flags])
            self.assertIn('lateral_trial_requires_explicit_mode_and_plan', err.getvalue())

    def test_left_edge_window_checks_clearance_and_direction(self):
        from learning.sequence_approach import left_edge_start
        f = dict(scene(sy=-44, nx=-6.2, gap=130), leftMargin=29, rightMargin=42,
                 sideTracking='paired_markers', distalDepth=[-24]*3)
        self.assertTrue(left_edge_start(f, 5.7))
        for change in (dict(nx=-5.7), dict(nx=-7.8), dict(nx=6.2), dict(sy=-34),
                       dict(leftMargin=11), dict(rightMargin=11), dict(gap=146),
                       dict(distalDepth=[-24,-18,-24]), dict(sideTracking='other')):
            with self.subTest(change=change):
                self.assertFalse(left_edge_start(dict(f, **change), 5.7))

    def test_left_review_wakes_from_guard_time_even_after_late_ack(self):
        label = 'base/left'
        f = dict(scene(sy=-44, nx=-6.2, gap=130), leftMargin=29, rightMargin=42,
                 sideTracking='paired_markers', distalDepth=[-24]*3)
        before = dict(pair(label, 99.95, 1), features=f)
        plan = dict(self.plan, jointTiming=NEAR_PROFILE)
        catalog = live_catalog(plan, execution_profiles(plan))
        catalog.left_edge_review = True
        catalog.brake_band = 5.7
        for case in ('valid', 'missing', 'unbound', 'expired', 'first_outside'):
            now = 100.
            sample = before
            control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
            step = _VisualStep(control, catalog, lambda: None, None, on_off_pose=None, on_active=None,
                               gripper_gate=None, side_stop=None, sync_dispatch=False, overlap_pose_with_capture=False,
                               refresh_expired_dispatch=False, terminal_pick=False, close_id=None)
            step.label, step.boundary = label, 99.
            req = dict(kind='pulse', commandId='id')
            first = dict(before, features=dict(f, nx=-7.8)) if case == 'first_outside' else before
            with patch.object(step, '_check_admission', return_value=(first, before)):
                if case == 'first_outside':
                    with self.assertRaisesRegex(ValueError, 'left_review_start_unverified'):
                        step.guard(None, req)
                    continue
                step.guard(None, req)
            now = ack = 100.12
            self.assertEqual(step.during(req, ack), 'continue')
            self.assertAlmostEqual(step.feedback_wakeup(), 100.5)
            self.assertAlmostEqual(step.feedback_deadline(), 100.64)
            if case != 'missing':
                sample = dict(pair(label, 100.29, 2), modelAction=label, lastUnsafeHold=0.,
                              motionDecision='continue', activeAcknowledgedAt=ack,
                              activeCommandId='bad' if case == 'unbound' else 'id')
            now = 100.65 if case == 'expired' else 100.5
            self.assertEqual(step.during(req, ack), 'planned_stop' if case == 'valid' else 'cancel')
            self.assertEqual(step.trace[-1]['reason'], dict(
                valid='lateral_stop_review', missing='lateral_observation_missing',
                unbound='unsafe_or_unbound_motion', expired='observation_expired_or_camera_stopped')[case])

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
                     objectWidth=36, objectHeight=51, distalDepth=[-49]*3)
        start = dict(after, nx=13.18, leftMargin=55, rightMargin=29)
        self.assertEqual(policy.decide(after)['action'], 'base/left')
        self.assertEqual(policy.decide(after, eligible=['base/right', 'wrist/down'])['action'], 'hold')
        for change in (dict(nx=-32), dict(ny=100), dict(gap=129), dict(leftMargin=6),
                       dict(distalDepth=[-49]), dict(distalDepth=[0]*3), dict(sy=-30),
                       dict(objectWidth=41), dict(sx=50)):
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

    def test_near_descent_limits_and_first_confirmed_motion(self):
        plan = dict(self.plan, jointTiming=NEAR_PROFILE)
        policy = load_policy(plan)
        menu = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(policy.timings, menu.timings)
        self.assertTrue(menu.timings['base/left']['visualBrake'])
        start = scene(sy=-70, nx=-4, ny=13.7)
        for label, ms in [('elbow/down', 590), ('wrist/down', 510)]:
            self.assertEqual(menu.timings[label]['nearReviewMs'], ms)
            bad = deepcopy(plan)
            bad['profiles'][label]['command']['pwm'] += 2
            with self.assertRaisesRegex(ValueError, 'joint_timing_descent'):
                load_policy(bad)
            ctx = dict(label=label, startFeatures=start)
            first = dict(start, sy=-65, ny=15.1)
            stop = policy.decide(first, active_action=ctx)
            self.assertEqual((stop['reason'], stop['motionDecision']), ('visual_brake', 'planned_stop'))
            for change in (dict(ny=14.), dict(sy=-69.), dict(sy=-66, sideBox=[760,636,60,180])):
                self.assertEqual(policy.decide(dict(first, **change), active_action=ctx)['action'], label)
            self.assertEqual(policy.decide(dict(first, sy=-74), active_action=ctx)['reason'],
                             'visual_motion_reversed')
            self.assertEqual(load_policy(self.plan).decide(first, active_action=ctx)['action'], label)

    def test_preemptive_profile_requires_full_menu_and_single_action(self):
        from learning.dual_view_policy import PoseRejected
        plan = dict(self.plan, jointTiming=PREEMPTIVE_PROFILE, maxActions=1)
        timing = load_policy(plan).timings['elbow/up']
        self.assertTrue(timing['preemptiveClearance'])
        self.assertEqual(timing['clearanceReviewMs'], 440)
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(set(catalog.eligible_at(215.)), set(self.times))
        for label in self.times:
            if label == 'elbow/up':
                catalog.request(label, 215., 'b'*32, catalog.command_id(label, 'c'*32))
            else:
                with self.assertRaisesRegex(PoseRejected, 'preemptive_clearance_requires_elbow_up'):
                    catalog.request(label, 215., 'b'*32, catalog.command_id(label, 'c'*32))
        for changes in (dict(maxActions=2), dict(maxActions=True), dict(phase1M3Pilot='early_review_v1'),
                        dict(profiles={k: v for k, v in plan['profiles'].items() if k != 'wrist/up'})):
            with self.assertRaisesRegex(ValueError, 'invalid_preemptive_clearance_profile'):
                load_policy(dict(plan, **changes))

    def test_preemptive_missing_reference_blocks_before_capture(self):
        from contextlib import redirect_stdout
        from io import StringIO
        from learning.instruction_guard import APPROACH
        from tools import run_dual_view_policy as runner
        helper = self.plan['responsePolicy']
        plan = dict(self.plan, jointTiming=PREEMPTIVE_PROFILE, maxActions=1, seconds=10,
                    helper=helper['artifact'], helperSha256=helper['sha256'], taskInstruction=APPROACH)
        path = Path(helper['artifact']).with_name('plan.json')
        path.write_text(json.dumps(plan))
        with patch.object(runner, 'capture_parent') as capture, redirect_stdout(StringIO()) as log:
            self.assertEqual(runner.main(['--plan', str(path), '--execute']), 1)
        capture.assert_not_called()
        result = json.loads(log.getvalue())
        self.assertEqual(result['commissioned'], [])
        self.assertEqual(result['executionBlocked']['elbow/up'], 'preemptive_reference_missing')
        with self.assertRaisesRegex(ValueError, 'unexpected_clearance_references'):
            load_policy(dict(self.plan, preemptiveReferences=[]))

    def test_preemptive_selection_uses_both_images_and_competing_directions(self):
        from tests.test_close_observation import images
        from learning.preemptive_clearance import stable_support
        policy = load_policy(dict(self.plan, jointTiming=PREEMPTIVE_PROFILE, maxActions=1))
        policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        for label, delta in [('elbow/up', [-4,-17,-1.84,-3.7,.15]), ('wrist/down', [6,30,0,12.48,0]),
                             ('wrist/up', [-5,-26,.36,-11,.27])]:
            policy.responses[label].update(delta=delta, progressChannels=[1,3])

        def pair_at(offset):
            side, near = images(offset=offset, rise=28)
            side.paste((180, 180, 180), (900, 622, 954, 650))
            side.paste((240, 20, 100), (900, 802, 954, 830))
            return side, near

        def frame(offset):
            return policy.predict(*pair_at(offset))

        weak = frame(-49)
        self.assertEqual((weak['action'], weak['reason']), ('hold', 'preemptive_reference_missing'))
        # 합성한 정착 전이로만 경로를 시험한다. 구형 시연의 -4/-17은 그대로 둔다.
        start = weak['features']
        def point(x, dy):
            p = deepcopy(start)
            p.update(sx=x, sy=p['sy']-dy, ny=p['ny']-dy/2, nearTop=p['nearTop']-dy/2)
            for k in ('edgeOverlapDepth', 'sideOverlapDepth', 'distalDepth'):
                p[k] = [v-dy for v in p[k]]
            p['sideProjectionProfile'].update(threeColumnDepthPx=p['sideOverlapDepth'],
                twoColumnDepthPx=p['edgeOverlapDepth'], supportedDepthPx=p['sideOverlapDepth'],
                widthPx=[27-x]*3)
            return p

        policy.clearance_angles = [215., 215.]
        trial = ([start]*2, [point(6, 12)]*4, [point(11, 0)]*2)
        costly = (trial[0], trial[1], [point(20, 0)]*2)
        policy.clearance_trials = [trial, costly]
        self.assertEqual(frame(-49)['reason'], 'preemptive_gain_unverified')
        policy.clearance_trials = [trial]
        vote = frame(-49)
        self.assertEqual((vote['action'], vote['reason']), ('elbow/up', 'clear_before_descent'))
        self.assertEqual(vote['descentSideRoomPx'], -14)
        self.assertAlmostEqual(vote['clearanceEstimate']['netGainPx'], 11.)
        f = vote['features']
        self.assertEqual(f['sideProjectionProfile']['widthPx'], [5]*3)
        self.assertTrue(stable_support(f, f))
        self.assertFalse(stable_support(f, frame(-45)['features']))
        for offset in (-53, -52, -34):
            self.assertEqual(frame(offset)['action'], 'hold')
        for label in ('elbow/up', 'wrist/up', 'wrist/down'):
            self.assertEqual(policy.decide(f, eligible=set(policy.labels)-{label})['action'], 'hold')
        ctx = dict(label='elbow/up', startFeatures=f)
        side, near = pair_at(-49)
        side.paste((30,)*3, (950,708,970,713))
        self.assertEqual(policy.predict(side, near, active_action=ctx)['reason'], 'preemptive_motion_unverified')
        side, near = pair_at(-49)
        near.paste((180,)*3, (140,106,180,116))
        self.assertEqual(policy.predict(side, near)['action'], 'hold')
        self.assertNotIn('motionDecision', policy.predict(side, near, active_action=ctx))
        self.assertFalse(stable_support(f, dict(f, preemptiveBracket=[4, 15])))
        spread = dict(f, distalDepth=[56,58,59])
        self.assertEqual(policy.decide(spread)['action'], 'hold')
        self.assertFalse(stable_support(f, spread))
        for changes in (dict(sideTracking='single_marker_wrist_contour'), dict(sideOverlapDepth=None),
                        dict(bothVisible=False), dict(contourDistances=[4, 5]), dict(distalDepth=None)):
            lost = dict(f, **changes)
            self.assertEqual(policy.decide(lost)['action'], 'hold')
            self.assertNotIn('motionDecision', policy.decide(lost, active_action=ctx))
        for delta in ([-7,-17,0,-4,0], [-12,-26,0,-4,0], [5,-26,0,-4,0]):
            policy.responses['wrist/up']['delta'] = delta
            self.assertEqual(policy.decide(f)['action'], 'hold')

    def test_near_descent_needs_room_and_full_optical_goal(self):
        policy = load_policy(dict(self.plan, jointTiming=NEAR_PROFILE))
        f = dict(scene(sx=30, sy=10, nx=-2.6, ny=34.5, gap=133), objectHeight=69,
                 distalDepth=[36]*3, leftMargin=33, rightMargin=39)
        active = dict(label='elbow/down', startFeatures=f)
        self.assertEqual(policy.decide(f)['action'], 'hold')
        policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        rejected = policy.decide(f)
        self.assertEqual((rejected['action'], rejected['rejectedLabel'], rejected['reason']),
                         ('hold', 'elbow/down', 'descent_side_room_unverified'))
        safe = dict(f, sx=5)
        self.assertEqual(policy.decide(safe)['action'], 'elbow/down')
        self.assertEqual(policy.decide(safe)['residualPx'][1], 34)
        for depth in (None, [], [36], [42,36,36], [48]*3, [36,float('nan'),36]):
            invalid = dict(f, distalDepth=depth)
            self.assertEqual(policy.decide(invalid)['action'], 'hold')
            vote = policy.decide(invalid, active_action=active)
            self.assertEqual(vote['reason'], 'approach_depth_unverified')
            self.assertNotIn('motionDecision', vote)
            vote.update(pair('hold', 100.1, 1), activeCommandId='id', decidedAt=100.2)
            effective_vote(vote, {}, .69, .69, stops={}, sequence_v2=True)
            self.assertEqual(vote['unsafeMotionCommandId'], 'id')
        for change in (dict(sx=36), dict(ny=45), dict(rightMargin=11)):
            altered = dict(f, **change)
            self.assertEqual(policy.decide(altered, eligible=['elbow/down','wrist/down'])['action'], 'hold')
            self.assertEqual(policy.decide(altered, active_action=active)['motionDecision'], 'planned_stop')
        almost = dict(f, sx=32, sy=36, ny=40, distalDepth=[62]*3)
        self.assertEqual(policy.decide(almost)['reason'], 'descent_side_room_unverified')
        goal = dict(almost, sy=50, distalDepth=[76]*3)
        self.assertEqual(policy.decide(goal)['reason'], 'preclose_ready')
        self.assertEqual(policy.decide(goal, active_action=active)['reason'], 'visual_preclose')
        edge = dict(safe, sy=0, distalDepth=[26]*3)
        for label in ('wrist/down', 'elbow/down'):
            ctx = dict(label=label, startFeatures=edge)
            for depth, reason in ((None, 'approach_depth_unverified'), ([25]*3, 'visual_continue')):
                self.assertEqual(policy.decide(dict(edge, sy=-1, distalDepth=depth),
                                               active_action=ctx)['reason'], reason)

    def test_rightward_descent_preserves_room_at_selection_and_in_motion(self):
        policy = load_policy(dict(self.plan, jointTiming=NEAR_PROFILE))
        policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        start = dict(scene(sx=5, sy=10, nx=-2.6, ny=34.5, gap=133), objectHeight=69,
                     distalDepth=[36]*3, leftMargin=33, rightMargin=39)
        for label, limit in [('elbow/down', 7), ('wrist/down', 11)]:
            with self.subTest(label=label):
                policy.responses[label].update(delta=[8,31,2.84,8.11,-.17], progressChannels=[1,3])
                clear = dict(start, sx=limit-.5)
                tight = dict(start, sx=limit)
                self.assertEqual(policy.decide(clear, eligible=[label])['action'], label)
                self.assertEqual(policy.decide(tight, eligible=[label])['descentSideRoomPx'], 0)
                self.assertIsNone(candidate_exclusion(policy, [start, clear], [label], label))
                self.assertEqual(candidate_exclusion(policy, [tight, clear], [label], label),
                                 'descent_side_room_unverified')
                ctx = dict(label=label, startFeatures=clear)
                self.assertEqual(policy.decide(clear, active_action=ctx)['motionDecision'], 'continue')
                brake = policy.decide(tight, active_action=ctx)
                self.assertEqual((brake['reason'], brake['motionDecision']), ('visual_brake', 'planned_stop'))
                self.assertGreater(policy.descent_side_room(dict(start, sx=-37.5), label), 0)
                policy.responses[label].update(delta=[31,31,2.84,8.11,-.17])
                self.assertEqual(policy.descent_side_room(start, label), 25-34-2)

    def test_near_start_keeps_braking_across_depth_boundary_jitter(self):
        policy = load_policy(dict(self.plan, jointTiming=NEAR_PROFILE))
        for label, sx in [('elbow/down', 6), ('wrist/down', 10)]:
            start = dict(scene(sx=sx, sy=-35, nx=0, ny=12, gap=133), objectHeight=60, distalDepth=[-10]*3)
            self.assertEqual(policy.decide(start, eligible=[label])['action'], label)
            for sy in (-35, -35.5, -37):
                tight = dict(start, sx=sx+1, sy=sy)
                self.assertEqual(policy.decide(tight, eligible=[label])['reason'], 'descent_side_room_unverified')
                vote = policy.decide(tight, active_action=dict(label=label, startFeatures=start))
                self.assertEqual((vote['reason'], vote['motionDecision']), ('visual_brake', 'planned_stop'))

    def test_near_tip_above_top_cannot_hide_bad_depth(self):
        plan = dict(self.plan, jointTiming=NEAR_PROFILE)
        policy = load_policy(plan)
        step = SimpleNamespace(catalog=live_catalog(plan, execution_profiles(plan)))
        f = dict(scene(sx=-9, sy=-2, nx=3.4, ny=11), objectHeight=86, distalDepth=[35,35,36])
        for invalid in (f, dict(f, sy=-35, distalDepth=None), dict(f, sy=-36, distalDepth=[0]*3)):
            self.assertEqual(policy.decide(invalid)['reason'], 'approach_depth_unverified')
            self.assertFalse(_VisualStep._stable_pair(step, dict(features=invalid), dict(features=invalid)))
            for label in ('wrist/down', 'elbow/down'):
                ctx = dict(label=label, startFeatures=dict(f, sy=-36, distalDepth=None))
                vote = policy.decide(invalid, active_action=ctx)
                self.assertEqual(vote['reason'], 'approach_depth_unverified')
                self.assertNotIn('motionDecision', vote)
        above = dict(f, sy=-36, distalDepth=None)
        self.assertEqual(policy.decide(above)['action'], 'elbow/down')
        visible = dict(f, sy=-5, distalDepth=[21,22,22])
        self.assertEqual(policy.decide(visible)['action'], 'wrist/down')
        self.assertTrue(_VisualStep._stable_pair(step, dict(features=visible), dict(features=visible)))
        self.assertFalse(_VisualStep._stable_pair(step, dict(features=visible),
                         dict(features=dict(visible, distalDepth=[25]*3))))

    def test_near_depth_must_settle_even_if_tip_coordinates_match(self):
        plan = dict(self.plan, jointTiming=NEAR_PROFILE)
        step = SimpleNamespace(catalog=live_catalog(plan, execution_profiles(plan)))
        def vote(depth):
            return dict(features=dict(scene(sy=36), distalDepth=depth))
        for depth in ([66]*3, None, [45, 47, 48]):
            self.assertFalse(_VisualStep._stable_pair(step, vote([45]*3), vote(depth)))
        self.assertTrue(_VisualStep._stable_pair(step, vote([45]*3), vote([47]*3)))
        step.catalog = live_catalog(self.plan, execution_profiles(self.plan))
        self.assertTrue(_VisualStep._stable_pair(step, vote([45]*3), vote([66]*3)))

    def test_side_profile_uses_direction_ratios_and_preserves_holds(self):
        plan = dict(self.plan, jointTiming=SIDE_PROFILE)
        policy = load_policy(plan)
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(policy.timings, catalog.timings)
        self.assertEqual(catalog.timings['elbow/up']['clearanceReviewMs'], 440)
        self.assertEqual(policy.center_band, catalog.brake_band)
        invalid = deepcopy(plan)
        del invalid['profiles']['elbow/up']
        with self.assertRaisesRegex(ValueError, 'clearance_profile'):
            load_policy(invalid)
        policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        start = dict(scene(sx=47, sy=34, nx=-3, ny=41.5, gap=133), objectHeight=77, distalDepth=[63]*3)
        self.assertEqual(policy.decide(start)['reason'], 'side_direction_unverified')
        policy.responses['elbow/up'].update(delta=[-4,-17,-1.84,-3.72,.15], progressChannels=[1,3])
        for scale in (.1, 1., 10.):
            policy.responses['wrist/down']['delta'] = [scale*x for x in (6,30,-.03,12.48,-.08)]
            self.assertEqual(policy.decide(start)['action'], 'elbow/up')
            self.assertEqual(policy.decide(dict(start, sx=32, sy=13, distalDepth=[40]*3))['action'], 'elbow/up')
            above = dict(start, sx=10, sy=-41, ny=17, distalDepth=[-14]*3)
            self.assertEqual(policy.decide(above)['reason'], 'wrist_reentry')
            self.assertEqual(policy.decide(dict(above, sx=20))['action'], 'hold')
            for depth in (None, [0]*3, [-14,-14,-1]):
                lost = dict(above, sx=20, distalDepth=depth)
                rejected = policy.decide(lost)
                self.assertEqual(rejected['reason'], 'approach_depth_unverified')
                self.assertFalse(_VisualStep._stable_pair(SimpleNamespace(catalog=catalog), rejected, rejected))
                ctx = dict(label='wrist/down', startFeatures=above)
                self.assertNotIn('motionDecision', policy.decide(lost, active_action=ctx))
            for y in (-4, 1):
                narrow = dict(start, sx=21, sy=y, ny=30, distalDepth=[y+27]*3)
                self.assertEqual(policy.decide(narrow)['reason'], 'descent_side_room_unverified')
                ready = dict(narrow, sx=10)
                self.assertEqual(policy.decide(ready)['action'], 'wrist/down')
                for change in (dict(ny=44), dict(leftMargin=11), dict(distalDepth=None)):
                    self.assertEqual(policy.decide(dict(ready, **change))['action'], 'hold')
                self.assertEqual(policy.decide(ready, eligible=['elbow/down'])['action'], 'hold')
                ctx = dict(label='wrist/down', startFeatures=ready)
                self.assertEqual(policy.decide(ready, active_action=ctx)['motionDecision'], 'continue')
                for change in (dict(ny=44), dict(leftMargin=11), dict(gap=146), dict(sx=26)):
                    vote = policy.decide(dict(ready, **change), active_action=ctx)
                    self.assertEqual(vote['motionDecision'], 'planned_stop')
                self.assertNotIn('motionDecision', policy.decide(dict(ready, distalDepth=None),
                                                                 active_action=ctx))
        self.assertEqual(policy.decide(start, eligible=['wrist/up'])['action'], 'hold')
        active = dict(label='elbow/up', startFeatures=start)
        self.assertEqual(policy.decide(start, active_action=active)['motionDecision'], 'continue')
        for change in (dict(sx=50), dict(sideBox=[763,640,60,180]), dict(ny=45), dict(distalDepth=None), dict(nx=10)):
            self.assertNotIn('motionDecision', policy.decide(dict(start, **change), active_action=active))
        self.assertEqual(policy.decide(dict(start, nx=9))['reason'], 'clear_before_centering')
        policy.responses['wrist/down']['delta'][0] = 120
        self.assertEqual(policy.decide(start)['reason'], 'side_direction_unverified')

    def test_wrist_clearance_requires_both_views_and_excludes_elbow(self):
        from learning.joint_timing import WRIST_PROFILE
        profiles = {k:v for k,v in self.plan['profiles'].items() if not k.startswith('elbow/')}
        plan = dict(self.plan, jointTiming=WRIST_PROFILE, profiles=profiles)
        policy = load_policy(plan)
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(catalog.timings, policy.timings)
        self.assertEqual(catalog.timings['wrist/up']['clearanceReviewMs'], 680)
        self.assertEqual(catalog.timings['wrist/down']['nearReviewMs'], 510)
        self.assertEqual(set(catalog.profiles), {'wrist/up','wrist/down','base/left','base/right'})
        with self.assertRaisesRegex(ValueError, 'wrist_profile'):
            load_policy(dict(self.plan, jointTiming=WRIST_PROFILE))
        changed = deepcopy(plan)
        changed['profiles']['wrist/up']['command']['pwm'] = 204
        with self.assertRaisesRegex(ValueError, 'wrist_profile'):
            load_policy(changed)
        policy.center_band = 5.71
        policy.goals.append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        start = dict(scene(sx=39,sy=22,nx=-5.5,ny=38,gap=133), objectHeight=75, distalDepth=[49]*3)
        self.assertEqual(policy.decide(start)['reason'], 'side_direction_unverified')
        policy.responses['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
        policy.responses['wrist/down']['delta'] = [6,30,-.03,12.48,-.08]
        self.assertAlmostEqual(policy.decide(start)['sideRoomPx'], -8.2)
        self.assertEqual(policy.decide(start)['action'], 'wrist/up')
        self.assertEqual(policy.decide(dict(start,nx=-6))['action'], 'wrist/up')
        self.assertEqual(policy.decide(start, eligible=['wrist/down','base/left'])['action'], 'hold')
        active = dict(label='wrist/up', startFeatures=start)
        self.assertEqual(policy.decide(start,active_action=active)['motionDecision'], 'continue')
        raised = dict(start,sx=35,sy=15,ny=34,distalDepth=[42]*3)
        self.assertEqual(policy.decide(raised,active_action=active)['motionDecision'], 'planned_stop')
        for change in (dict(leftMargin=10),dict(distalDepth=None),dict(gap=149),dict(objectHeight=48)):
            self.assertEqual(policy.decide(dict(start,**change))['action'], 'hold')
            self.assertNotIn('motionDecision', policy.decide(dict(raised,**change),active_action=active))
        for change in (dict(ny=42),dict(sx=43),dict(sy=26,distalDepth=[53]*3)):
            self.assertEqual(policy.decide(dict(raised,**change),active_action=active)['reason'],
                             'visual_motion_reversed')
        clear = dict(start, sx=8, sy=-38, nx=-7, ny=12, distalDepth=[-11]*3)
        self.assertEqual(policy.decide(clear)['action'], 'base/left')
        self.assertEqual(policy.decide(dict(clear,distalDepth=None))['action'], 'hold')
        self.assertEqual(policy.decide(dict(clear,nx=-3))['action'], 'wrist/down')

    def shoulder_plan(self):
        plan = deepcopy(self.plan)
        plan['jointTiming'] = SHOULDER_PROFILE
        plan['profiles'] = {k: plan['profiles'][k] for k in ('wrist/up','base/left','base/right')}
        plan['profiles']['shoulder/down'] = dict(motorDefaultSpeed=204, command=dict(
            kind='shoulder', motor=4, pwm=0, percent=75, targetDegrees=218.5, durationMs=1500))
        path = Path(plan['responsePolicy']['artifact'])
        model = json.loads(path.read_text())
        model['centeringBandPx'] = 5.71
        model['closeGoals'].append(dict(profile='observed_deep', point=[.53,.28,-.02,.30], source='demo'))
        model['responses']['shoulder/down'].update(profile('shoulder/down', 204, 650),
                                                  delta=[-2,12,0,.92,-.5], progressChannels=[1])
        model['responses']['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
        model['responses']['wrist/down']['delta'] = [6,30,-.03,12.48,-.08]
        path.write_text(json.dumps(model))
        plan['responsePolicy']['sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        return plan

    def test_shoulder_correction_requires_bounded_target_and_current_angle(self):
        plan = self.shoulder_plan()
        menu = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(menu.timings, load_policy(plan).timings)
        self.assertNotIn('wrist/down', menu.profiles)
        for angle in (218.4, 218.95, 219.51, 229.):
            self.assertNotIn('shoulder/down', menu.eligible_at(angle))
        self.assertIn('shoulder/down', menu.eligible_at(219.19))
        cid = menu.command_id('shoulder/down', 'c'*32)
        request = menu.request('shoulder/down', 219.19, 'a'*32, cid)
        shoulder = dict(motorDefaultSpeed=204, angleDeg=219.19)
        current = dict(angleDeg=219.28)
        evidence = dict(schemaVersion='motionbrain.m4_preflight.v1', verified=True, request=request,
                        collectionStatusReceipt=dict(status=200, json=dict(shoulderAngle=current)),
                        fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=shoulder)))
        menu.validate_preflight_output(request, evidence)
        current['angleDeg'] = 218.95
        with self.assertRaisesRegex(ValueError,'insufficient_shoulder_motion'):
            menu.validate_preflight_output(request, evidence)
        current['angleDeg'] = 219.28
        shoulder['angleDeg'] = 219.51
        with self.assertRaisesRegex(ValueError,'shoulder_reentry_outside_start_range'):
            menu.validate_preflight_output(request, evidence)
        for change in (dict(percent=76), dict(durationMs=1400), dict(targetDegrees=213.)):
            altered = deepcopy(plan)
            altered['profiles']['shoulder/down']['command'].update(change)
            with self.assertRaisesRegex(ValueError,'shoulder_reentry'):
                load_policy(altered)
        plan['profiles']['wrist/down'] = self.plan['profiles']['wrist/down']
        with self.assertRaises(ValueError):
            load_policy(plan)

    def depth_plan(self):
        plan = self.shoulder_plan()
        profile = plan['profiles']['shoulder/down']
        profile['command']['targetDegrees'] = 217.5
        return dict(plan, profiles={'shoulder/down': profile}, jointTiming=DEPTH_PROFILE, maxActions=1)

    def centered_plan(self):
        plan = self.shoulder_plan()
        profiles = {k: plan['profiles'][k] for k in ('wrist/up', 'shoulder/down')}
        profiles['shoulder/down']['command']['targetDegrees'] = 216.875
        profiles['shoulder/down']['nextTargetDegrees'] = 216.125
        return dict(plan, profiles=profiles, jointTiming=CENTER_PROFILE, maxActions=3)

    def test_centered_targets_require_matching_pose_at_both_reads(self):
        plan = self.centered_plan()
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(catalog.timings, load_policy(plan).timings)
        label = 'shoulder/down'
        for angle in (216.3, 217.25, 217.95, 218.32):
            self.assertNotIn(label, catalog.eligible_at(angle))
        for angle, target in [(217.70, 216.875), (216.99, 216.125)]:
            request = catalog.request(label, angle, 'a'*32, catalog.command_id(label, 'c'*32))
            self.assertEqual(request['targetDegrees'], target)
            old = dict(angleDeg=angle, motorDefaultSpeed=204)
            new = dict(angleDeg=angle)
            evidence = dict(schemaVersion='motionbrain.m4_preflight.v1', verified=True, request=request,
                            fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=old)),
                            collectionStatusReceipt=dict(status=200, json=dict(shoulderAngle=new)))
            catalog.validate_preflight_output(request, evidence)
            new['angleDeg'] = 217.7 if angle < 217 else 216.99
            with self.assertRaisesRegex(ValueError, 'shoulder_target_changed'):
                catalog.validate_preflight_output(request, evidence)
            for change in (dict(percent=76), dict(targetDegrees=216.25)):
                with self.assertRaises(ValueError):
                    catalog.validate(dict(request, **change))
        for change in (dict(maxActions=4), dict(profiles=self.plan['profiles'])):
            with self.assertRaises(ValueError):
                load_policy(dict(plan, **change))
        plan['profiles'][label]['nextTargetDegrees'] = 216
        with self.assertRaises(ValueError):
            load_policy(plan)

    def test_centered_audit_reconstructs_two_targets_in_order_and_at_every_read(self):
        from learning.close_transition_evidence import _centered_commands
        plan = dict(self.centered_plan(), controllerBootId="b"*32)
        catalog = live_catalog(plan, execution_profiles(plan))

        def step(label, angle, nonce):
            return dict(actionLabel=label, commandId=catalog.command_id(label, nonce*32),
                        startPoseChecks=[dict(shoulderDeg=angle), dict(shoulderDeg=angle+.01)])

        wrist = step('wrist/up', 217.70, 'c')
        first = step('shoulder/down', 217.70, 'a')
        second = step('shoulder/down', 216.99, 'b')
        for prefix in ([], [wrist]):
            result = _centered_commands(plan, prefix+[first, second])
            self.assertEqual([c['targetDegrees'] for c in result[-2:]], [216.875, 216.125])
        for steps in ([second], [first, first], [first, wrist], [first, second, second],
                      [step('wrist/up', 216.99, 'd')], [dict(first, startPoseChecks=[])],
                      [step('shoulder/down', 217.4, 'e'), step('shoulder/down', 217., 'f')],
                      [first, dict(second, startPoseChecks=first['startPoseChecks'][:1]+second['startPoseChecks'][1:])]):
            with self.assertRaises(ValueError):
                _centered_commands(plan, steps)

    def test_centered_step_restores_margin_without_a_lateral_sweep(self):
        policy = load_policy(self.centered_plan())
        f = dict(scene(sx=22.5, sy=19, nx=-5.67, ny=23, gap=133), objectHeight=68, distalDepth=[39]*3)
        self.assertEqual(policy.decide(f)['action'], 'wrist/up')
        self.assertEqual(policy.decide(f, eligible=['shoulder/down'])['action'], 'hold')
        for change in (dict(nx=5.67), dict(nx=-9), dict(sx=28), dict(distalDepth=None)):
            self.assertEqual(policy.decide(dict(f, **change))['action'], 'hold')
        ready = dict(f, nx=-4.9)
        self.assertEqual(policy.decide(ready)['action'], 'shoulder/down')
        active = dict(label='shoulder/down', startFeatures=ready)
        self.assertEqual(policy.decide(ready, active_action=active)['motionDecision'], 'continue')
        self.assertEqual(policy.decide(f, active_action=active)['motionDecision'], 'planned_stop')
        self.assertNotIn('motionDecision', policy.decide(dict(f, nx=-6), active_action=active))

    def test_depth_step_only_accepts_one_new_bounded_descent(self):
        plan = self.depth_plan()
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(catalog.timings, load_policy(plan).timings)
        self.assertEqual(set(catalog.eligible_at(218.32)), {'shoulder/down'})
        self.assertEqual(catalog.timings['shoulder/down']['quietReviewMs'], 500)
        f = dict(scene(sx=24.5, sy=24, nx=-5, ny=24, gap=133), objectHeight=63, distalDepth=[42]*3)
        pair1 = dict(action='hold', reason='outside_demonstrated_visual_extent', features=f)
        pair2 = dict(action='hold', reason='side_path_unavailable', features=dict(f, sy=23))
        step = SimpleNamespace(catalog=catalog)
        self.assertFalse(_VisualStep._stable_pair(step, pair1, pair2))
        self.assertTrue(_VisualStep._stable_pair(step, pair2, pair2))
        for angle in (217.49, 217.98, 218.51, 219.19):
            self.assertNotIn('shoulder/down', catalog.eligible_at(angle))
        for change in (dict(maxActions=2), dict(profiles=dict(plan['profiles'], **self.plan['profiles']))):
            with self.assertRaisesRegex(ValueError, 'single_shoulder'):
                load_policy(dict(plan, **change))
        plan['profiles']['shoulder/down']['command']['targetDegrees'] = 218.5
        with self.assertRaisesRegex(ValueError, 'shoulder_reentry'):
            load_policy(plan)

    def test_depth_step_reserves_width_before_and_during_motion(self):
        policy = load_policy(self.depth_plan())
        f = dict(scene(sx=21.5, sy=10, nx=-5.19, ny=23.65, gap=133),
                 objectHeight=63, distalDepth=[30,31,31])
        result = policy.decide(f)
        self.assertEqual(result['action'], 'shoulder/down')
        self.assertAlmostEqual(result['sideRoomPx'], 13.5-40*3/11)
        self.assertEqual(policy.decide(f, eligible=[])['action'], 'hold')
        for change in (dict(nx=-6), dict(sx=22.5), dict(sy=-1), dict(leftMargin=11),
                       dict(distalDepth=[27,31,31]), dict(distalDepth=None)):
            self.assertEqual(policy.decide(dict(f, **change))['action'], 'hold')
        active = dict(label='shoulder/down', startFeatures=f)
        self.assertEqual(policy.decide(f, active_action=active)['motionDecision'], 'continue')
        for change in (dict(sx=22.5), dict(sy=14, distalDepth=[35]*3)):
            vote = policy.decide(dict(f, **change), active_action=active)
            self.assertEqual(vote['motionDecision'], 'planned_stop')
        for change in (dict(nx=-7), dict(distalDepth=None), dict(sy=6)):
            self.assertNotIn('motionDecision', policy.decide(dict(f, **change), active_action=active))
        edge = dict(active, startFeatures=dict(f, sy=1))
        self.assertEqual(policy.decide(dict(f, sy=-.5), active_action=edge)['motionDecision'], 'planned_stop')
        self.assertEqual(policy.decide(dict(f, sy=-2), active_action=edge)['reason'], 'visual_motion_reversed')

    def shoulder_review(self, profile_name=SHOULDER_ONSET_PROFILE, *, submit_ms=65):
        plan = dict(self.shoulder_plan(), jointTiming=profile_name)
        catalog = live_catalog(plan, execution_profiles(plan))
        self.assertEqual(catalog.timings, load_policy(plan).timings)
        label = 'shoulder/down'
        start = dict(scene(sx=18, sy=-4.5, nx=-4.6, ny=24, gap=133), objectHeight=59, distalDepth=[19]*3)
        before = dict(pair(label, 99.75, 1), reason='shoulder_reentry', features=start)
        def active(t, i):
            return dict(pair(label, t, i), modelAction=label, features=dict(start, sy=-5),
                        reason='visual_continue', motionDecision='continue', activeCommandId='id',
                        activeAcknowledgedAt=100., lastUnsafeHold=0.)
        sample = dict(active(100.14, 3), previousPair=active(100.002, 2), decidedAt=100.348)
        clock = SimpleNamespace(now=100.-submit_ms/1000)
        control = VisualControl(lambda: sample, .69, .69, clock=lambda: clock.now)
        step = _VisualStep(control, catalog, lambda: None, None, on_off_pose=None, on_active=None,
                           gripper_gate=None, side_stop=None, sync_dispatch=False, overlap_pose_with_capture=False,
                           refresh_expired_dispatch=False, terminal_pick=False, close_id=None)
        step.label, step.boundary = label, 99.
        request = dict(kind='shoulder', commandId='id')
        with patch.object(step, '_check_admission', return_value=(before, before)):
            step.guard(None, request)
        def review(ms):
            clock.now = 100. + ms/1000
            return step.during(request, 100.)
        return sample, step, review

    def test_m3_early_review_wakes_before_visual_expiry_and_requires_post_ack_pair(self):
        label = 'elbow/down'
        before = dict(pair(label, 99.95, 1), features=scene(sy=-79))
        clock = SimpleNamespace(now=100.)
        control = VisualControl(lambda: before, .69, .69, clock=lambda: clock.now)
        plan = dict(self.plan, jointTiming=NEAR_PROFILE)
        catalog = live_catalog(plan, execution_profiles(plan))
        for early in (False, True):
            catalog.early_m3_review = early
            step = _VisualStep(control, catalog, lambda: None, None, on_off_pose=None, on_active=None,
                               gripper_gate=None, side_stop=None, sync_dispatch=False, overlap_pose_with_capture=False,
                               refresh_expired_dispatch=False, terminal_pick=False, close_id=None)
            step.label, step.boundary = label, 99.
            req = dict(kind='pulse', commandId='id')
            clock.now = 100.
            with patch.object(step, '_check_admission', return_value=(before, before)):
                step.guard(None, req)
            self.assertEqual(step.during(req, 100.), 'continue')
            self.assertAlmostEqual(step.feedback_deadline(), 100.64)
            self.assertAlmostEqual(step.feedback_wakeup(), 100.59 if early else 100.64)
            clock.now = 100.59
            self.assertEqual(step.during(req, 100.), 'cancel' if early else 'continue')
            if early:
                self.assertEqual(step.trace[-1]['reason'], 'near_descent_observation_missing')

    def test_fixed_review_wakes_before_the_next_poll_without_extending_the_image(self):
        plan = dict(self.plan, jointTiming=SIDE_PROFILE)
        catalog = live_catalog(plan, execution_profiles(plan))
        for label, ms in (('elbow/up', 440), ('wrist/down', 510)):
            before = dict(pair(label, 99.95, 1), features=scene(sy=0), reason='clear_before_descent'
                          if label == 'elbow/up' else 'wrist_reentry')
            now = 100.
            control = VisualControl(lambda: before, .69, .69, clock=lambda: now)
            step = _VisualStep(control, catalog, None, None, None, None, None, None,
                               False, False, False, False, None)
            step.label, step.boundary = label, 99.
            req = dict(kind='pulse', commandId='id')
            with patch.object(step, '_check_admission', return_value=(before, before)):
                step.guard(None, req)
            self.assertEqual(step.during(req, 100.), 'continue')
            self.assertAlmostEqual(step.feedback_deadline(), 100.64)
            now = 100. + ms/1000
            self.assertAlmostEqual(step.feedback_wakeup(), now)
            self.assertEqual(step.during(req, 100.), 'cancel')

    def test_shoulder_review_reserves_stop_time_and_keeps_visual_deadline(self):
        _, step, old = self.shoulder_review(SHOULDER_PROFILE)
        self.assertEqual(old(350), 'continue')
        self.assertAlmostEqual(step.feedback_wakeup(), 100.4)
        self.assertEqual(old(409), 'planned_stop')
        for delay, stop in ((20, 500), (65, 485), (120, 430)):
            with self.subTest(delay=delay):
                sample, step, review = self.shoulder_review(submit_ms=delay)
                self.assertEqual(review(409), 'continue')
                self.assertEqual(step.trace[-1]['reason'], 'shoulder_onset_review')
                self.assertAlmostEqual(step.feedback_wakeup(), 100. + stop/1000)
                self.assertAlmostEqual(step.feedback_deadline(), 100.14+.69)
                self.assertEqual(review(stop+1), 'planned_stop')
                self.assertEqual(step.trace[-1]['reason'], 'near_descent_review')
        _, _, delayed = self.shoulder_review(submit_ms=160)
        self.assertEqual(delayed(409), 'planned_stop')

    def test_shoulder_late_second_pair_cannot_reopen_review(self):
        sample, step, review = self.shoulder_review()
        second = deepcopy(sample)
        sample.update(sample.pop('previousPair'))
        self.assertEqual(review(395), 'continue')
        self.assertAlmostEqual(step.feedback_wakeup(), 100.4)
        second['extClock']['availableAt'] = 100.404
        sample.update(second, decidedAt=100.405)
        self.assertEqual(review(415), 'planned_stop')
        _, step, review = self.shoulder_review(submit_ms=170)
        self.assertEqual(review(350), 'continue')
        self.assertAlmostEqual(step.feedback_wakeup(), 100.38)
        self.assertEqual(review(381), 'planned_stop')

    def test_shoulder_extra_review_requires_two_distinct_still_pairs(self):
        for change in (lambda s: s.pop('previousPair'),
                       lambda s: s['previousPair'].update(activeCommandId='other'),
                       lambda s: s['previousPair'].update(activeAcknowledgedAt=99.),
                       lambda s: s['previousPair'].update(motionDecision='cancel'),
                       lambda s: s['previousPair'].update(modelAction='hold'),
                       lambda s: s['previousPair'].update(lastUnsafeHold=100.01),
                       lambda s: s['previousPair'].update(frameId='side-1'),
                       lambda s: s['previousPair'].update(nearFrameId='near-1'),
                       lambda s: s['previousPair'].update(nearFrameId=s['nearFrameId']),
                       lambda s: s['previousPair'].update(reason='visual_brake'),
                       lambda s: s['previousPair']['extClock'].update(sourceEarliest=99.99),
                       lambda s: s['previousPair']['extClock'].update(sourceLatest=100.14, availableAt=100.15),
                       lambda s: s['previousPair']['features'].update(sx=15),
                       lambda s: s['features'].update(distalDepth=[22]*3),
                       lambda s: s['features'].update(objectWidth=49)):
            with self.subTest(change=change):
                sample, _, review = self.shoulder_review()
                change(sample)
                self.assertEqual(review(409), 'planned_stop')

    def test_same_pair_cannot_rewrite_stillness_at_review(self):
        for previous in (False, True):
            sample, _, review = self.shoulder_review()
            f = (sample['previousPair'] if previous else sample)['features']
            f['sx'] = 14
            self.assertEqual(review(350), 'continue')
            f['sx'] = 18
            self.assertEqual(review(409), 'cancel')

    def test_shoulder_review_cannot_replace_a_previously_read_vote_with_its_summary(self):
        sample, _, review = self.shoulder_review()
        second = deepcopy(sample)
        sample.clear()
        sample.update(second['previousPair'], decidedAt=100.10)
        sample['features'] = dict(sample['features'], sx=14.)
        self.assertEqual(review(130), 'continue')
        sample.clear()
        sample.update(second)
        self.assertEqual(review(409), 'cancel')
        for key, value in (('lastUnsafeHold', 100.01), ('supervisedMotor', 4), ('modelDecision', 'cancel')):
            sample, _, review = self.shoulder_review()
            first = sample['previousPair']
            saved = first.copy()
            first[key] = value
            self.assertEqual(review(350), 'continue')
            first.clear()
            first.update(saved)
            self.assertEqual(review(409), 'cancel')

    def test_shoulder_review_cannot_skip_back_across_a_moving_pair(self):
        for subsequent in (False, True):
            sample, _, review = self.shoulder_review()
            third = deepcopy(sample)
            sample['features']['sx'] = 14.
            third.update(pair('shoulder/down', 100.36, 5), decidedAt=100.39)
            if subsequent:
                third['previousPair'].update(pair('shoulder/down', 100.351, 4))
            self.assertEqual(review(350), 'continue')
            sample.clear()
            sample.update(third)
            self.assertEqual(review(409), 'continue' if subsequent else 'cancel')

    def test_shoulder_extra_review_never_masks_brake_or_cancel(self):
        for change in (dict(fault=True), dict(lastUnsafeHold=100.1), dict(activeCommandId='other'),
                       dict(lastDissent={'shoulder/down':100.1}), dict(motionDecision='cancel'),
                       dict(action='hold', modelAction='hold', motionDecision='planned_stop', reason='visual_brake')):
            with self.subTest(change=change):
                sample, _, review = self.shoulder_review()
                self.assertEqual(review(409), 'continue')
                sample.update(pair('shoulder/down', 100.41, 4), decidedAt=100.42)
                sample.update(change)
                self.assertEqual(review(430), 'planned_stop' if 'reason' in change else 'cancel')

    def test_shoulder_correction_uses_direction_and_brakes_on_real_drift(self):
        plan = self.shoulder_plan()
        p = load_policy(plan)
        labels = list(plan['profiles'])
        start = dict(scene(sx=28,sy=8,nx=-5.2,ny=29,gap=133), objectHeight=64, distalDepth=[30]*3)
        above = dict(start,sx=15,sy=-8,nx=-4.4,ny=22,distalDepth=[15]*3)
        self.assertEqual(p.decide(start,eligible=labels)['action'],'wrist/up')
        self.assertEqual(p.decide(above,eligible=labels)['action'],'shoulder/down')
        self.assertEqual(p.decide(above,eligible=['wrist/up'])['action'],'hold')
        ctx = dict(label='shoulder/down', startFeatures=above, observedAfterAckMs=210)
        self.assertEqual(p.decide(above,active_action=ctx)['motionDecision'],'continue')
        for change in (dict(sx=18),dict(sy=-4,distalDepth=[19]*3)):
            self.assertEqual(p.decide(dict(above,**change),active_action=ctx)['motionDecision'],'planned_stop')
        for change in (dict(nx=-7),dict(ny=18),dict(sy=-12),dict(distalDepth=None),
                       dict(distalDepth=[10]*3),dict(rightMargin=10),dict(sideBox=[769,640,60,180])):
            vote = p.decide(dict(above,**change),active_action=ctx)
            self.assertEqual(vote['action'],'hold')
            self.assertNotIn('motionDecision',vote)
        spread = dict(above, distalDepth=[15,16,17])
        self.assertEqual(p.decide(spread, eligible=labels)['action'], 'shoulder/down')
        vote = p.decide(dict(spread, distalDepth=[11,12,13]), active_action=dict(ctx, startFeatures=spread))
        self.assertEqual((vote['action'], vote['reason']), ('hold','shoulder_motion_unverified'))
        self.assertNotIn('motionDecision', vote)
        p.responses['shoulder/down']['delta'][0] = 2.
        self.assertEqual(p.decide(above,eligible=labels)['action'],'hold')

    def test_wrist_return_to_center_ignores_only_stable_jitter(self):
        from learning.joint_timing import WRIST_PROFILE
        profiles = {k:v for k,v in self.plan['profiles'].items() if not k.startswith('elbow/')}
        policy = load_policy(dict(self.plan, jointTiming=WRIST_PROFILE, profiles=profiles))
        policy.center_band = 5.71
        policy.responses['wrist/up'].update(delta=[-5,-26,.36,-11,.27], progressChannels=[1,3])
        start = dict(scene(sx=28.5, sy=10, nx=-5.817, ny=30.61, gap=133.62),
                     objectHeight=66, distalDepth=[34]*3)
        for sign in (-1, 1):
            active = dict(label='wrist/up', startFeatures=dict(start, nx=sign*5.817))
            def vote(x, **change):
                return policy.decide(dict(start, nx=sign*x, **change), active_action=active)
            for x in (5.71, 5.659, 3.817):
                self.assertEqual(vote(x)['motionDecision'], 'continue')
            aligned = vote(3.8)
            self.assertEqual((aligned['motionDecision'], aligned['reason']), ('planned_stop', 'visual_alignment'))
            for change in (dict(sx=25), dict(sy=7), dict(ny=27), dict(distalDepth=[31]*3),
                           dict(sideBox=[757,640,60,180]), dict(gap=130),
                           dict(objectWidth=57, leftMargin=19, rightMargin=19),
                           dict(nearTop=5), dict(objectHeight=62), dict(rightMargin=22)):
                moved = vote(5.659, **change)
                self.assertEqual((moved['motionDecision'], moved['reason']), ('planned_stop', 'visual_brake'))
            for change in (dict(ny=34), dict(sx=32), dict(sy=13), dict(distalDepth=None),
                           dict(leftMargin=11), dict(sideBox=[763,640,60,180])):
                self.assertNotIn('motionDecision', vote(5.659, **change))
            active['startFeatures']['nx'] = sign*5.57
            self.assertEqual(vote(5.93)['reason'], 'visual_motion_context_changed')

    def test_center_exit_requires_two_view_withdrawal_and_only_brakes(self):
        policy = load_policy(dict(self.plan, jointTiming=SIDE_PROFILE))
        policy.responses['elbow/up'].update(delta=[-4,-17,-1.84,-3.72,.15], progressChannels=[1,3])
        policy.center_band = 5.71
        start = dict(scene(sx=47, sy=34, nx=-4.81, ny=41.77, gap=133), objectHeight=77, distalDepth=[63]*3)
        active = dict(label='elbow/up', startFeatures=start)
        moved = dict(start, sx=44, sy=30, nx=-5.80, ny=38.55, distalDepth=[58]*3)
        vote = policy.decide(moved, active_action=active)
        self.assertEqual((vote['action'], vote['motionDecision'], vote['reason']),
                         ('hold', 'planned_stop', 'visual_brake'))
        self.assertEqual(policy.decide(moved)['reason'], 'clear_before_centering')
        for change in (dict(nx=-7), dict(ny=40), dict(sx=45), dict(sy=32), dict(ny=45),
                       dict(distalDepth=[61]*3), dict(distalDepth=None), dict(leftMargin=11),
                       dict(sideBox=[763,640,60,180]), dict(sideBox=[760,644,60,180])):
            with self.subTest(change=change):
                rejected = policy.decide(dict(moved, **change), active_action=active)
                self.assertEqual(rejected['action'], 'hold')
                self.assertNotIn('motionDecision', rejected)
        for label in ('elbow/down', 'wrist/down', 'wrist/up'):
            self.assertNotIn('motionDecision', policy.decide(moved, active_action=dict(active, label=label)))

    def test_clearance_review_preserves_dissent_and_missing_observation(self):
        label = 'elbow/up'
        start = pair(label, 99.95, 1)
        good = dict(pair(label, 100.1, 2), motionDecision='continue', reason='visual_continue',
                    activeCommandId='id', activeAcknowledgedAt=100., decidedAt=100.15)
        effective_vote(good, {}, .69, .69, stops={}, sequence_v2=True)
        for sample, expected in ((good, 'planned_stop'), (start, 'cancel'),
                                 (dict(good, lastUnsafeHold=100.1), 'cancel')):
            now = 100.
            control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
            trace = []
            check = control.feedback(label, 99., trace, admitted_pair=start, sequence_v2=True, near_review_ms=440)
            now += .45
            self.assertEqual(check(dict(commandId='id'), 100.), expected)
            if expected == 'planned_stop':
                self.assertEqual(trace[-1]['reason'], 'side_clearance_review')

    def test_near_review_never_turns_dissent_or_expiry_into_planned_stop(self):
        label = 'elbow/down'
        ack = 100.
        start = pair(label, 99.95, 1)
        for delta, changes, expected in [
            (.58, {}, 'continue'), (.60, {}, 'planned_stop'), (.8, {}, 'cancel'),
            (.60, dict(fault=True), 'cancel'), (.60, dict(activeCommandId='other'), 'cancel'),
            (.60, dict(lastUnsafeHold=100.1), 'cancel'), (.60, dict(lastDissent={label:100.1}), 'cancel'),
        ]:
            sample = dict(pair(label, 100.1, 2), motionDecision='continue', reason='visual_continue',
                          activeCommandId='id', activeAcknowledgedAt=ack, decidedAt=100.15)
            effective_vote(sample, {}, .69, .69, stops={}, sequence_v2=True)
            sample.update(changes)
            now = ack
            control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
            trace = []
            check = control.feedback(label, 99., trace, admitted_pair=start, sequence_v2=True, near_review_ms=590)
            now += delta
            self.assertEqual(check(dict(commandId='id'), ack), expected)
            if expected == 'planned_stop':
                self.assertEqual(trace[-1]['reason'], 'near_descent_review')
                sample = start
                self.assertEqual(check(dict(commandId='id'), ack), 'cancel')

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

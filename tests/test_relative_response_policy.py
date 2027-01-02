import unittest

import cv2
import numpy as np
from PIL import Image

from learning.dual_view_capture import _previous_vote
from learning.dual_view_policy import ACTIONS, VisualControl
from learning.near_gripper_tip_observer import shallow_color_core_height
from learning.relative_response_policy import SCHEMA, RelativeResponsePolicy
from tests.test_closed_gripper_perception import near_image
from tests.test_open_side_approach import scene


def features(sx=4., sy=-120., nx=0., ny=-18., gap=120.):
    return dict(sx=sx, sy=sy, nx=nx, ny=ny, gap=gap, width=60., height=180., sideBox=[783, 655, 60, 180],
                distalDepth=None, leftMargin=25, rightMargin=25, nearTop=8, objectWidth=45, objectHeight=45)


def artifact():
    responses = {a: dict(delta=[0]*5, stepFraction=1., progressChannels=[], sources=['demo']) for a in ACTIONS}
    responses['wrist/down'].update(delta=[0,24,0,10,0], stepFraction=.25, progressChannels=[1,3])
    responses['base/left'].update(delta=[0,0,7,0,0], progressChannels=[2])
    responses['base/right'].update(delta=[0,0,-8,0,0], progressChannels=[2])
    return dict(schema=SCHEMA, responses=responses, closeGoals=[
        dict(point=[.1,.20,0,.15], source='pose1', profile='observed_shallow')], heldGoals=[
        dict(point=[0,.3,0,.1], source='verified lift', gap=60)],
        observationBounds=[[-2,-3,-.5,-1],[2,1,.5,1]], centeringBandPx=4.)


def fixture():
    return RelativeResponsePolicy(artifact())


class RelativeResponseTest(unittest.TestCase):
    def test_goal_set_compares_best_cost_before_and_after(self):
        model = artifact()
        model['closeGoals'] = [
            dict(point=[.38,.17,-.017,.268], source='shallow', profile='observed_shallow'),
            dict(point=[.53,.27,0,.307], source='deep', profile='observed_deep'),
        ]
        model['responses']['wrist/down']['delta'] = [6,30,0,12,0]
        policy = RelativeResponsePolicy(model)
        f = dict(features(sx=30, sy=-24, nx=2, ny=40, gap=133), width=52, height=175)
        self.assertEqual(policy.decide(f)['action'], 'hold')
        self.assertEqual(policy.decide(f, compare_goal_set=True)['action'], 'wrist/down')
        self.assertEqual(policy.decide(f, eligible=['shoulder/up'], compare_goal_set=True)['action'], 'hold')

    def test_close_coordinate_approach_prefers_progress_to_both_view_windows(self):
        data = artifact()
        data['responses']['wrist/down']['delta'] = [6, 29, 0, 12, 0]
        data['responses']['elbow/down']['delta'] = [0, 22, 0, 1, 0]
        data['responses']['shoulder/down']['delta'] = [0, 120, 0, 0, 0]
        policy = RelativeResponsePolicy(data, approach_evaluation='close_coordinates')
        f = features(sx=20, sy=-18, nx=2, ny=42, gap=133)
        vote = policy.decide(f)
        self.assertEqual(vote['action'], 'elbow/down')
        self.assertEqual(vote['closeCoordinateCandidates']['elbow/down'],
                         {'profile': 'observed_shallow', 'side': 16., 'near': 0.})
        self.assertNotIn('shoulder/down', vote['closeCoordinateCandidates'])
        self.assertEqual(policy.decide(f, eligible=['wrist/down'])['action'], 'wrist/down')
        self.assertEqual(policy.decide(f, eligible=['shoulder/down'])['action'], 'hold')

    def test_predicted_close_coordinates_do_not_authorize_closing(self):
        policy = RelativeResponsePolicy(artifact(), approach_evaluation='close_coordinates')
        f = features(sx=6, sy=32, nx=0, ny=18)
        self.assertEqual(policy.decide(f)['action'], 'hold')
        f['distalDepth'] = [55, 55, 55]
        f['ny'] = 18.
        self.assertEqual(policy.decide(f)['action'], 'gripper/close')
        self.assertEqual(policy.decide(f, eligible=['wrist/down'])['reason'], 'no_executable_close')

    def test_shallow_color_core_checks_same_top_and_width_across_thresholds(self):
        field = np.zeros((240, 320, 3), np.uint8)
        field[91:134, 138:179] = [170, 145, 180]
        field[134:144, 138:179] = [170, 121, 170]
        image = cv2.cvtColor(field, cv2.COLOR_HSV2BGR)
        self.assertEqual(shallow_color_core_height(image, (138, 91, 41, 53)), 43)
        self.assertIsNone(shallow_color_core_height(image, (138, 87, 41, 53)))
        self.assertIsNone(shallow_color_core_height(image, (138, 91, 41, 120)))
        field[91:134, 185:226] = [170, 145, 180]
        image = cv2.cvtColor(field, cv2.COLOR_HSV2BGR)
        self.assertIsNone(shallow_color_core_height(image, (138, 91, 41, 53)))

    def test_open_start_landmarks_cannot_select_contact_actions(self):
        policy = RelativeResponsePolicy(artifact(), approach_evaluation='close_coordinates', open_start_approach=True)
        state = dict(features(), nearObservationMode='open_start')
        self.assertEqual(policy.decide(state)['action'], 'wrist/down')
        self.assertEqual(policy.decide(state, close_receipt={})['action'], 'hold')
        self.assertEqual(policy.decide(state, active_action={'label':'shoulder/up'})['action'], 'hold')
        close = dict(state, sx=6, sy=32, ny=18, distalDepth=[55, 55, 55])
        self.assertEqual(policy.decide(close)['action'], 'hold')

    def test_color_core_is_opt_in_and_preserves_other_close_checks(self):
        data = artifact()
        baseline = RelativeResponsePolicy(data)
        verification = RelativeResponsePolicy(data, check_shallow_color_core=True)
        f = dict(features(sx=6, sy=32, nx=0, ny=18), distalDepth=[55, 55, 55],
                 objectHeight=53, shallowColorCoreHeight=43)
        self.assertNotEqual(baseline.decide(f)['action'], 'gripper/close')
        self.assertEqual(verification.decide(f)['action'], 'gripper/close')
        self.assertNotEqual(verification.decide(dict(f, objectHeight=120))['action'], 'gripper/close')
        self.assertNotEqual(verification.decide(dict(f, leftMargin=18))['action'], 'gripper/close')
        self.assertNotEqual(verification.decide(dict(f, distalDepth=None))['action'], 'gripper/close')

    def test_ranks_executable_approach_instead_of_replacing_the_model_choice(self):
        model = artifact()
        model['responses']['shoulder/down']['delta'] = [0, 10, 0, 4, 0]
        policy = RelativeResponsePolicy(model)
        self.assertEqual(policy.decide(features())['action'], 'wrist/down')
        self.assertEqual(policy.decide(features(), eligible=['shoulder/down'])['action'], 'shoulder/down')
        vote = policy.decide(features(), eligible=['shoulder/up'])
        self.assertEqual(vote['action'], 'hold')
        self.assertEqual(vote['reason'], 'no_executable_approach')

    def test_invalid_progress_and_goals_fail_before_observation(self):
        for channels in [[-1], [5], [1, 1], [0], [True]]:
            with self.subTest(channels=channels):
                data = artifact()
                data['responses']['wrist/down']['progressChannels'] = channels
                with self.assertRaises(ValueError):
                    RelativeResponsePolicy(data)
        for group, key, value in [('closeGoals', 'point', [1, 2, 3]), ('heldGoals', 'gap', float('nan')),
                                  ('heldGoals', 'point', [1, 2, 3, float('inf')]), ('closeGoals','profile','other')]:
            with self.subTest(group=group, key=key):
                data = artifact()
                data[group][0][key] = value
                with self.assertRaises(ValueError):
                    RelativeResponsePolicy(data)

    def test_fresh_response_in_both_views_changes_active_action(self):
        p=fixture()
        start=features()
        self.assertEqual(p.decide(start)['action'], 'wrist/down')
        ctx=dict(label='wrist/down',startFeatures=start)
        self.assertEqual(p.decide(features(sy=-113),active_action=ctx)['action'],'wrist/down')
        self.assertEqual(p.decide(features(sy=-113,ny=-15),active_action=ctx)['reason'],'learned_step_observed')

    def test_active_approach_rejects_reversal_in_either_view_or_absolute_tip(self):
        for mode in ('demonstrated_goal', 'close_coordinates'):
            policy = RelativeResponsePolicy(artifact(), approach_evaluation=mode)
            start = features()
            active = dict(label='wrist/down', startFeatures=start)
            self.assertEqual(policy.decide(features(sy=-122), active_action=active)['action'], 'wrist/down')
            for change in (dict(sy=-130), dict(sy=-113, ny=-21), dict(sideBox=[783, 652, 60, 180])):
                with self.subTest(mode=mode, change=change):
                    vote = policy.decide(dict(start, **change), active_action=active)
                    self.assertEqual((vote['action'], vote['reason']), ('hold', 'visual_motion_reversed'))
            for change in (dict(sideObservationMode='open_start'), dict(sideBox=[790, 655, 60, 180]),
                           dict(sideBox=None), dict(sideBox=[783, 655, 60])):
                vote = policy.decide(dict(start, sy=-113, ny=-15, **change), active_action=active)
                self.assertEqual((vote['action'], vote['reason']), ('hold', 'visual_motion_context_changed'))

    def test_tracking_change_in_observed_images_stops_active_wrist(self):
        policy = fixture()
        frame = scene(747, 594, 186)
        near = Image.fromarray(near_image(left=100, right=220, end=110)[:, :, ::-1])
        start = policy.observe(Image.fromarray(frame), near)
        self.assertEqual(start['sideTracking'], 'paired_markers')
        self.assertEqual(policy.decide(start)['action'], 'wrist/down')
        cv2.circle(frame, (1154, 353), 20, (238, 238, 238), -1)
        cv2.ellipse(frame, (961, 475), (15, 8), 0, 0, 360, (141, 87, 121), -1)
        active = dict(label='wrist/down', startFeatures=start)
        vote = policy.predict(Image.fromarray(frame), near, active_action=active)
        self.assertEqual(vote['features']['sideTracking'], 'single_marker_wrist_contour')
        self.assertEqual((vote['action'], vote['reason']), ('hold', 'visual_motion_context_changed'))

    def test_v1_previous_vote_preserves_only_tracking_for_admission(self):
        control = VisualControl(None, .69, .69, clock=lambda: 1.3)

        def sample(t, mode):
            clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.02)
            f = features()
            if mode:
                f['sideTracking'] = mode
            return dict(action='wrist/down', features=f, extClock=clock, nearClock=clock,
                        frameId=f'side:{t}', nearFrameId=f'near:{t}', activeCommandId=None,
                        closeCommandId=None, candidateVerifiedOffAt=.9)

        for before, after, accepted in (('paired', 'paired', True), ('paired', 'single', False),
                                        (None, 'paired', False), ('paired', None, False), (None, None, True)):
            previous = _previous_vote(sample(1., before), measure_m3=False, session=None, response=True,
                                      sequence_v2=False, candidates=True, agreement=False)
            self.assertEqual(previous.get('features'), dict(sideTracking=before) if before else None)
            current = dict(sample(1.2, after), previousPair=previous)
            self.assertEqual(bool(control.admission(current, .9, candidate_boundary=.9)), accepted)

    def test_lateral_overlap_blocks_selection_and_braking_credit_without_fallback(self):
        policy = fixture()
        for label, nx in (('base/left', -10.), ('base/right', 12.)):
            start = dict(features(nx=nx, sy=-35.), distalDepth=[-15]*3)
            self.assertEqual(policy.decide(start)['action'], label)
            active = dict(label=label, startFeatures=start)
            for sy, depth in ((-10., [17]*3), (-34., None), (-35., None), (-60., None), (-35., [-2, 0, -1]),
                              (-35., [-1, -2]), (-35., [-1, float('nan'), -2]),
                              (-35., [-15, -10, -15]), (-35., [-30]*3)):
                with self.subTest(label=label, sy=sy):
                    observed = dict(start, sy=sy, distalDepth=depth)
                    for vote in (policy.decide(observed), policy.decide(observed, eligible=[label]),
                                 policy.decide(dict(observed, nx=0.), active_action=active)):
                        self.assertEqual((vote['action'], vote['reason']),
                                         ('hold', 'lateral_sweep_clearance_unverified'))
            reverse = policy.decide(dict(start, nx=nx*1.5), active_action=active)
            self.assertEqual((reverse['action'], reverse['reason']), ('hold', 'visual_motion_reversed'))

    def test_active_close_does_not_reapply_open_jaw_admission(self):
        policy = RelativeResponsePolicy(artifact(), check_shallow_color_core=True)
        start = dict(features(sx=6, sy=32, ny=18), distalDepth=[55, 55, 55],
                     sideBox=[783, 655, 60, 180])
        self.assertEqual(policy.decide(start)['action'], 'gripper/close')
        ctx = dict(label='gripper/close', startFeatures=start)
        closing = dict(start, ny=8, nearTop=-13, gap=90)
        self.assertEqual(policy.decide(closing)['reason'], 'unsupported_open_jaw_gap')
        self.assertEqual(policy.decide(closing, active_action=ctx)['action'], 'gripper/close')
        held = dict(start, sx=0, sy=54, ny=6, gap=60, leftMargin=0, rightMargin=0)
        cases = [
            (held, 'close_stop_held_geometry_observed'),
            (dict(closing, nx=9), 'close_stop_alignment_or_direction_changed'),
            (dict(closing, gap=126), 'close_stop_alignment_or_direction_changed'),
            (dict(closing, gap=54), 'close_stop_below_held_gap'),
            (dict(closing, sideBox=[783, 649, 60, 180]), 'close_stop_object_moved'),
            (dict(closing, sx=55), 'close_stop_side_overlap_lost'),
            (dict(closing, sy=-80), 'close_stop_side_overlap_lost'),
            (dict(closing, sx=1e4), 'outside_demonstrated_visual_extent'),
        ]
        for observed, reason in cases:
            with self.subTest(reason=reason):
                vote = policy.decide(observed, active_action=ctx)
                self.assertEqual((vote['action'],vote['reason']), ('hold', reason))

    def test_centering_is_signed_and_requires_visible_sweep_clearance(self):
        p=fixture()
        self.assertEqual(p.decide(features(nx=-10))['action'],'base/left')
        self.assertEqual(p.decide(features(nx=12))['action'],'base/right')
        self.assertEqual(p.decide(features(sy=10,nx=-10))['action'],'hold')

    def test_unseen_or_missing_contact_geometry_cannot_trigger_lift(self):
        p=fixture()
        self.assertEqual(p.decide(features(sx=800))['action'],'hold')
        self.assertEqual(p.decide(features(sy=54,gap=60,ny=6))['action'],'hold')
        self.assertEqual(p.decide(features(),close_receipt={})['action'],'hold')
        self.assertNotEqual(p.decide(features(sy=36,ny=18))['action'],'gripper/close')

    def test_only_matching_registered_view_can_select_action(self):
        from learning.open_side_approach import WIDE_SIDE_VIEW
        model = artifact()
        policy = RelativeResponsePolicy(model, view_id=WIDE_SIDE_VIEW)
        vote = policy.decide(features())
        self.assertEqual(vote['reason'], 'response_model_view_mismatch')
        self.assertEqual(vote['action'], 'hold')
        model['sideViewId'] = WIDE_SIDE_VIEW
        self.assertEqual(RelativeResponsePolicy(model, view_id=WIDE_SIDE_VIEW).decide(features())['reason'],
                         'wide_jaw_identity_observation_only')
        self.assertEqual(RelativeResponsePolicy(model).decide(features())['action'], 'hold')
        model['sideViewId'] = 'unregistered'
        unknown = RelativeResponsePolicy(model, view_id='unregistered')
        self.assertEqual(unknown.decide(features())['reason'], 'response_model_unregistered_view')
        self.assertEqual(unknown.decide(features())['action'], 'hold')

import copy
import unittest

import cv2
import numpy as np

from learning.open_side_approach import LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW
from learning.stationary_pick_policy import CLOSE, LIFT, propose_stationary_pick, stationary_pick_evidence
from learning.supervised_collection import make_plan, plan_digest


BOOT = 'a' * 32


def pair(t=10, cursor=5, gap=120, distances=(20, 23), action='hold'):
    return [dict(
        controllerBootId=BOOT, controllerCursor=cursor, decidedAt=t+i/10, atTableHeight=True, upright=True,
        frameIds=[f'side-{t}:{i+1}', f'near:{10*t+i}'],
        fixedPolicyAction=action, effectiveAction=action,
        fixedPolicyReason='no_predicted_close_coordinate_gain', sideObjectBox=[903, 650, 52, 172],
        nearObject=dict(visibleComponents='single_visible_component', centerBetweenJaws=True,
                        verticalOverlap=True, envelopeBetweenInnerEdges=min(distances)>4),
        geometry=dict(sx=12, sy=58, nx=-2, ny=6, gap=gap), nearGapPx=gap,
        sideDistalDepthPx=[76, 77, 77], sideOverlapDepthPx=[72, 73, 74], sideJawComponentVerified=True,
        nearContourDistancesPx=list(distances)) for i in range(2)]


def executed(rows, action=CLOSE):
    joint, direction = action.split('/')
    before = rows[0]
    plan = make_plan(session_id='test-collection', capture_group='test', split='development',
                     controller_url='http://localhost', boot_id=BOOT, helper_sha256='d'*64,
                     device_id='camera', view_id='fixed', pose_context='upright',
                     joint=joint, direction=direction, percent=30, durations=[550])
    pulse, = plan['pulses']
    cursor = before['controllerCursor']
    start = before['decidedAt']+1
    trace = [dict(sequence=cursor+i+1, motor=pulse['motor'], pwm=pwm, actionOrdinal=1, atMs=100+i*20)
             for i, pwm in enumerate([pulse['expectedPwm'], 0])]
    trial = dict(id='test-collection-001', motor=pulse['motor'], pulse=pulse, requestedPulse=pulse,
                 status='executed', offVerified=True, dispatchBefore=start, offAt=start+.6,
                 outputTrace=trace)
    report = dict(schemaVersion=plan['schemaVersion'], plan=plan, planSha256=plan_digest(plan), trials=[trial],
                  status='completed', errors=[], finalIdleOffVerified=True)
    trailing = [dict(sequence=cursor+2+i, motor=i, pwm=0) for i in range(1, 6)]
    return dict(action=action, beforeRows=rows, report=report, afterCursor=cursor+7, trailingOutputs=trailing)


def choose(rows, history=(), **kwargs):
    return propose_stationary_pick(rows, history, enabled=True, **kwargs)['action']


def marked_jaw(side, tip_x, top, bottom, *, view_id=LEGACY_SIDE_VIEW):
    side[top:bottom, tip_x:tip_x+228] = 30
    mid = (top+bottom)//2
    if view_id == LEGACY_SIDE_VIEW:
        cv2.ellipse(side, (tip_x+199, mid), (15, 8), 0, 0, 360, (141, 87, 121), -1)
        cv2.circle(side, (tip_x+392, mid-121), 15, (85, 150, 97), -1)
    else:
        cv2.ellipse(side, (tip_x+158, mid), (13, 8), 0, 0, 360, (141, 87, 121), -1)
        cv2.ellipse(side, (tip_x+186, mid), (10, 9), 0, 0, 360, (85, 150, 97), -1)


class StationaryPickPolicyTests(unittest.TestCase):
    def test_opt_in_and_same_two_model_votes(self):
        rows = pair(action='wrist/down')
        self.assertEqual(propose_stationary_pick(rows)['action'], 'hold')
        self.assertEqual(choose(rows), 'wrist/down')
        self.assertEqual(choose(rows, start_candidates=(CLOSE,)), 'hold')
        rows[0]['effectiveAction'] = 'hold'
        self.assertEqual(choose(rows), 'hold')

    def test_missing_evidence_wrong_start_and_repeated_frame_hold(self):
        for field, invalid in [('sideObjectBox', None), ('geometry', None), ('nearContourDistancesPx', [1, float('nan')]),
                               ('sideDistalDepthPx', None), ('sideOverlapDepthPx', [0, 0, 0])]:
            rows = pair()
            rows[1][field] = invalid
            with self.subTest(key=field):
                self.assertEqual(choose(rows), 'hold')
        rows = pair()
        rows[1]['frameIds'][1] = rows[0]['frameIds'][1]
        self.assertEqual(choose(rows), 'hold')
        self.assertEqual(choose(pair(gap=65)), 'hold')
        self.assertEqual(choose(pair(action='base/right')), 'hold')

    def test_close_continue_after_feedback_and_probe_only_once(self):
        start = pair()
        self.assertEqual(choose(start), CLOSE)
        first = executed(start)
        narrowed = pair(20, 12, 105, (13, 15))
        self.assertEqual(choose(narrowed, [first]), CLOSE)
        second = executed(narrowed)
        near = pair(30, 19, 72, (2, 3))
        self.assertEqual(choose(near, [first, second]), LIFT)
        third = executed(near, LIFT)
        self.assertEqual(choose(pair(40, 26, 72, (2, 3)), [first, second, third]), 'hold')

    def test_failed_or_foreign_output_or_stale_feedback_holds(self):
        start = pair()
        entry = executed(start)
        after = pair(20, 12, 62, (2, 2))
        for k, value in [('status', 'failed'), ('finalIdleOffVerified', False)]:
            broken = copy.deepcopy(entry)
            broken['report'][k] = value
            self.assertEqual(choose(after, [broken]), 'hold')
        broken = copy.deepcopy(entry)
        broken['report']['trials'][0]['outputTrace'][0]['motor'] = 3
        self.assertEqual(choose(after, [broken]), 'hold')
        self.assertEqual(choose(pair(20, 13, 62, (2, 2)), [entry]), 'hold')
        self.assertEqual(choose(pair(10, 12, 62, (2, 2)), [entry]), 'hold')

    def test_last_close_reopening_blocks_probe_despite_cumulative_narrowing(self):
        first = executed(pair())
        intermediate = pair(20, 12, 80, (9, 12))
        history = [first, executed(intermediate)]
        for gap in (84, 100):
            near = pair(30, 19, gap, (2, 2))
            with self.subTest(gap=gap):
                self.assertEqual(choose(near, history), 'hold')
        borderline = pair(30, 19, 80, (2, 2))
        borderline[1]['nearGapPx'] = 84
        self.assertEqual(choose(borderline, history), 'hold')

    def test_intervening_output_gap_or_forged_tail_holds(self):
        before = pair()
        entry = executed(before)
        after = pair(20, 12, 62, (2, 2))
        for damaged in [entry['trailingOutputs'][:-1], [], None,
                        [dict(event, pwm=9) for event in entry['trailingOutputs']],
                        [dict(event, sequence=9) for event in entry['trailingOutputs']],
                        [dict(event, motor=0) for event in entry['trailingOutputs']]]:
            self.assertEqual(choose(after, [dict(entry, trailingOutputs=damaged)]), 'hold')
        self.assertEqual(choose(pair(20, 7, 62, (2, 2)), [dict(entry, afterCursor=7, trailingOutputs=[])]), LIFT)

    def test_one_side_or_no_response_stops(self):
        start = pair()
        entry = executed(start)
        self.assertEqual(choose(pair(20, 12, 118), [entry]), 'hold')
        self.assertEqual(choose(pair(20, 12, 90, (1, 11)), [entry]), 'hold')
        moved = pair(action='wrist/down')
        self.assertEqual(choose(pair(20, 12, action='wrist/down'), [executed(moved, 'wrist/down')]), 'hold')

    def test_repeated_approach_needs_signed_progress_in_both_fresh_observations(self):
        for action, direction in [('wrist/down', 1), ('wrist/up', -1), ('elbow/up', -1)]:
            with self.subTest(action=action):
                old = pair(action=action)
                history = [executed(old, action)]
                after = pair(20, 12, action=action)
                after[0]['geometry']['sy'] += 5*direction
                after[1]['geometry']['sy'] -= 6*direction
                self.assertEqual(choose(after, history), 'hold')
                after[0]['geometry']['sy'] -= 11*direction
                self.assertEqual(choose(after, history), 'hold')
                for row in after:
                    row['geometry']['sy'] = 58+4*direction
                self.assertEqual(choose(after, history), action)

    def test_every_historical_output_must_have_been_selected(self):
        forbidden = pair()
        forbidden[0]['fixedPolicyReason'] = 'no_visible_object'
        self.assertEqual(choose(pair(20, 12, 63, (1, 2)), [executed(forbidden)]), 'hold')
        first = executed(pair())
        asymmetric = pair(20, 12, 88, (1, 12))
        self.assertEqual(choose(pair(30, 19, 63, (1, 2)), [first, executed(asymmetric)]), 'hold')

    def test_tabletop_upright_and_allowlist_require_positive_evidence(self):
        for key in ('atTableHeight', 'upright'):
            after = pair(20, 12, 63, (2, 3))
            after[-1][key] = False
            self.assertEqual(choose(after, [executed(pair())]), 'hold')
            opened = pair(action='wrist/down')
            opened[-1].pop(key)
            self.assertEqual(choose(opened), 'hold')
        for candidates in (None, 'gripper/close', (), ['gripper/close', 'unknown'], [{}, 'wrist/down']):
            self.assertEqual(choose(pair(), start_candidates=candidates), 'hold')

    def test_failed_background_registration_holds_for_approach_close_and_lift(self):
        for rows, history in ((pair(action='wrist/down'), []), (pair(), []),
                              (pair(20, 12, 63, (2, 3)), [executed(pair())])):
            self.assertNotEqual(choose(rows, history), 'hold')
            rows[0]['registeredBackground'] = False
            self.assertEqual(choose(rows, history), 'hold')

    def test_old_overlap_without_jaw_identity_cannot_authorize_close_or_lift(self):
        before = pair()
        after = pair(20, 12, 63, (2, 3))
        after[-1].pop('sideJawComponentVerified')
        self.assertEqual(choose(after, [executed(before)]), 'hold')
        before[0].pop('sideJawComponentVerified')
        self.assertEqual(choose(before), 'hold')
        self.assertEqual(choose(pair(20, 12, 63, (2, 3)), [executed(before)]), 'hold')
        old_approach = pair(action='wrist/down')
        for row in old_approach:
            row.pop('sideJawComponentVerified')
        self.assertEqual(choose(old_approach), 'wrist/down')

    def test_raw_contours_and_side_overlap_are_measured_separately(self):
        near = np.full((240, 320, 3), 180, np.uint8)
        near[100:141, 136:176] = (84, 50, 220)
        near[60:132, 100:121] = near[60:132, 191:211] = 30
        jpeg = cv2.imencode('.jpg', near)[1].tobytes()
        obs = dict(state=[0, 0, 92], object={'bbox':[136,100,40,41]},
                   components={'left': {'bbox':[100,60,21,72]}, 'right': {'bbox':[191,60,20,72]}})
        side = np.full((1080, 1920, 3), 180, np.uint8)
        marked_jaw(side, 915, 640, 677)
        data = stationary_pick_evidence(side, jpeg, [900,650,52,172], obs)
        self.assertEqual(data['nearGapPx'], 92)
        np.testing.assert_allclose(data['nearContourDistancesPx'], [16,16], atol=2)
        self.assertEqual(data['sideOverlapDepthPx'], [27]*3)
        self.assertTrue(data['sideJawComponentVerified'])
        side[:] = 180
        marked_jaw(side, 960, 640, 677)
        separate = stationary_pick_evidence(side, jpeg, [900,650,52,172], obs)
        self.assertTrue(separate['sideJawComponentVerified'])
        self.assertIsNone(separate['sideOverlapDepthPx'])

    def test_dominant_object_mark_cannot_supply_marked_jaw_overlap(self):
        side = np.full((1080, 1920, 3), 180, np.uint8)
        box = [900, 650, 52, 172]
        side[650:740, 900:949] = 25
        for visible in (False, True):
            if visible:
                marked_jaw(side, 958, 660, 692)
            with self.subTest(visible=visible):
                data = stationary_pick_evidence(side, None, box, None)
                self.assertFalse(data['sideJawComponentVerified'])
                self.assertIsNone(data['sideOverlapDepthPx'])
                self.assertIsNone(data['sideDistalDepthPx'])

    def test_wide_capture_requires_its_registered_view(self):
        side = np.full((1080, 1920, 3), 180, np.uint8)
        marked_jaw(side, 915, 640, 677, view_id=WIDE_SIDE_VIEW)
        args = (side, None, [900, 650, 52, 172], None)
        self.assertEqual(stationary_pick_evidence(*args), stationary_pick_evidence(*args, view_id=LEGACY_SIDE_VIEW))
        self.assertFalse(stationary_pick_evidence(*args)['sideJawComponentVerified'])
        self.assertFalse(stationary_pick_evidence(*args, view_id='unknown')['sideJawComponentVerified'])
        self.assertEqual(stationary_pick_evidence(*args, view_id=WIDE_SIDE_VIEW)['sideOverlapDepthPx'], [27]*3)

    def test_disconnected_columns_do_not_count_as_jaw_overlap(self):
        side = np.full((1080, 1920, 3), 180, np.uint8)
        marked_jaw(side, 900, 620, 650)
        side[650:686, (900, 909, 919)] = 30
        box = [900, 650, 52, 172]
        evidence = stationary_pick_evidence(side, None, box, None)
        self.assertIsNotNone(evidence['sideDistalDepthPx'])
        self.assertIsNone(evidence['sideOverlapDepthPx'])

        side[650:659, 900:903] = 30
        self.assertEqual(stationary_pick_evidence(side, None, box, None)['sideOverlapDepthPx'], [9]*3)

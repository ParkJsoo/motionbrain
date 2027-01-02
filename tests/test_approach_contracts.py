"""dd41d6d의 V4~V10 접근 판단 계약. 동일한 합성 시연을 공개 모델 로더로 읽는다."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from learning.dual_view_capture import load_policy
from learning.dual_view_policy import PoseRejected
from learning.open_side_approach import LEGACY_SIDE_VIEW
from tests.test_autonomous_output import profile
from tests.test_relative_response_policy import artifact
from tests.test_sequence_approach import scene
from tests.test_v2_execution import PLAN
from tools.run_dual_view_policy import execution_profiles, live_catalog


# 고정된 명령표를 현재 구현에서 역산하지 않는다.
TIMINGS = {
    4: 'approach_side_clearance_v4',
    5: 'approach_wrist_clearance_v5',
    6: 'approach_shoulder_reentry_v6',
    7: 'approach_shoulder_onset_v7',
    8: 'approach_shoulder_depth_v8',
    9: 'approach_centered_depth_v9',
    10: 'approach_preemptive_clearance_v10',
}
PULSES = {'wrist/up': 1200, 'wrist/down': 1050, 'elbow/up': 1000, 'elbow/down': 1100,
          'base/left': 1500, 'base/right': 1500}


def profiles(version):
    labels = {4: PULSES, 5: ('base/left', 'base/right', 'wrist/up', 'wrist/down'),
              6: ('base/left', 'base/right', 'wrist/up'), 7: ('base/left', 'base/right', 'wrist/up'),
              8: (), 9: ('wrist/up',), 10: PULSES}[version]
    menu = {k: profile(k, 204 if k == 'base/right' else 178, PULSES[k]) for k in labels}
    if 6 <= version <= 9:
        target = {6: 218.5, 7: 218.5, 8: 217.5, 9: 216.875}[version]
        menu['shoulder/down'] = dict(motorDefaultSpeed=204, command=dict(
            kind='shoulder', motor=4, pwm=0, percent=75, targetDegrees=target, durationMs=1500))
        if version == 9:
            menu['shoulder/down']['nextTargetDegrees'] = 216.125
    return menu


def demonstration():
    model = artifact()
    model['centeringBandPx'] = 5.71
    model['closeGoals'].append(dict(profile='observed_deep', point=[.53, .28, -.02, .30], source='demo'))
    for label in PULSES:
        model['responses'][label].update(profile(label, 105, 950))
    for label, change in (('elbow/up', [-4, -17, -1.84, -3.7, .15]),
                          ('elbow/down', [8, 31, 2.84, 8.11, -.17]),
                          ('wrist/up', [-5, -26, .36, -11, .27]),
                          ('wrist/down', [6, 30, 0, 12.48, 0])):
        model['responses'][label].update(delta=change, progressChannels=[1, 3])
    model['responses']['shoulder/down'].update(profile('shoulder/down', 204, 650),
                                               delta=[-2, 12, 0, .92, -.5], progressChannels=[1])
    return model


def near(x, y, nx, ny, depth, height=72):
    return dict(scene(sx=x, sy=y, nx=nx, ny=ny, gap=133), objectHeight=height, distalDepth=[depth]*3)


def edge(x, y=29, ny=30):
    depth = [y+27]*3
    return dict(near(x, y, -3, ny, y+27), width=68, sideBox=[760, 640, 68, 180],
                nearTop=ny-36, bothVisible=True, contourDistances=[28, 32], preemptiveBracket=[0, 14],
                sideTracking='paired_markers', edgeOverlapDepth=depth, sideOverlapDepth=depth,
                sideProjectionProfile=dict(threeColumnDepthPx=depth, twoColumnDepthPx=depth,
                                           supportedDepthPx=depth, widthPx=[34-x]*3))


class ApproachContracts(unittest.TestCase):
    def setUp(self):
        model = Path(self.enterContext(tempfile.TemporaryDirectory()))/'synthetic.json'
        data = json.dumps(demonstration()).encode()
        model.write_bytes(data)
        self.ref = dict(artifact=str(model), sha256=hashlib.sha256(data).hexdigest(),
                        approachEvaluation='close_coordinates')

    def load(self, version):
        plan = dict(PLAN, responsePolicy=self.ref, external=dict(viewConfigurationId=LEGACY_SIDE_VIEW),
                    jointTiming=TIMINGS[version], profiles=profiles(version),
                    maxActions=1 if version in (8, 10) else 3)
        policy = load_policy(plan)
        catalog = live_catalog(plan, execution_profiles(plan), policy=policy)
        self.assertEqual(policy.timings, catalog.timings)
        return policy, catalog

    def vote(self, policy, features, action, reason, motion=None, *, active=None, menu=None):
        if active is None and menu is None:
            menu = policy.labels
        result = policy.decide(features, eligible=menu, active_action=active)
        self.assertEqual((result['action'], result['reason'], result.get('motionDecision')),
                         (action, reason, motion))
        if motion is None:
            self.assertNotIn('motionDecision', result)
        return result

    def test_same_scene_preserves_each_contract_and_preclose_priority(self):
        withdrawal = near(39, 22, -5.5, 38, 49, 75)
        raised = near(8, -38, -3, 12, -11)
        goal = dict(scene(sx=6, sy=32, nx=0, ny=18), distalDepth=[55]*3)
        for version in TIMINGS:
            with self.subTest(version=version):
                policy, _ = self.load(version)
                ready = self.vote(policy, goal, 'hold', 'preclose_ready')
                self.assertEqual(ready['profile'], 'observed_shallow')
                self.assertIs(ready['forceVerified'], False)
                if version <= 7:
                    self.vote(policy, withdrawal, 'elbow/up' if version == 4 else 'wrist/up',
                              'clear_before_descent')
                    if version <= 5:
                        self.vote(policy, raised, 'wrist/down', 'wrist_reentry')
                    else:
                        self.vote(policy, raised, 'shoulder/down', 'shoulder_reentry')
                    self.vote(policy, dict(raised, nx=-7), 'base/left', 'visual_direction_gain')
                    self.vote(policy, dict(raised, nx=7), 'base/right', 'visual_direction_gain')
                else:
                    reason = 'preemptive_window_unverified' if version == 10 else 'side_path_unavailable'
                    for f in (withdrawal, raised, dict(raised, nx=-7)):
                        self.vote(policy, f, 'hold', reason)

    def test_admission_continuation_brake_and_reversal(self):
        # 입장 때 채택한 명령이 움직이는 동안 새 후보로 바뀌어서는 안 된다.
        # 진행 근거가 있는 정지와 지속 근거가 사라진 보류는 서로 다른 결과다.
        for version, start, label, reason, brake in (
            (4, near(10, 1, -3, 30, 28), 'wrist/down', 'wrist_reentry', dict(sx=11)),
            (5, near(39, 22, -5.5, 38, 49, 75), 'wrist/up', 'clear_before_descent', dict(sy=19)),
            (6, near(15, -8, -4.4, 22, 15, 64), 'shoulder/down', 'shoulder_reentry', dict(sx=18)),
            (7, near(15, -8, -4.4, 22, 15, 64), 'shoulder/down', 'shoulder_reentry', dict(sx=18)),
            (8, near(21.5, 10, -5.19, 23.65, 30, 63), 'shoulder/down', 'shoulder_reentry', dict(sx=22.5)),
            (9, near(22.5, 19, -5.01, 23, 39, 68), 'shoulder/down', 'shoulder_reentry', dict(nx=-5.02)),
            (9, near(22.5, 19, -5.02, 23, 39, 68), 'wrist/up', 'clear_before_descent', dict(sy=16)),
            (10, edge(30), 'elbow/up', 'clear_before_descent', dict(sy=26)),
        ):
            with self.subTest(version=version, label=label):
                policy, catalog = self.load(version)
                if version == 10:
                    self.add_reference(policy)
                angle = {6: 219.19, 7: 219.19, 8: 218.32, 9: 217.62}.get(version, 220.)
                menu = catalog.eligible_at(angle)
                self.assertIn(label, menu)
                self.vote(policy, start, label, reason, menu=menu)
                without = [k for k in menu if k != label]
                rejection = 'preemptive_window_unverified' if version == 10 else 'side_path_unavailable'
                self.vote(policy, start, 'hold', rejection, menu=without)
                active = dict(label=label, startFeatures=start, observedAfterAckMs=210)
                self.vote(policy, start, label, 'visual_continue', 'continue', active=active)
                self.vote(policy, dict(start, **brake), 'hold', 'visual_brake', 'planned_stop', active=active)
                reverse = dict(start, sy=start['sy'] + (3 if label.endswith('/up') else -3))
                self.vote(policy, reverse, 'hold', 'visual_motion_reversed', active=active)
                for context in (None, active):
                    self.vote(policy, dict(start, distalDepth=None), 'hold', 'approach_depth_unverified',
                              active=context)

    def test_v4_far_ranking_and_near_veto(self):
        policy, _ = self.load(4)
        far = scene(sy=-130, ny=25)
        self.vote(policy, far, 'elbow/down', 'visual_direction_gain')
        self.vote(policy, far, 'wrist/down', 'visual_direction_gain', menu=['wrist/down'])
        self.vote(policy, far, 'hold', 'no_visual_direction_gain', menu=[])
        blocked = self.vote(policy, near(11, 1, -3, 30, 28), 'hold', 'descent_side_room_unverified')
        self.assertEqual((blocked['rejectedLabel'], blocked['descentSideRoomPx']), ('wrist/down', 0.))

    def test_v5_lateral_motion_starts_only_after_clearance(self):
        policy, _ = self.load(5)
        self.vote(policy, near(8, -34, -7, 12, -7), 'wrist/up', 'clear_before_descent')
        self.vote(policy, near(8, -35, -7, 12, -8), 'base/left', 'visual_direction_gain')
        self.vote(policy, near(8, -35, -7, 12, -8), 'hold', 'no_visual_direction_gain', menu=['wrist/up'])

    def test_v6_v7_review_time_and_v8_v9_entry_side(self):
        at_rim = near(15, 0, -4.4, 22, 23)
        for version in (6, 7, 8, 9):
            with self.subTest(version=version):
                policy, _ = self.load(version)
                timing = policy.timings['shoulder/down']
                self.assertEqual(timing['nearReviewMs'], 400)
                self.assertEqual(timing.get('quietReviewMs'), None if version == 6 else 500)
                if version in (6, 7):
                    self.vote(policy, at_rim, 'hold', 'shoulder_reentry_unverified')
                else:
                    self.vote(policy, at_rim, 'shoulder/down', 'shoulder_reentry')
                    self.vote(policy, dict(at_rim, sy=-1), 'hold', 'side_path_unavailable')

    def test_v9_center_reserve_does_not_mirror_the_withdrawal(self):
        policy, _ = self.load(9)
        start = near(22.5, 19, -5.01, 23, 39, 68)
        self.vote(policy, start, 'shoulder/down', 'shoulder_reentry')
        self.vote(policy, dict(start, nx=-5.02), 'wrist/up', 'clear_before_descent')
        self.vote(policy, dict(start, nx=5.02), 'hold', 'side_path_unavailable')
        self.vote(policy, dict(start, nx=-5.02), 'hold', 'side_path_unavailable', menu=['wrist/up'])

    @staticmethod
    def add_reference(policy):
        # 실제 보존본을 열지 않고 정지 전·상승 후·복귀 후의 관측만 합성한다.
        policy.clearance_angles = [220., 220.]
        policy.clearance_trials = [([edge(31)]*2, [edge(13, 17, 24)]*2, [edge(17)]*2)]

    def test_v10_requires_round_trip_and_permits_only_elbow_withdrawal(self):
        policy, catalog = self.load(10)
        start = edge(30)
        self.vote(policy, start, 'hold', 'preemptive_reference_missing')
        self.add_reference(policy)
        selected = self.vote(policy, start, 'elbow/up', 'clear_before_descent')
        self.assertAlmostEqual(selected['clearanceEstimate']['netGainPx'], 13.)
        self.vote(policy, edge(28), 'hold', 'preemptive_reference_missing')
        self.vote(policy, edge(31), 'hold', 'preemptive_reentry_unverified')
        self.vote(policy, edge(32), 'hold', 'preemptive_window_unverified')
        policy.clearance_trials.append(([edge(31)]*2, [edge(13, 17, 24)]*2, [edge(28)]*2))
        veto = self.vote(policy, start, 'hold', 'preemptive_gain_unverified')
        self.assertAlmostEqual(veto['clearanceEstimate']['netGainPx'], 2.)
        for label in ('wrist/up', 'wrist/down'):
            self.vote(policy, start, 'hold', 'preemptive_window_unverified',
                      menu=[k for k in policy.labels if k != label])
        for label in set(PULSES) - {'elbow/up'}:
            with self.assertRaisesRegex(PoseRejected, 'preemptive_clearance_requires_elbow_up'):
                catalog.request(label, 220., 'b'*32, catalog.command_id(label, 'c'*32))

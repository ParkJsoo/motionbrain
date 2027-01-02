"""측면 관측 회복의 양안 합성 반례. 기존 접근 보류·닫기 조건은 바꾸지 않는다."""
from copy import deepcopy
from pathlib import Path
import unittest
from unittest.mock import patch

from learning.close_transition_replay import replay_close_transition
from learning.side_visibility import compare_visibility, visibility_sample
from tests import test_close_goal as goal
from tests.test_close_goal import WRIST, ELBOW
from tests.test_close_observation import images


def recovered(offset=-49, shift=0):
    side, near = images(offset=offset, shift=shift, rise=4)
    side.paste((180, 180, 180), (900, 646, 954, 650))
    side.paste((240, 20, 100), (900, 826, 954, 830))
    return side, near


class VisibilityTest(unittest.TestCase):
    def setUp(self):
        self.case = c = goal.GoalTest()
        c.setUp()
        # 제출 장면(3px)은 목표 밖, 질의 장면(0px)은 목표 안에 둔다.
        c.policy.center_band = 2.
        c.policy.goals[0]['point'] = [.48, .375, .09, .1326]
        for label in (WRIST, ELBOW):
            c.policy.responses[label]['delta'] = [-4, -4, 0, -3, 0]
        self.start = images(offset=-53, shift=3)
        self.query = images(offset=-53)
        self.rows = c.records([self.query]*2)
        self.report, self.current = c.window(self.rows, [self.query]*2)
        self.admission = c.records([self.start]*2, WRIST)
        self.assertEqual(self.admission[-1]['action'], WRIST)
        _, self.before = c.window(self.admission, [self.start]*2)
        self.good = self.sample(recovered())

    def sample(self, image, other=None):
        frames = [image, other or image]
        report, after = self.case.window(self.case.records(frames), frames)
        return visibility_sample(WRIST, self.before, report, after)

    def compare(self, references):
        return compare_visibility(self.case.policy, self.case.profiles, self.rows, self.report, self.current, references)

    def test_missing_depth_is_not_imputed_or_used_as_a_close_vote(self):
        self.assertEqual(self.compare({})['selected'], 'hold')
        self.assertEqual(self.compare({WRIST: [self.good]})['selected'], 'hold')
        good = [self.good]*2
        result = self.compare({WRIST: good})
        self.assertEqual(result['selected'], WRIST)
        self.assertEqual(result['pairChoices'], [WRIST]*2)
        self.assertEqual(result['candidates'][WRIST]['minMarginGainPx'], 4.)
        self.assertFalse(result['controlEligible'] or result['trainingEligible'] or result['evaluationEligible'])
        self.assertTrue(all(f['edgeOverlapDepth'] is None for f in self.current))
        self.assertEqual(self.compare({WRIST: good, ELBOW: good})['reason'], 'tie')
        self.case.policy.responses[WRIST]['delta'][0] = 4
        self.assertEqual(self.compare({WRIST: good})['selected'], 'hold')

    def test_nearby_deep_reference_is_uncollectable_even_outside_matched_goal(self):
        policy = self.case.policy
        policy.timings = {'elbow/down': dict(nearReviewMs=590)}
        policy.center_band = 5.7
        self.current[0].update(sx=31, width=64, nx=-2.7, sy=39, distalDepth=[74]*3)
        self.current[1].update(sx=30.5, width=65, nx=-2.5, sy=40, distalDepth=[74]*3)
        result = self.compare({})
        self.assertEqual((result['selected'], result['reason']), ('hold', 'no_nearby_pulse'))
        info = result['referenceAdmission']
        self.assertEqual(info['reason'], 'zero_approach_residual')
        self.assertEqual(info['boundsPx']['nx'][0], -4.25)
        self.assertAlmostEqual(info['boundsPx']['nx'][1], 1.3)
        self.assertEqual(info['boundsPx']['sx'], [27., 34.5])
        self.assertEqual(info['boundsPx']['sy'], [36., 43.])
        self.assertEqual(info['middleDepthBoundsPx'], [70., 78.])
        # 3px 중심 오차로 원래는 제출되던 장면에서도 넓은 중심 띠와 깊은 창이면 정지한다.
        self.assertEqual(policy.decide(self.before[0], eligible=[WRIST])['reason'], 'no_visual_direction_gain')
        for label, setting in [('elbow/up', 'clearanceReviewMs'), ('wrist/up', 'clearanceReviewMs'),
                               ('shoulder/down', 'visualServo'), ('shoulder/down', 'depthStep')]:
            policy.timings[label] = {setting: 1}
            self.assertEqual(self.compare({})['referenceAdmission']['state'], 'undetermined')
            del policy.timings[label]

    def test_direction_gain_must_exceed_the_real_cutoff_even_outside_the_goal(self):
        policy = self.case.policy
        policy.timings = {'elbow/down': dict(nearReviewMs=590)}
        policy.center_band = 5.7
        # 자세에 따라 질의 메뉴에 없던 하강도 제출 장면에는 포함될 수 있다.
        down = 'wrist/down'
        self.case.profiles[down] = goal.pulse(2, -178)
        policy.responses[down].update(delta=[0, 1, 0, 0, 0], progressChannels=[1])
        for f in self.current:
            f.update(sx=31.5, width=65, nx=-2.7, sy=38, distalDepth=[73]*3)
        result = self.compare({})
        self.assertEqual((result['selected'], result['reason']), ('hold', 'no_nearby_pulse'))
        info = result['referenceAdmission']
        self.assertEqual(info['reason'], 'insufficient_direction_gain')
        self.assertEqual(info['requiredAbovePx'], 1.)
        self.assertEqual(info['scoreUpperBoundsPx'][down], 1.)
        self.assertAlmostEqual(info['scoreUpperBoundsPx'][WRIST], -.5*policy._direction(WRIST)[0])
        edge = dict(self.current[0], distalDepth=[69]*3)
        self.assertEqual(policy.decide(edge, eligible=[down])['reason'], 'no_visual_direction_gain')
        for f in self.current:
            f['distalDepth'] = [72]*3
        self.assertEqual(policy.decide(dict(edge, distalDepth=[68]*3), eligible=[down])['action'], down)
        self.assertEqual(self.compare({})['referenceAdmission']['state'], 'undetermined')
        # 최대 가로와 최소 깊이가 동시에 존재한다. 두 대각 꼭짓점만 비교하면 놓친다.
        for f in self.current:
            f['distalDepth'] = [73]*3
        policy.responses[down]['delta'] = [-1, 1, 0, 0, 0]
        mixed = dict(edge, sx=35.5, width=69)
        self.assertEqual(policy.decide(mixed, eligible=[down])['action'], down)
        self.assertEqual(self.compare({})['referenceAdmission']['state'], 'undetermined')

    def test_tracking_change_cannot_support_recovery_and_preserves_denominator(self):
        fallback = 'single_marker_wrist_contour'
        self.current[1]['sideTracking'] = fallback
        result = self.compare({WRIST: [self.good]*2})
        self.assertEqual(result['sideTracking'], ['paired_markers', fallback])
        self.assertEqual((result['selected'], result['reason']), ('hold', 'visibility_tracking_unverified'))
        self.assertEqual(result['suppliedOutcomes'][WRIST], {'recovered': 2})
        self.current[1]['sideTracking'] = 'paired_markers'
        frames = [recovered()]*2
        report, after = self.case.window(self.case.records(frames), frames)
        for index in (0, 1):
            before_, after_ = deepcopy((self.before, after))
            (before_, after_)[index][0]['sideTracking'] = fallback
            bad = visibility_sample(WRIST, before_, report, after_)
            result = self.compare({WRIST: [self.good, self.good, bad]})
            self.assertEqual(result['selected'], 'hold')
            self.assertEqual(result['candidates'][WRIST]['nearbyOutcomes'], {'recovered': 2, 'unknown': 1})

    def test_recovery_needs_margin_and_direct_support_in_both_endpoint_frames(self):
        frames = [recovered()]*2
        report, end = self.case.window(self.case.records(frames), frames)
        for change in (dict(sideProjectionProfile=None), dict(sx=end[0]['width']/2-2)):
            sample = visibility_sample(WRIST, self.before, report, [end[0], dict(end[1], **change)])
            self.assertEqual(sample[2], 'not_recovered')
            result = self.compare({WRIST: [self.good, self.good, sample]})
            self.assertEqual(result['selected'], 'hold')
            self.assertEqual(result['candidates'][WRIST]['nearbyOutcomes'], {'recovered': 2, 'not_recovered': 1})

    def test_failures_and_unknown_outcomes_veto_apparent_success(self):
        for sample, reason in [(self.sample(recovered(-51)), 'motion_unverified'),
                               (self.sample(recovered(-52)), 'not_recovered'),
                               (self.sample(self.start), 'not_recovered'),
                               (self.sample(recovered(), self.query), 'unknown')]:
            result = self.compare({WRIST: [self.good, self.good, sample]})
            self.assertEqual(result['selected'], 'hold')
            candidate = result['candidates'][WRIST]
            self.assertEqual(candidate['nearbyOutcomes'], {'recovered': 2, reason: 1})
            self.assertEqual(candidate['commandOnly'], candidate['nearbyOutcomes'])

    def test_off_menu_and_blocked_query_keep_all_supplied_outcomes(self):
        refs = {ELBOW: [self.sample(self.query)], WRIST: [self.good]*2}
        for row in self.rows:
            row['eligibleActions'] = [WRIST]
        result = self.compare(refs)
        self.assertNotIn(ELBOW, result['candidates'])
        self.assertEqual(result['suppliedOutcomes'][ELBOW], {'not_recovered': 1})
        self.rows[0]['motionDecision'] = 'cancel'
        held = self.compare(refs)
        self.assertEqual(held['selected'], 'hold')
        self.assertEqual(held['suppliedOutcomes'], result['suppliedOutcomes'])

    def test_projected_tip_cannot_leave_only_two_rows_even_if_reference_recovers(self):
        def shorten(pair, end):
            side, near = pair
            for x in (65, 205):
                near.paste((180, 180, 180), (x, end, x+55, 112))
            return side, near

        admission = [shorten(self.start, 102)]*2
        _, self.before = self.case.window(self.case.records(admission, WRIST), admission)
        frames = [shorten(self.query, 101)]*2
        self.rows = self.case.records(frames)
        self.report, self.current = self.case.window(self.rows, frames)
        sample = self.sample(shorten(recovered(), 101))
        self.assertEqual(sample[2], 'recovered')
        result = self.compare({WRIST: [sample]*2})
        self.assertEqual(result['candidates'][WRIST]['reason'], 'projected_recovery_unverified')
        self.assertEqual(result['selected'], 'hold')

    def test_nearby_is_pre_action_only_and_individual_disagreement_blocks_selection(self):
        bad = self.sample(self.query)
        far = ([dict(f, ny=f['ny']+5) for f in bad[0]], *bad[1:])
        refs = {WRIST: [self.good, self.good, far]}
        result = self.compare(refs)
        self.assertEqual(result['selected'], WRIST)
        self.assertEqual(result['candidates'][WRIST]['commandOnly']['not_recovered'], 1)
        self.assertEqual(result['candidates'][WRIST]['nearbyCount'], 2)
        self.current[-1]['ny'] += 1
        result = self.compare(refs)
        self.assertEqual(result['pairChoices'], [WRIST, 'hold'])
        self.assertEqual(result['reason'], 'visibility_vote_disagreement')
        self.assertEqual(result['selected'], 'hold')

    def test_query_must_be_centered_and_stable_and_forecast_must_remain_aligned(self):
        for frames in ([images(offset=-53, shift=7)]*2, [self.query, recovered()]):
            self.rows = self.case.records(frames)
            self.report, self.current = self.case.window(self.rows, frames)
            self.assertEqual(self.compare({WRIST: [self.good]*2})['reason'], 'visibility_start_unverified')
        frames = [images(offset=-53, shift=-1)]*2
        self.rows = self.case.records(frames)
        self.report, self.current = self.case.window(self.rows, frames)
        for f in self.good[1]:
            f['nx'] += 2
        self.assertEqual(self.compare({WRIST: [self.good]*2})['candidates'][WRIST]['reason'],
                         'projected_recovery_unverified')

    def test_replay_separates_visibility_from_correction_and_checks_evidence(self):
        plan = dict(responsePolicy=dict(sha256='a'*64), profiles=self.case.profiles, gripperBootId='camera',
                    maxAge=.69, maxSkew=.69, minDispatchVisualReserve=.4)
        plan['profiles'][WRIST]['shoulderRangeDeg'] = [90, 100]
        angle = 95.
        self.rows[0]['nearFrameId'] = 'camera:100'
        for i, row in enumerate(self.admission):
            row.update(frameId=f'pre:{i}', nearFrameId=f'near:{i}')
        end = self.case.records([recovered()]*2)
        for row in end:
            row['candidateVerifiedOffAt'] += 2
            row['decidedAt'] += 2
            for clock in ('extClock', 'nearClock'):
                row[clock] = {k: v+2 for k, v in row[clock].items()}

        def capture(path, *args):
            if path.name == 'query':
                return plan, self.case.policy, self.rows, [], {}, False
            action = dict(actionLabel=WRIST, commandId=path.name,
                          startPoseChecks=[dict(shoulderDeg=angle)],
                          admissionPairs=[[r['frameId'], r['nearFrameId']] for r in self.admission],
                          action=dict(request=dict(motor=2), startHostBounds=dict(earliest=10.4),
                                      record=dict(state='completed'), outputOffHostBounds=dict(latest=11.4)))
            return plan, self.case.policy, self.admission+end, [action], {}, False

        def raw(path, plan, bindings, row):
            pair = self.query if path.name == 'query' else self.start if row in self.admission else recovered()
            return *pair, dict(side=path.name+row['frameId'], near=path.name+row['nearFrameId'])

        self.enterContext(patch('learning.close_transition_replay._capture', side_effect=capture))
        self.enterContext(patch('learning.close_transition_replay.images', side_effect=raw))
        refs = [('first', 'a', 'before', 'after'), ('second', 'b', 'before', 'after')]

        def replay():
            return replay_close_transition(Path('query'), compare_approach=True, setup='target',
                                           references=refs, reference_journal=Path('journal'))

        report = replay()
        self.assertEqual(report['visibilityComparison']['selected'], WRIST)
        self.assertEqual(report['approachComparison']['nextChoice']['action'], 'hold')
        self.assertFalse(report['approachToCloseVerified'] or report['controlEligible'])
        angle = 105.
        with self.assertRaisesRegex(ValueError, 'invalid_visibility_pose'):
            replay()
        angle = 95.
        end[0]['motionDecision'] = 'cancel'
        with self.assertRaisesRegex(ValueError, 'invalid_visibility_endpoint'):
            replay()
        del end[0]['motionDecision']
        for row in end:
            row['eligibleActions'] = [WRIST, WRIST]
        with self.assertRaisesRegex(ValueError, 'invalid_approach_menu'):
            replay()
        for row in end:
            row['eligibleActions'] = list(plan['profiles'])
        end[0]['features'] = dict(end[0]['features'], sx=0)
        with self.assertRaisesRegex(ValueError, 'invalid_visibility_endpoint'):
            replay()
        end[0]['features'] = deepcopy(end[1]['features'])
        refs[-1] = ('first', 'b', 'before', 'after')
        with self.assertRaisesRegex(ValueError, 'unsupported_reference'):
            replay()

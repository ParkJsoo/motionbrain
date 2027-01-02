"""오프라인 후보 비교. 기존 접근 투표와 실제 닫기 판정을 변경하지 않는다."""
from copy import deepcopy
from pathlib import Path
import unittest
from unittest.mock import patch

from learning.close_goal import compare_goal, select_after_approach
from learning.close_observation import observe_close
from learning.close_transition import evaluate_window
from learning.close_transition_replay import replay_close_transition
from tests.test_close_observation import approach, images, table
from tests.test_close_transition import samples


WRIST, ELBOW = 'wrist/up', 'elbow/up'


def pulse(motor, pwm):
    return dict(command=dict(kind='pulse', motor=motor, pwm=pwm, durationMs=1000, percent=0, targetDegrees=0))


def raised(shift, offset=-44):
    # 집게만 4px 올리고 물체는 원래 자리에 그린다.
    side, near = images(shift=shift, offset=offset, rise=4)
    side.paste((180, 180, 180), (900, 646, 954, 650))
    side.paste((240, 20, 100), (900, 826, 954, 830))
    return side, near


class GoalTest(unittest.TestCase):
    def setUp(self):
        self.policy = approach()
        self.profiles = {WRIST: pulse(2, 178), ELBOW: pulse(3, -178), 'base/right': pulse(5, -204)}
        for label in (WRIST, ELBOW):
            self.policy.responses[label].update(delta=[0, -4, 0, -3, 0], progressChannels=[1, 3])
        self.frames = [images(shift=7)]*2
        self.rows = self.records(self.frames)
        self.report, self.current = self.window(self.rows, self.frames)
        self.before = observe_close(self.policy, *images(shift=9), eligible=[WRIST])['features']
        self.after = observe_close(self.policy, *raised(2), eligible=[WRIST])['features']

    def records(self, frames, label=None):
        rows = samples(self.policy, frames)
        for row, pair in zip(rows, frames):
            menu = [label] if label else list(self.profiles)
            vote = self.policy.predict(*pair, eligible=menu)
            row.update(**vote, modelAction=vote['action'], eligibleActions=menu)
        return rows

    def window(self, rows, frames, at=10.4):
        return evaluate_window(self.policy, rows, frames, decision_at=at, max_age=.69, max_skew=.69,
                               dispatch_reserve=.4)

    def sample(self, **changes):
        return [self.before]*2, [dict(self.after, **changes)]*2

    def compare(self, references):
        return compare_goal(self.policy, self.profiles, self.rows[-1], self.report, self.current, references)

    def select(self, frames, references, *, corrected=False, at=10.4):
        rows = self.records(frames)
        report, current = self.window(rows, frames, at)
        comparison = select_after_approach(self.policy, self.profiles, rows, report, current, references,
                                           corrected=corrected)
        choice = comparison['nextChoice']
        self.assertFalse(choice['controlEligible'] or choice['trainingEligible'] or choice['evaluationEligible'])
        return comparison

    def test_close_review_requires_fresh_projection_even_with_satisfied_geometry(self):
        frames = [images(), images(shift=1)]
        ready = self.select(frames, {}, corrected=True)
        self.assertEqual((ready['selected'], ready['nextChoice']['action']), ('hold', 'review_close'))
        self.assertIsNone(ready['nextChoice']['label'])
        with patch('learning.open_grasp._pixels', side_effect=ValueError):
            missing = self.select(frames, {})
        self.assertEqual((missing['reason'], missing['nextChoice']['action']), ('window_blocked', 'hold'))
        self.assertEqual(self.select(frames, {}, at=11.)['nextChoice']['action'], 'hold')
        rows = self.records(frames)
        report, current = self.window(rows, frames)
        for pair in report['openProjection']['pairs']:
            pair['side'].update(threeColumn='unobserved', threeColumnPx=None)
        choice = select_after_approach(self.policy, self.profiles, rows, report, current, {})['nextChoice']
        self.assertEqual((choice['action'], choice['reason']), ('hold', 'close_projection_unverified'))
        for menu in ([WRIST, WRIST], {WRIST: False}):
            for row in rows:
                row['eligibleActions'] = menu
            with self.assertRaisesRegex(ValueError, 'invalid_approach_menu'):
                select_after_approach(self.policy, self.profiles, rows, report, current, {})

    def test_three_column_drift_vetoes_close_despite_stable_edge(self):
        frames = [images(offset=-51), images(offset=-51, shift=1)]
        frames[1][0].paste((180, 180, 180), (951, 732, 952, 736))
        result = self.select(frames, {})
        self.assertEqual(result['reason'], 'window_blocked')
        choice = result['nextChoice']
        self.assertEqual((choice['action'], choice['reason']), ('hold', 'inconsistent_projection'))

    def test_individual_nearby_reference_can_leave_residual_despite_shared_winner(self):
        # 12px 배치는 8px에서만 근접 자료다. 3px 개선 뒤에도 5px가 남는다.
        extra = ([observe_close(self.policy, *pair, eligible=[WRIST])['features']]*2
                 for pair in (images(shift=12), raised(9)))
        result = self.select([images(shift=7), images(shift=8)], {WRIST: [self.sample()]*2+[tuple(extra)]})
        self.assertEqual(result['pairChoices'], [WRIST, WRIST])
        self.assertFalse(any(result['candidates'][WRIST]['forecast']['worstDeficitsPx'].values()))
        self.assertEqual(result['nextChoice']['reason'], 'predicted_residual')

    def test_one_correction_needs_full_predicted_alignment_and_a_measured_bracket(self):
        good = [self.sample()]*2
        partial = [self.sample(nx=-7, contourDistances=[32, 46])]*2
        for refs, spent, reason in [({}, False, 'no_supported_improvement'),
                                    ({WRIST: good, ELBOW: good}, False, 'tie'),
                                    ({WRIST: partial}, False, 'predicted_residual'),
                                    ({WRIST: good}, True, 'correction_budget_spent')]:
            choice = self.select(self.frames, refs, corrected=spent)['nextChoice']
            self.assertEqual((choice['action'], choice['label'], choice['reason']), ('hold', None, reason))
        with patch('learning.open_grasp._pixels', side_effect=ValueError):
            result = self.select(self.frames, {WRIST: good})
        self.assertEqual((result['selected'], result['nextChoice']['action']), (WRIST, 'hold'))
        unobserved = self.select([images(offset=-53)]*2, {WRIST: good})['nextChoice']
        self.assertEqual((unobserved['action'], unobserved['reason']), ('hold', 'side_unobserved'))

    def test_rank_by_worst_gain_then_reobserve_without_promoting_close(self):
        old = deepcopy((self.rows, self.report, self.current))
        partial = self.sample(nx=-7, contourDistances=[32, 46])
        result = self.compare({WRIST: [self.sample(), self.sample()], ELBOW: [self.sample(), partial]})
        self.assertEqual(result['selected'], WRIST)
        self.assertFalse(result['controlEligible'] or result['trainingEligible'])
        self.assertEqual(result['candidates'][ELBOW]['reason'], 'improves')
        self.assertEqual(result['candidates']['base/right']['reason'], 'lateral_excluded')
        self.assertEqual(result['candidates'][WRIST]['forecast']['minGainPx'], 6.75)
        self.assertEqual((self.rows, self.report, self.current), old)
        self.assertEqual(self.report['state'], 'hold')
        frames = [raised(2)]*2
        rows = self.records(frames)
        report, current = self.window(rows, frames)
        result = compare_goal(self.policy, self.profiles, rows[-1], report, current, {})
        self.assertEqual((report['state'], result['selected'], result['reason']),
                         ('geometry_only', 'hold', 'geometry_satisfied'))

    def test_no_extrapolation_and_command_only_includes_distant_setups(self):
        far = ([dict(self.before, nx=1, contourDistances=[40, 38])]*2,
               [dict(self.after, nx=-12, contourDistances=[27, 51])]*2)
        for samples_, expected in [([], 'no_reference'), ([self.sample(), far], 'insufficient_support'),
                                   ([self.sample(), self.sample(sy=69)], 'observed_direction_unverified')]:
            result = self.compare({WRIST: samples_})
            self.assertEqual(result['selected'], 'hold')
            self.assertEqual(result['candidates'][WRIST]['reason'], expected)
        result = self.compare({WRIST: [self.sample(), self.sample(), far]})
        self.assertEqual(result['selected'], WRIST)
        candidate = result['candidates'][WRIST]
        self.assertEqual((candidate['referenceCount'], candidate['nearbyCount']), (3, 2))
        self.assertIn('insufficient_gain', candidate['commandOnly']['blockers'])

    def test_one_bad_combination_vetoes_mean_and_ties_prefer_stop(self):
        good = self.sample()
        self.assertEqual(self.compare({WRIST: [good]*2, ELBOW: [good]*2})['reason'], 'tie')
        for change, reason in [(dict(edgeOverlapDepth=[10]*3), 'projected_geometry_lost'),
                               (dict(gap=135), 'projected_gap_changed'),
                               (dict(sx=26), 'deficit_increased'),
                               (dict(ny=47), 'projected_profile_lost'),
                               (dict(nx=-8, contourDistances=[31, 47]), 'insufficient_gain')]:
            mixed = ([self.before]*2, [self.after, dict(self.after, **change)])
            result = self.compare({WRIST: [good, mixed]})
            self.assertEqual(result['selected'], 'hold')
            self.assertIn(reason, result['candidates'][WRIST]['forecast']['blockers'])

    def test_individually_valid_depth_spreads_do_not_authorize_their_sum(self):
        self.current = [dict(f, distalDepth=[82, 84, 86], edgeOverlapDepth=[83, 85, 87]) for f in self.current]
        sample = ([dict(self.before, distalDepth=[84]*3, edgeOverlapDepth=[85]*3)]*2,
                  [dict(self.after, distalDepth=[78, 80, 82], edgeOverlapDepth=[79]*3)]*2)
        result = self.compare({WRIST: [sample]*2})
        self.assertEqual(result['selected'], 'hold')
        self.assertIn('projected_geometry_lost', result['candidates'][WRIST]['forecast']['blockers'])

    def test_projected_overlap_cannot_extend_beyond_the_same_jaw(self):
        sample = ([dict(self.before, edgeOverlapDepth=[82]*3)]*2, [self.after]*2)
        result = self.compare({WRIST: [sample]*2})
        self.assertEqual(result['selected'], 'hold')
        self.assertIn('projected_geometry_lost', result['candidates'][WRIST]['forecast']['blockers'])

    def test_side_boundary_needs_measurable_change_and_both_frames(self):
        for shift, expected in [(2, 'hold'), (3, WRIST)]:
            frames = [images(offset=-52)]*2
            rows = self.records(frames)
            report, current = self.window(rows, frames)
            self.assertEqual(report['blockers'], ['side_edge_clearance'])
            f = current[0]
            end = observe_close(self.policy, *raised(0, offset=-52+shift), eligible=[WRIST])['features']
            self.assertEqual(f['sx']-end['sx'], shift)
            sample = (current, [end]*2)
            result = compare_goal(self.policy, self.profiles, rows[-1], report, current, {WRIST: [sample]*2})
            self.assertEqual(result['selected'], expected)
            choice = self.select(frames, {WRIST: [sample]*2})['nextChoice']
            self.assertEqual(choice['action'], 'correct' if shift == 3 else 'hold')
        # 물체만 오른쪽으로 3px 이동해 상대 오차가 줄어든 경우.
        shifted = dict(sample[1][0], sideBox=[903, 650, 54, 180])
        result = compare_goal(self.policy, self.profiles, rows[-1], report, current,
                              {WRIST: [sample, (current, [shifted]*2)]})
        self.assertEqual(result['selected'], 'hold')
        self.assertEqual(result['candidates'][WRIST]['reason'], 'side_progress_unverified')

    def test_margin_gain_without_direct_face_vetoes_winner_and_keeps_all_references(self):
        # 좌표상 3px 개선돼도 실제 면은 두 열만 남는 경우를 포함한다.
        frames = [images(offset=-52)]*2
        rows = self.records(frames)
        report, current = self.window(rows, frames)
        good = observe_close(self.policy, *raised(0, offset=-49), eligible=[WRIST])['features']
        pair = raised(0, offset=-49)
        pair[0].paste((70, 70, 70), (949, 696, 952, 732))
        thin = observe_close(self.policy, *pair, eligible=[WRIST])['features']
        self.assertEqual((thin['sx'], thin['edgeOverlapDepth']), (good['sx'], good['edgeOverlapDepth']))
        self.assertEqual(thin['sideProjectionProfile']['widthPx'], [2, 5, 5])
        self.assertIsNone(thin['sideOverlapDepth'])
        for bad in (thin, dict(good, sideProjectionProfile=None),
                    dict(good, sideProjectionProfile=dict(good['sideProjectionProfile'], widthPx=[3, 2, 3]))):
            refs = {WRIST: [(current, [good, good])]*2 + [(current, [good, bad])]}
            result = compare_goal(self.policy, self.profiles, rows[-1], report, current, refs)
            vote = result['candidates'][WRIST]
            self.assertEqual((vote['referenceCount'], vote['nearbyCount'], vote['supportedEndCount']), (3, 3, 2))
            self.assertFalse(vote['commandOnly']['blockers'] or vote['forecast']['blockers'])
            self.assertEqual((result['selected'], result['reason']), ('hold', 'correction_side_support_unverified'))
            self.assertEqual(self.select(frames, refs)['nextChoice']['action'], 'hold')

    def test_unverified_winner_cannot_promote_runner_up(self):
        partial = self.sample(nx=-7, contourDistances=[32, 46])
        result = self.compare({WRIST: [self.sample(sideProjectionProfile=None)]*2, ELBOW: [partial]*2})
        self.assertEqual(result['candidates'][ELBOW]['reason'], 'improves')
        self.assertEqual((result['selected'], result['reason']), ('hold', 'correction_side_support_unverified'))

    def test_window_and_menu_veto_before_comparison(self):
        for frames, at in [(self.frames, 11.), ([images(offset=-53)]*2, 10.4),
                           ([images(shift=7), images(shift=3)], 10.4)]:
            rows = self.records(frames)
            report, current = self.window(rows, frames, at)
            result = compare_goal(self.policy, self.profiles, rows[-1], report, current, {WRIST: [self.sample()]*2})
            self.assertEqual((result['reason'], result['candidates']), ('window_blocked', {}))
        self.assertEqual(compare_goal(table(), {}, {}, dict(referenceBound=True), [], {})['reason'], 'standalone_close')
        self.rows[-1]['eligibleActions'] = ['gripper/close']
        with self.assertRaisesRegex(ValueError, 'invalid_approach_menu'):
            self.compare({})


class ReferenceTest(unittest.TestCase):
    def setUp(self):
        case = GoalTest()
        case.setUp()
        self.plan = dict(responsePolicy=dict(sha256='a'*64), profiles=case.profiles, gripperBootId='camera', maxAge=.69,
                         maxSkew=.69, minDispatchVisualReserve=.4)
        before, after = images(shift=9), raised(2)
        admission = case.records([before]*2, WRIST)
        self.assertEqual(admission[-1]['action'], WRIST)
        for i, row in enumerate(admission):
            row.update(frameId=f'pre:{i}', nearFrameId=f'near:{i}')
        end = case.records([after]*2)
        for row in end:
            row['candidateVerifiedOffAt'] += 2
            row['decidedAt'] += 2
            for clock in ('extClock', 'nearClock'):
                row[clock] = {k: v+2 for k, v in row[clock].items()}
        self.refs = [('first', 'a', 'before', 'after'), ('second', 'b', 'before', 'after')]
        self.copy_hash = False
        self.first = case.rows[0]
        self.first['nearFrameId'] = 'camera:100'
        self.source = deepcopy(self.plan)

        def capture(path, *args):
            if path.name == 'query':
                return self.plan, case.policy, case.rows, [], {}, False
            action = dict(actionLabel=WRIST, commandId=path.name,
                          admissionPairs=[[row['frameId'], row['nearFrameId']] for row in admission],
                          action=dict(request=dict(motor=2), startHostBounds=dict(earliest=10.4),
                                      record=dict(state='completed'), outputOffHostBounds=dict(latest=11.4)))
            return self.source, case.policy, admission+end, [action], {}, False

        def raw(path, plan, bindings, row):
            prefix = 'query' if self.copy_hash else path.name
            pair = case.frames[0] if path.name == 'query' else before if row in admission else after
            return *pair, dict(side=prefix+row['frameId'], near=prefix+row['nearFrameId'])

        self.enterContext(patch('learning.close_transition_replay._capture', side_effect=capture))
        self.enterContext(patch('learning.close_transition_replay.images', side_effect=raw))

    def replay(self):
        return replay_close_transition(Path('query'), compare_approach=True, setup='target',
                                       references=self.refs, reference_journal=Path('journal'))

    def test_verified_window_adapter_and_no_option_keeps_legacy_report(self):
        original = replay_close_transition(Path('query'))
        report = self.replay()
        comparison = report.pop('approachComparison')
        self.assertEqual(comparison['selected'], WRIST)
        self.assertEqual(comparison['pairChoices'], [WRIST, WRIST])
        choice = comparison['nextChoice']
        self.assertEqual((choice['action'], choice['label'], choice['controlEligible']), ('correct', WRIST, False))
        self.assertEqual(report, original)

    def test_changed_pulse_reused_image_and_setup_or_session_rejected(self):
        self.source['profiles'][WRIST]['command']['durationMs'] += 1
        with self.assertRaisesRegex(ValueError, 'reference_policy_mismatch'):
            self.replay()
        self.source = self.plan
        self.first['nearFrameId'] = 'camera:0'
        with self.assertRaisesRegex(ValueError, 'reference_not_prior'):
            self.replay()
        self.first['nearFrameId'] = 'camera:100'
        self.copy_hash = True
        with self.assertRaisesRegex(ValueError, 'reused_image'):
            self.replay()
        self.copy_hash = False
        for group, path in [('first', 'b'), ('second', 'a'), ('target', 'b'), ('second', 'query')]:
            self.refs[1] = (group, path, 'before', 'after')
            with self.assertRaises(ValueError):
                self.replay()

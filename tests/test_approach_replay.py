import hashlib
import io
import json
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
from unittest.mock import patch

from learning.approach_replay import lateral_offsets, replay_approach
from learning.relative_response_policy import RelativeResponsePolicy
from learning.sequence_approach import SequenceApproachPolicy
from tests.test_relative_response_policy import artifact, features
from tools import run_dual_view_policy as runner


class LateralOffsetsTest(unittest.TestCase):
    def setUp(self):
        self.policy = SequenceApproachPolicy(artifact(), approach_evaluation='close_coordinates')
        self.start = dict(features(nx=-5), leftMargin=35, rightMargin=35)

    def offsets(self, *starts, left=(25, 25), right=(20, 20)):
        return lateral_offsets(self.policy, starts, left_px=left, right_px=right)

    def test_both_orders_reach_center_but_only_one_stays_in_normal_view(self):
        self.policy.bounds[0, 2] = -.1
        out = self.offsets(self.start)
        self.assertFalse(out['controlEligible'] or out['trainingEligible'])
        self.assertEqual(out['viewDeltaPx'], [-7, 32])
        self.assertEqual(out['centerDeltaPx'], [1, 9])
        self.assertEqual(out['leftFirst']['firstNxPx'], [20, 20])
        self.assertEqual(out['leftFirst']['returnDeltaPx'], [-24, -16])
        self.assertTrue(out['leftFirst']['firstWithinView'])
        self.assertEqual(out['rightFirst']['firstNxPx'], [-25, -25])
        self.assertEqual(out['rightFirst']['returnDeltaPx'], [21, 29])
        self.assertFalse(out['rightFirst']['firstWithinView'])
        for path in (out['leftFirst'], out['rightFirst']):
            self.assertEqual(path['finalNxPx'], [0, 0])
            self.assertTrue(path['finalCentered'] and path['finalWithinView'])
            self.assertFalse(path['firstCentered'])

    def test_direct_and_return_use_all_endpoints_and_jaw_margins(self):
        other = dict(self.start, nx=-6, rightMargin=27)
        out = self.offsets(self.start, other, left=(23, 25), right=(18, 22))
        self.assertFalse(out['leftFirst']['firstWithinView'])
        self.assertEqual(out['leftFirst']['returnDeltaPx'], [-21, -16])
        self.assertEqual(out['leftFirst']['finalNxPx'], [-5, 2])
        self.assertFalse(out['leftFirst']['finalCentered'])
        direct = self.offsets(self.start, other, left=(2, 9), right=(40, 42))
        self.assertTrue(direct['leftFirst']['firstCentered'])
        self.assertFalse(direct['leftFirst']['finalWithinView'])
        self.assertEqual(direct['centerDeltaPx'], [2, 9])
        self.assertIsNone(self.offsets(self.start, left=(16, 25))['leftFirst']['returnDeltaPx'])
        self.assertIsNone(self.offsets(self.start, left=(.1, .5))['leftFirst']['returnDeltaPx'])

    def test_unusable_inputs(self):
        for bad in (dict(nx=float('nan')), dict(sy=-34), dict(distalDepth=[-2, 0, -1]),
                    dict(leftMargin=2), dict(ny=200), dict(gap=0)):
            with self.assertRaisesRegex(ValueError, 'invalid_lateral_scene'):
                self.offsets(self.start, dict(self.start, **bad))
        for interval in ((0, 1), (-1, 2), (3, 2), (1, float('inf')), (True, 2)):
            with self.assertRaisesRegex(ValueError, 'invalid_lateral_displacement'):
                self.offsets(self.start, right=interval)


class ApproachReplayTest(unittest.TestCase):
    def setUp(self):
        self.data = artifact()
        self.data['responses']['elbow/down']['delta'] = [0, 22, 0, 1, 0]
        self.data['responses']['wrist/down']['delta'] = [6, 29, 0, 12, 0]
        self.policy = RelativeResponsePolicy(self.data, approach_evaluation='close_coordinates')
        self.menu = ['elbow/down', 'wrist/down']
        self.plan = dict(maxAge=.69, maxSkew=.69, gripperBootId='near', poseAwareCandidates=True,
                         profiles={a: {} for a in self.menu})
        self.state = features(sx=20, sy=-18, nx=2, ny=42, gap=133)

    def rows(self, *states):
        rows = []
        previous = None
        for i, f in enumerate(states):
            t = 1. + .2*i
            clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.02)
            label = self.policy.decide(f, eligible=self.menu)['action']
            current = dict(frameId=f'side:{i}', nearFrameId=f'near:{i}', extClock=clock, nearClock=clock,
                           action=label, candidateVerifiedOffAt=.5, activeCommandId=None, closeCommandId=None)
            rows.append(dict(current, previousPair=previous, features=f, modelAction=label,
                             eligibleActions=self.menu, decidedAt=t+.04))
            previous = current
        return rows

    def replay(self, rows, excluded=None):
        return replay_approach(self.plan, self.policy, rows, session='side', excluded=excluded)

    def test_exclusion_changes_only_start_not_feedback_or_source(self):
        rows = self.rows(self.state, self.state)
        original = json.dumps(rows)
        self.assertEqual(self.replay(rows)['disagreementCounts'], {'0': 1})
        result = self.replay(rows, 'elbow/down')
        self.assertEqual(result['disagreementCounts'], {'2': 1})
        self.assertEqual(result['windows'][0]['start'], 'wrist/down')
        self.assertEqual([x['action'] for x in result['windows'][0]['feedback']], ['elbow/down']*2)
        self.assertEqual(json.dumps(rows), original)
        with self.assertRaisesRegex(ValueError, 'invalid_replay_exclusion'):
            self.replay(rows, 'gripper/close')

    def test_mixed_pair_is_distinct_from_persistent_disagreement(self):
        rows = self.rows(self.state, features())
        self.assertEqual(self.replay(rows)['skipped'], {'start_changed': 1})
        self.assertEqual(self.replay(rows, 'elbow/down')['disagreementCounts'], {'1': 1})

    def test_v1_tracking_history_matches_the_vote_seen_by_the_controller(self):
        tracked = dict(self.state, sideTracking='paired_markers')
        rows = self.rows(tracked, tracked)
        prior = rows[1]['previousPair']
        for altered in (None, dict(sideTracking='single_marker_wrist_contour')):
            prior['features'] = altered
            with self.assertRaisesRegex(ValueError, 'broken_observation_history'):
                self.replay(rows)
        prior['features'] = dict(sideTracking=tracked['sideTracking'])
        self.assertEqual(self.replay(rows)['compared'], 1)
        rows[1]['features'] = dict(tracked, sideTracking='single_marker_wrist_contour')
        self.assertEqual(self.replay(rows)['skipped'], {'ineligible_pair': 1})

    def test_hold_or_missing_features_do_not_count_as_agreement(self):
        hold = features(sx=6, sy=32, ny=18)
        rows = self.rows(hold, hold, hold)
        rows[-1]['features'] = None
        result = self.replay(rows)
        self.assertEqual(result['compared'], 0)
        self.assertEqual(result['skipped'], {'missing_features': 1, 'not_approach': 1})

    def test_epoch_motion_and_timing_boundaries(self):
        for change, reason in [
                (dict(candidateVerifiedOffAt=1.1), 'no_common_off_observation'),
                (dict(activeCommandId='cmd'), 'active_or_postclose'),
                (dict(closeCommandId='close'), 'active_or_postclose'),
                (dict(decidedAt=2.), 'invalid_observation_time'),
                (dict(decidedAt=1.72), 'ineligible_pair'),
                (dict(decidedAt=1.52), 'insufficient_reserve')]:
            with self.subTest(reason=reason):
                self.plan['minDispatchVisualReserve'] = .4
                rows = self.rows(self.state, self.state)
                rows[1].update(change)
                self.assertEqual(self.replay(rows)['skipped'], {reason: 1})

    def test_reject_changed_source_or_mismatched_prediction(self):
        for change in [dict(nearFrameId='near:0'), dict(nearFrameId='near:00'), dict(frameId='other:1'),
                       dict(modelAction='hold'), dict(eligibleActions=['elbow/up']),
                       dict(eligibleActions=['elbow/down']), dict(previousPair=None)]:
            with self.subTest(change=change):
                rows = self.rows(self.state, self.state)
                rows[-1].update(change)
                with self.assertRaises(ValueError):
                    self.replay(rows)
        rows = self.rows(self.state, self.state, self.state)
        with self.assertRaisesRegex(ValueError, 'broken_observation_history'):
            self.replay(rows[::2])

    def test_reject_out_of_order_camera_even_with_matching_history(self):
        for key in ('frameId', 'nearFrameId'):
            rows = self.rows(self.state, self.state)
            rows[0][key] = rows[1]['previousPair'][key] = rows[0][key].replace(':0', ':2')
            with self.assertRaisesRegex(ValueError, 'unordered_or_foreign_frame'):
                self.replay(rows)

    def test_cleared_motion_slot_requires_new_off_evidence(self):
        rows = self.rows(*([self.state]*5))
        rows[0]['activeCommandId'] = rows[1]['previousPair']['activeCommandId'] = 'moving'
        rows[3]['candidateVerifiedOffAt'] = rows[4]['previousPair']['candidateVerifiedOffAt'] = 1.5
        rows[4]['candidateVerifiedOffAt'] = 1.5
        result = self.replay(rows)
        self.assertEqual(result['skipped'], {'active_or_postclose': 1, 'await_new_off_confirmation': 1,
                                             'no_common_off_observation': 1})
        self.assertEqual(result['compared'], 1)
        self.assertEqual(result['windows'][-1]['disagreements'], 0)

    def test_cli_replays_saved_plan_without_device_or_capture(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)/'side'
            root.mkdir()
            for label in self.menu:
                self.data['responses'][label]['command'] = self.plan['profiles'][label]['command'] = {}
            model = root/'model.json'
            model.write_text(json.dumps(self.data))
            self.plan.update(external=dict(viewConfigurationId=self.policy.view_id),
                             responsePolicy=dict(approachEvaluation='close_coordinates', artifact=str(model),
                                                 sha256=hashlib.sha256(model.read_bytes()).hexdigest()))
            plan = root/'plan.json'
            plan.write_text(json.dumps(self.plan))
            log = root/'decisions.jsonl'
            log.write_text(''.join(json.dumps(row)+'\n' for row in self.rows(self.state, self.state)))
            args = ['--plan', str(plan), '--replay-approach']
            with patch.object(runner, 'BoundedActionHTTP', side_effect=AssertionError), \
                    patch.object(runner, 'capture_parent', side_effect=AssertionError), \
                    redirect_stdout(io.StringIO()) as output:
                self.assertEqual(runner.main(args), 0)
            report = json.loads(output.getvalue())
            self.assertEqual(report['decisionsSha256'], hashlib.sha256(log.read_bytes()).hexdigest())
            self.assertEqual(report['compared'], 1)
            model.write_text('{}')
            with self.assertRaisesRegex(ValueError, 'digest_changed'):
                runner.main(args)
            for conflict in ('--observe', '--execute'):
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    runner.main(args+[conflict])
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                runner.main(['--plan', str(plan), '--execute', '--replay-exclude', 'elbow/down'])

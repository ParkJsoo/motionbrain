"""같은 시간표와 합성 정착 관측을 써서 실제 선택·재검사·제동을 연결한다."""
from copy import deepcopy
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from learning.approach_outcome import preflight
from learning.approach_references import context_key
from learning.approach_selection import prepare_approach
from learning.dual_view_capture import _previous_vote, load_policy, response_vote
from learning.dual_view_policy import PoseRejected, _VisualStep, stable_sequence_pair
from tests import test_approach_contracts as contracts
from tests.test_approach_prediction import pair
from tests.test_approach_selection import attempt
from tests.test_sequence_approach import scene
from tests.test_v2_execution import PLAN
from tools.run_dual_view_policy import live_catalog

POSE = dict(session='f'*32, angle=220.)


def samples(plan, label, f, delta, offset=0, angle=220.):
    rows = []
    for i in range(6):
        start = dict(f, sy=f['sy'] - (20 if i >= 3 else 0))
        end = dict(start, **{k: start[k]+d*(2 if i >= 3 else 1) for k, d in delta.items()})
        seq = offset+i
        before = [pair(label, seq, 1+j*.1, j, start) for j in range(2)]
        after = [pair('hold', seq, 5+j*.1, j+2, end) for j in range(2)]
        for window in (before, after):
            window[1]['candidateVerifiedOffAt'] = window[0]['candidateVerifiedOffAt']
        rows.append(dict(trajectory=str(seq), context=context_key(plan, label, angle),
                         command=plan['profiles'][label]['command'], before=before, after=after,
                         dispatchAt=1.2, offAt=3.))
    return rows


class OutcomeTest(unittest.TestCase):
    def setUp(self):
        fixture = contracts.ApproachContracts()
        self.addCleanup(fixture.doCleanups)
        fixture.setUp()
        self.ref = fixture.ref
        self.f = dict(scene(sy=-130, ny=25), sideTracking='paired_markers')

    def plan(self, v=4, history=()):
        base = dict(PLAN, responsePolicy=self.ref, external=dict(viewConfigurationId=contracts.LEGACY_SIDE_VIEW),
                    jointTiming=contracts.TIMINGS[v], profiles=contracts.profiles(v), scene='bench',
                    gripperBootId='a'*32, captureStorage='local', overlapPoseWithCapture=True,
                    maxActions=1 if v in (8, 10) else 3)
        return prepare_approach(base, history, references=[])

    def policy(self, plan, rows):
        with patch('learning.approach_references.load_rows', return_value=rows):
            return load_policy(plan)

    def test_outcome_ranks_only_admissible_directions_and_preserves_motion_feedback(self):
        plan = self.plan()
        rows = samples(plan, 'elbow/down', self.f, dict(sy=6)) + samples(
            plan, 'wrist/down', self.f, dict(sy=14), 10)
        p = self.policy(plan, rows)
        ordinary = load_policy(plan, landmarks_only=True)
        self.assertEqual(ordinary.decide(self.f, eligible=p.labels)['action'], 'elbow/down')
        vote = p.decide(self.f, eligible=p.labels, motion_pose=POSE)
        self.assertEqual(vote['action'], 'wrist/down')
        self.assertEqual(vote['motionEstimate']['command'], plan['profiles']['wrist/down']['command'])
        self.assertGreater(vote['predictedGainsPx']['wrist/down'], vote['predictedGainsPx']['elbow/down'])
        self.assertEqual(p.decide(self.f, eligible=['elbow/down'], motion_pose=POSE)['action'], 'elbow/down')
        self.assertEqual(p.decide(self.f, eligible=p.labels)['action'], 'hold')
        for change in (dict(angle=220.1), dict(session='0'*32)):
            self.assertEqual(p.decide(self.f, eligible=p.labels, motion_pose=dict(POSE, **change))['action'], 'hold')
        with patch.object(p.motion, 'select', side_effect=AssertionError):
            active = dict(label='wrist/down', startFeatures=self.f)
            self.assertEqual(p.decide(self.f, active_action=active)['motionDecision'], 'continue')
            self.assertEqual(p.decide(dict(self.f, sy=-145), active_action=active)['reason'], 'visual_motion_reversed')
            self.assertEqual(p.decide(dict(self.f, leftMargin=2), eligible=p.labels)['action'], 'hold')
        catalog = live_catalog(plan, plan['profiles'], policy=p)
        self.assertNotIn('wrist/down', preflight(catalog)[1])
        self.assertIn('base/left', preflight(catalog)[1])
        with self.assertRaisesRegex(ValueError, 'prediction_policy_required'):
            live_catalog(plan, plan['profiles'], policy=ordinary)

    def test_uncertainty_ties_and_interrupted_directions_do_not_dispatch(self):
        for history, wrist, elbow, expected in (
                ([], 10, 10, 'motion_prediction_tied'),
                ([], -10, -10, 'motion_prediction_unverified'),
                ([attempt('elbow/down')], -10, 40, 'motion_prediction_unverified')):
            plan = self.plan(history=history)
            p = self.policy(plan, samples(plan, 'wrist/down', self.f, dict(sy=wrist)) +
                            samples(plan, 'elbow/down', self.f, dict(sy=elbow), 10))
            vote = p.decide(self.f, eligible=p.labels, motion_pose=POSE)
            self.assertEqual((vote['action'], vote['reason']), ('hold', expected))
            if history:
                self.assertNotIn('elbow/down', vote['predictionHolds'])

    def test_each_profile_preserves_its_veto_and_requires_evidence(self):
        for version in contracts.TIMINGS:
            with self.subTest(version=version):
                plan = self.plan(version)
                p = load_policy(plan)
                catalog = live_catalog(plan, plan['profiles'], policy=p)
                self.assertEqual(set(preflight(catalog)[1]), set(plan['profiles']))
                f = (contracts.near(21, 10, -5., 23, 30, 63) if version in (8, 9)
                     else contracts.edge(30) if version == 10 else contracts.near(39, 22, -5.5, 38, 49, 75))
                pose = dict(POSE, angle={8: 218.32, 9: 217.62}.get(version, 220.))
                vote = p.decide(f, eligible=p.labels, motion_pose=pose)
                self.assertEqual(vote['action'], 'hold')
                self.assertEqual(vote['reason'], 'preemptive_reference_missing' if version == 10
                                 else 'motion_prediction_unverified')
                self.assertEqual(p.decide(dict(f, distalDepth=None), eligible=p.labels,
                                          motion_pose=pose)['reason'], 'approach_depth_unverified')
        with self.assertRaisesRegex(ValueError, 'round_trip_required'):
            load_policy(dict(self.plan(10), motionReferences=[{}]))
        with self.assertRaisesRegex(ValueError, 'invalid_motion_approach'):
            load_policy(dict(self.plan(), motionReferences=None))

    def test_same_two_observations_and_pose_must_bind_the_exact_submission(self):
        plan = self.plan()
        p = self.policy(plan, samples(plan, 'wrist/down', self.f, dict(sy=11)))
        catalog = live_catalog(plan, plan['profiles'], policy=p)
        candidates = dict(POSE, labels=p.labels, after=1.)
        with patch.object(p, 'observe', return_value=self.f):
            vote = response_vote(p, None, None, 2., None, None, candidates=candidates)
        vote.update(frameId='s:1', nearFrameId='n:1', extClock={}, nearClock={})
        first = _previous_vote(vote, measure_m3=False, session=POSE['session'], response=True,
                               sequence_v2=True, candidates=True, agreement=False)
        self.assertTrue(stable_sequence_pair(catalog, first, vote))
        for key in ('pose', 'command', 'context', 'gainPx'):
            bad = deepcopy(first)
            bad['motionEstimate'][key] = None
            self.assertFalse(stable_sequence_pair(catalog, bad, vote))
        request = dict(plan['profiles']['wrist/down']['command'], commandId='id', bootId='boot')
        step = SimpleNamespace(catalog=catalog, request=request, boot='boot', cid='id', starting_angle=220.,
                               _stable_pair=lambda a,b: stable_sequence_pair(catalog,a,b), selected_scene=vote,
                               timing={}, pose_checks=[dict(shoulderDeg=220.)], _v2_progress_error=lambda _: None)
        _VisualStep._check_sequence_scene(step, (first, vote))
        step.pose_checks = [dict(shoulderDeg=219.7), dict(shoulderDeg=220.3)]
        with self.assertRaisesRegex(ValueError, 'approach_pose_changed'):
            _VisualStep._check_sequence_scene(step, (first, vote))
        step.pose_checks[0]['shoulderDeg'] = 220.
        request['pwm'] += 1
        with self.assertRaisesRegex(ValueError, 'prediction_command_changed'):
            _VisualStep._check_sequence_scene(step, (first, vote))

    def test_v9_target_switch_cannot_bypass_history(self):
        plan = self.plan(9)
        plan['approachSelection']['excluded'] = ['shoulder/down']
        catalog = live_catalog(plan, plan['profiles'])
        for angle in (217.62, 216.9):
            self.assertNotIn('shoulder/down', catalog.eligible_at(angle))
            with self.assertRaises(PoseRejected):
                catalog.request('shoulder/down', angle, 'c'*32, 'id')

    def test_replay_replaces_prediction_after_exclusion_and_binds_original(self):
        from learning.approach_replay import _compare
        plan = self.plan()
        p = self.policy(plan, samples(plan, 'elbow/down', self.f, dict(sy=6)) +
                        samples(plan, 'wrist/down', self.f, dict(sy=14), 10))
        votes = []
        for i in range(2):
            vote = pair('wrist/down', 20, 1.+i*.1, i, self.f)
            vote.update(p.decide(self.f, eligible=p.labels, motion_pose=POSE), candidateVerifiedOffAt=.9,
                        candidateShoulderDeg=220., eligibleActions=p.labels, frameId=POSE['session']+':'+str(i))
            votes.append(vote)
        with patch('learning.dual_view_policy.stable_sequence_pair', wraps=stable_sequence_pair) as checked:
            self.assertEqual(_compare(plan, p, *votes, 'wrist/down', None)['start'], 'elbow/down')
            for vote in checked.call_args.args[1:]:
                self.assertEqual(vote['motionEstimate']['command']['motor'], 3)
        votes[0]['motionEstimate']['command']['percent'] = False
        with self.assertRaisesRegex(ValueError, 'recorded_prediction_changed'):
            _compare(plan, p, *votes, None, None)

    def test_missing_references_never_open_a_device_or_start_recording(self):
        from contextlib import redirect_stdout
        from io import StringIO
        import json
        from pathlib import Path
        from learning.instruction_guard import APPROACH
        from tools import run_dual_view_policy as runner

        plan = dict(self.plan(), seconds=10, taskInstruction=APPROACH, helper=self.ref['artifact'],
                    helperSha256=self.ref['sha256'])
        path = Path(self.ref['artifact']).with_name('plan.json')
        for mode, reason in ((True, 'motion_prediction_unverified'), (False, 'prediction_policy_required')):
            if not mode:
                del plan['motionReferences']
            path.write_text(json.dumps(plan))
            with patch.object(runner, 'capture_parent') as capture, redirect_stdout(StringIO()) as log:
                self.assertEqual(runner.main(['--plan', str(path), '--execute']), 1)
            capture.assert_not_called()
            result = json.loads(log.getvalue())
            self.assertEqual(result['commissioned'], [])
            self.assertEqual(set(result['executionBlocked'].values()), {reason})

    def test_v9_first_and_second_targets_are_evaluated_separately(self):
        plan = self.plan(9)
        f = dict(contracts.near(22.5, 19, -5.01, 23, 39, 68), sideTracking='paired_markers')
        p = self.policy(plan, samples(plan, 'shoulder/down', f, dict(sy=6), angle=217.62))
        first = p.decide(f, eligible=p.labels, motion_pose=dict(POSE, angle=217.62))
        self.assertEqual(first['motionEstimate']['command']['targetDegrees'], 216.875)
        second = p.decide(f, eligible=['shoulder/down'], motion_pose=dict(POSE, angle=216.9))
        self.assertEqual(second['action'], 'hold')
        self.assertEqual(second['predictionHolds']['shoulder/down'], 'unseen_command_or_context')

    def test_stationary_legacy_observation_records_pose_for_new_policy(self):
        from tools.run_dual_view_policy import publish_observation_pose
        from tools.prepare_dual_view_approach import compare

        plan = self.plan(6)
        del plan['motionReferences'], plan['approachSelection']
        p = load_policy(plan)
        catalog = live_catalog(plan, plan['profiles'], policy=p)
        rows = []
        def publish(menu, boundary, *, angle):
            self.assertNotIn('shoulder/down', menu)
            for i in range(2):
                vote = pair('hold', 1, 1.+i*.1, i, self.f)
                vote.update(p.decide(self.f, eligible=menu), eligibleActions=menu,
                            candidateShoulderDeg=angle, candidateVerifiedOffAt=boundary)
                rows.append(vote)
        publish_observation_pose(catalog, 220., .9, publish)
        with patch('tools.prepare_dual_view_approach._capture', return_value=(plan,p,rows,[],{},False)), \
                patch('tools.prepare_dual_view_approach.images', side_effect=lambda *a: (
                    self.f, None, dict(side=a[-1]['frameId'],near=a[-1]['nearFrameId']))), \
                patch.object(type(p), 'observe', return_value=self.f):
            candidate, report = compare(SimpleNamespace(name='new'), {}, [], references=[])
        self.assertEqual(candidate['jointTiming'], plan['jointTiming'])
        self.assertEqual(report['observationPairs'], 2)
        plan = self.plan(10)
        del plan['motionReferences'], plan['approachSelection']
        binding = [{'folder': 'test'}]
        updated = prepare_approach(plan, [], references=[], round_trips=binding)
        self.assertEqual(updated['preemptiveReferences'], binding)
        self.assertEqual(updated['motionReferences'], [])

    def test_collection_is_separate_explicit_and_keeps_interrupted_actions_blocked(self):
        from contextlib import redirect_stdout, redirect_stderr
        from io import StringIO
        import json
        from pathlib import Path
        from learning.instruction_guard import APPROACH
        from learning.approach_selection import verify_history
        from tools import run_dual_view_policy as runner

        base = self.plan()
        del base['motionReferences'], base['approachSelection']
        base.update(maxActions=2, captureStorage='local', overlapPoseWithCapture=True, seconds=10,
                    taskInstruction=APPROACH, helper=self.ref['artifact'], helperSha256=self.ref['sha256'])
        history = [attempt('elbow/down')]
        plan = prepare_approach(base, history, collection=True)
        verify_history(plan, history)
        for source in (plan, self.plan()):
            with self.assertRaisesRegex(ValueError, 'unsupported_stream_plan'):
                live_catalog(dict(source, maxAge=.68), source['profiles'])
            self.assertTrue(live_catalog(source, source['profiles']).http_receipts)
        with self.assertRaisesRegex(ValueError, 'approach_exclusions_changed'):
            verify_history(plan, [])
        for changed in (dict(motionReferences=[]), dict(referenceCollection=1), dict(maxActions=3),
                        dict(overlapPoseWithCapture=False), dict(captureStorage='remote')):
            with self.assertRaises(ValueError):
                load_policy(dict(plan, **changed))
        with self.assertRaisesRegex(ValueError, 'approach_mode_conflict'):
            prepare_approach(plan, history, references=[])
        path = Path(self.ref['artifact']).with_name('collection.json')
        path.write_text(json.dumps(plan))
        args = ['--plan', str(path)]
        with patch.object(runner, 'capture_parent') as capture, redirect_stdout(StringIO()) as log:
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                runner.main(args+['--execute'])
            self.assertEqual(runner.main(args+['--collect-reference']), 0)
            with self.assertRaisesRegex(ValueError, 'execution_requires_confirmed'):
                runner.main(args+['--collect-reference', '--execute'])
        capture.assert_not_called()
        result = json.loads(log.getvalue().splitlines()[0])
        self.assertTrue(result['referenceCollection'])
        self.assertNotIn('elbow/down', result['commissioned'])
        self.assertIsNone(result['motionValidation'])

    def test_collection_pose_and_settlement_are_recorded_for_all_axes(self):
        from learning.dual_view_policy import _record_settlement
        for version in contracts.TIMINGS:
            base = self.plan(version)
            del base['motionReferences'], base['approachSelection']
            base.update(captureStorage='local', overlapPoseWithCapture=True, maxActions=3 if version == 9 else 1)
            plan = prepare_approach(base, [], collection=True)
            catalog = live_catalog(plan, plan['profiles'])
            self.assertFalse(catalog.predictive_approach)
            for label in plan['profiles']:
                self.assertTrue(_record_settlement(catalog, label))
            step = SimpleNamespace(catalog=catalog, timing={}, starting_angle=220., pose_checks=[],
                                   selected_scene={}, _stable_pair=lambda *_: True, _v2_progress_error=lambda _: None)
            vote = dict(candidateShoulderDeg=220.)
            _VisualStep._check_sequence_scene(step, (vote, vote))
            self.assertEqual(step.timing['candidateShoulderDeg'], 220.)
            with self.assertRaisesRegex(ValueError, 'approach_pose_changed'):
                _VisualStep._check_sequence_scene(step, (vote, {}))

    def test_clearance_combines_references_and_new_pose_before_and_after_motion(self):
        from learning.dual_view_policy import _clearance_pose
        current = SimpleNamespace(standard_approach=True)
        self.assertTrue(_clearance_pose(current, [220., 219.65, 219.98]))
        self.assertFalse(_clearance_pose(current, [220., 219.55, 219.65]))
        self.assertFalse(_clearance_pose(current, [220., float('nan')]))

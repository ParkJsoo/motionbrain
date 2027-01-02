"""V2 모의 실행에서 생성한 출력·영상·정지 기록을 단일 회차로 대조한다."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.dual_view_capture import _previous_vote
from learning.dual_view_policy import VisualControl
from learning.table_cycle_audit import _ReviewMismatch, _feedback, _review_options, audit_table_session
from tests import test_table_grip as grip, test_table_regrip as regrip
from tools.audit_pick_approaches import main


class TableCycleAuditTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)/('a'*32)
        self.root.mkdir()
        self.camera = 'b'*32
        run = grip.TableGripTest()
        self.assertEqual(run.cycle(grip.CLOSE, grip.held()), 'grasp_candidate')
        for i, row in enumerate(run.frames):
            row.update(frameId=f'{self.root.name}:{i}', nearFrameId=f'{self.camera}:{i}')
        self.rows = run.frames
        self.rows[0]['previousPair'] = None
        self.result, = run.rows
        self.check, = run.checks
        self.result.update(transitionOffSequence=5, dispatchAttempted=True, automaticRetry=False)
        self.result['action']['outputLog']['clockDomain'] = 'controller_boot_millis'
        self.result['action']['startHostBounds']['earliest'] = run.frames[1]['decidedAt']
        self.result['action']['outputOffHostBounds']['earliest'] = run.frames[1]['decidedAt']
        self.result['admissionPairs'] = [self.ids(i) for i in (0, 1)]
        for poll in self.result['motionFeedback']:
            poll['frames'] = self.ids(2 if poll['postAckPair'] else 1)
        self.check['frames'] = [self.ids(i) for i in (3, 4)]
        plan = dict(grip.plan(), gripperBootId=self.camera)
        (self.root/'plan.json').write_text(json.dumps(plan))

    def ids(self, i):
        return [self.rows[i][k] for k in ('frameId', 'nearFrameId')]

    def save(self, actions=None, *, pre=True):
        for name, rows in [('actions', [self.result] if actions is None else actions), ('decisions', self.rows)]:
            (self.root/f'{name}.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
        if pre:
            (self.root/'pre-lift.json').write_text(json.dumps(self.check))

    def test_candidate_is_not_lift_or_release(self):
        self.save()
        output = io.StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(['--table-session', str(self.root)]), 0)
        result = json.loads(output.getvalue())
        self.assertEqual(result['stages']['preLift'], 'lift_candidate_observed')
        self.assertEqual(result['stages']['approach'], 'unobserved')
        self.assertEqual(result['stages']['lift'], 'unobserved')
        self.assertEqual(result['firstStop'], dict(stage='lift', reason='return_path_unavailable'))
        self.assertEqual(result['missingProfiles'], ['lift', 'lower', 'release', 'retreat'])
        self.assertIsNone(result['fullCycleSuccesses'])
        self.assertFalse(result['controlEligible'] or result['evaluationComplete'] or result['trainingEligible'])

    def test_legacy_missing_verdict_and_explicit_hold(self):
        self.save(pre=False)
        result = audit_table_session(self.root)
        self.assertEqual(result['stages']['close'], 'output_off_observed')
        self.assertEqual(result['firstStop']['reason'], 'pre_lift_evidence_missing')
        self.check.update(state='hold', reason='grip_not_continuous')
        self.save()
        self.assertEqual(audit_table_session(self.root)['firstStop']['reason'], 'grip_not_continuous')

    def test_spliced_or_stale_candidate_rejected(self):
        original = self.check
        for changes in (dict(bootId='c'*32), dict(commandId='another'), dict(cursor=12),
                        dict(frames=[self.ids(4)]*2), dict(offAt=[100.,101.13]),
                        dict(offAt=[original['offAt'][0],102.]), dict(stoppedDegrees=[214.,215.]),
                        dict(controlEligible=True), dict(relativeShiftPx=5)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.check = dict(original, **changes)
                self.save()
                audit_table_session(self.root)

    def test_matching_angles_can_still_be_outside_the_table_pose(self):
        for angle in (-1., 360., 214.91):
            with self.subTest(angle=angle), self.assertRaisesRegex(ValueError, 'invalid_grasp_epoch'):
                self.check['stoppedDegrees'] = [angle, angle]
                self.save()
                audit_table_session(self.root)

    def test_table_pose_cannot_change_at_dispatch_or_opt_out_with_a_depth_flag(self):
        for pose in self.result['startPoseChecks']:
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                pose['shoulderDeg'] = 305.
                self.save()
                audit_table_session(self.root)
            pose['shoulderDeg'] = 214.5
        plan = json.loads((self.root/'plan.json').read_text())
        plan['tableGrip']['depthRoute'] = {}
        (self.root/'plan.json').write_text(json.dumps(plan))
        self.check['stoppedDegrees'] = [305., 305.]
        self.save()
        with self.assertRaisesRegex(ValueError, 'table_grip_contract_mismatch'):
            audit_table_session(self.root)

    def test_closed_observer_requires_both_jaw_profiles_in_range(self):
        for row in self.rows[3:]:
            row['features'].update(closedObserver='test', profileDistances=[3., 4.])
        self.save()
        self.assertEqual(audit_table_session(self.root)['stages']['preLift'], 'lift_candidate_observed')
        for index in (3, 4):
            features = self.rows[index]['features']
            original = features.copy()
            for distances in (None, [3., 9.], [-1., 2.], [1.], [True, 2.]):
                with self.subTest(index=index, distances=distances), self.assertRaisesRegex(
                        ValueError, 'unverified_grasp_geometry'):
                    if distances is None:
                        del features['profileDistances']
                    else:
                        features['profileDistances'] = distances
                    self.save()
                    audit_table_session(self.root)
                features.update(original)

    def test_close_evidence_and_safety_fields_survive_compact_previous_pair(self):
        for i, row in enumerate(self.rows):
            row.update(eligibleActions=[grip.CLOSE])
            if i:
                row['previousPair'] = _previous_vote(self.rows[i-1], measure_m3=False, session=None,
                                                     response=True, sequence_v2=True, candidates=True, agreement=False)
        self.save()
        self.assertEqual(audit_table_session(self.root)['stages']['preLift'], 'lift_candidate_observed')
        prior = self.rows[1]['previousPair']
        for field in ('closeEvidence', 'modelAction', 'eligibleActions', 'decidedAt', 'unsafeMotionCommandId',
                      'candidateVerifiedOffAt'):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, 'changed_close_observation'):
                self.rows[1]['previousPair'] = {k: v for k, v in prior.items() if k != field}
                self.save()
                audit_table_session(self.root)
        for field in ('nearObservationMode', 'sideObservationMode'):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, 'changed_close_observation'):
                self.rows[1]['previousPair'] = dict(prior, **{field:'other'})
                self.save()
                audit_table_session(self.root)
        self.rows[1]['previousPair'] = prior
        self.rows[0]['closeEvidence']['projection'] = None
        self.save()
        with self.assertRaisesRegex(ValueError, 'unverified_close_observation'):
            audit_table_session(self.root)
        for row in self.rows:
            row.pop('closeEvidence', None)
            if row['previousPair']:
                row['previousPair'].pop('closeEvidence', None)
        self.save()
        self.assertEqual(audit_table_session(self.root)['stages']['preLift'], 'lift_candidate_observed')

    def test_interruptions_before_or_after_close_prevent_candidate(self):
        for index, changes in ((0, dict(motionDecision='cancel')), (1, dict(unsafeMotionCommandId='old')),
                               (2, dict(supervisedMotor=1)), (3, dict(motionDecision='cancel')),
                               (4, dict(activeAcknowledgedAt=101.)), (4, dict(observationExpiredAt=101.))):
            row = self.rows[index]
            original = row.copy()
            with self.subTest(index=index), self.assertRaises(ValueError):
                row.update(changes)
                self.save()
                audit_table_session(self.root)
            row.clear()
            row.update(original)
        for change in (dict(replayed=True), dict(recoveredAfterReadError=True),
                       dict(failedReadStage='terminal_outputs'), dict(cancelConfirmed=True)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.save([dict(self.result, **change)])
                audit_table_session(self.root)

    def test_settled_onset_uses_live_shoulder_review_and_stop_reserve(self):
        run = regrip.RegripTest()
        self.addCleanup(run.doCleanups)
        run.setUp()
        scene = run.onset_start()
        run.angles = [212.95, 212.87]
        self.assertEqual(run.run_path([scene, scene]), 'shoulder_progress_unverified')
        result, = run.rows
        action = result['action']
        pairs = {(r['frameId'], r['nearFrameId']):r for r in run.frames}
        first, last = (pairs[tuple(ids)] for ids in result['admissionPairs'])
        start = dict(action['startHostBounds'], earliest=last['decidedAt'])
        self.assertEqual(_review_options(run.p, result, first, last)['shoulder_timing'],
                         run.menu.timings['shoulder/down'])
        self.assertAlmostEqual(result['motionFeedback'][-2]['shoulderReviewBy']-start['latest'], .43)

        def replay():
            _feedback(run.p, result, pairs, last, start, action['outputOffHostBounds']['latest'],
                      VisualControl(None, .69, .69))
        replay()
        del run.p['tableGrip']['depthRoute']['settledOnset']
        with self.assertRaises(ValueError):
            replay()

    def test_unpolled_interruption_during_regrip_invalidates_output(self):
        run = regrip.RegripTest()
        self.addCleanup(run.doCleanups)
        run.setUp()
        self.assertEqual(run.run_path([regrip.partial(), grip.opened(), grip.held()]), 'grasp_candidate')
        result = run.rows[0]
        action = result['action']
        pairs = {(r['frameId'], r['nearFrameId']): r for r in run.frames}
        last = pairs[tuple(result['admissionPairs'][-1])]
        start = dict(action['startHostBounds'], earliest=last['decidedAt'])
        skipped = result['motionFeedback'].pop(3)
        result['observedRunningPairs'] -= 1

        def replay():
            _feedback(run.p, result, pairs, last, start, action['outputOffHostBounds']['latest'],
                      VisualControl(None, .69, .69))
        replay()
        for change in (dict(supervisedMotor=1), dict(motionDecision='cancel')):
            with self.subTest(change=change), patch.dict(pairs[tuple(skipped['frames'])], change):
                with self.assertRaisesRegex(ValueError, 'interrupted_motion'):
                    replay()

    def test_review_mismatch_cannot_hide_later_stop_or_pre_lift(self):
        plan = dict(regrip.regrip(), gripperBootId=self.camera)
        (self.root/'plan.json').write_text(json.dumps(plan))
        first = dict(self.result, actionLabel=grip.OPEN)
        stopped = dict(commandId='other', actionLabel=grip.CLOSE, executionState='not_sent',
                       dispatchAttempted=False)
        with patch('learning.table_cycle_audit._output', side_effect=_ReviewMismatch('descent_review_mismatch')):
            self.save([first], pre=False)
            self.assertEqual(audit_table_session(self.root)['firstStop']['reason'], 'descent_review_mismatch')
            self.save([first, stopped], pre=False)
            with self.assertRaisesRegex(ValueError, 'continued_after_stop'):
                audit_table_session(self.root)
            self.save([first])
            with self.assertRaisesRegex(ValueError, 'continued_after_stop'):
                audit_table_session(self.root)

    def test_depth_elbow_review_depends_on_scene_and_wrist_on_both_votes(self):
        plan = dict(tableGrip=dict(depthRoute=dict(samples=[1])))
        elbow = dict(actionLabel='elbow/down')
        for sy, reason, ms in ((-36, 'realign_with_elbow', 590), (-35, 'realign_with_elbow', 470),
                               (-36, 'wrist_reentry', 470)):
            row = dict(features=dict(sy=sy), reason=reason)
            self.assertEqual(_review_options(plan, elbow, row, row)['near_review_ms'], ms)
            with self.assertRaisesRegex(ValueError, 'invalid_early_review'):
                _review_options(plan, dict(elbow, earlyReviewMs=ms+1), row, row)
        wrist = dict(actionLabel='wrist/up', clearanceReviewMs=680)
        clear = dict(alignmentEdge=False)
        self.assertEqual(_review_options(plan, wrist, clear, clear)['near_review_ms'], 680)
        for edge in ({}, dict(alignmentEdge=True)):
            with self.assertRaisesRegex(ValueError, 'invalid_clearance_review'):
                _review_options(plan, wrist, edge, clear)
            self.assertEqual(_review_options(plan, dict(wrist, clearanceReviewMs=500),
                                             clear, edge)['near_review_ms'], 500)

    def test_missing_stop_feedback_and_foreign_frames(self):
        original = self.result, self.rows
        for mutation in ('stop', 'poll', 'frame', 'dissent', 'duplicate', 'early', 'clock'):
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                self.result, self.rows = deepcopy(original)
                if mutation == 'stop':
                    self.result['action']['outputLog']['entries'].pop()
                elif mutation == 'poll':
                    self.result['motionFeedback'][-1]['frames'] = self.ids(0)
                elif mutation == 'frame':
                    self.rows[-1]['nearFrameId'] = 'foreign:4'
                elif mutation == 'dissent':
                    self.rows[3]['preLiftDissent'] = True
                elif mutation == 'early':
                    self.rows[2]['nearClock']['sourceEarliest'] = 100.
                elif mutation == 'clock':
                    self.rows[4]['extClock']['availableAt'] = 200.
                self.save([self.result]*2 if mutation == 'duplicate' else None)
                audit_table_session(self.root)

    def test_feedback_veto_or_unbound_wait_invalidates_candidate(self):
        original = self.result, self.rows
        for mutation in ('cancel', 'unsafe', 'foreign', 'deadline', 'duration', 'false_state'):
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                self.result, self.rows = deepcopy(original)
                if mutation == 'cancel':
                    self.rows[2]['motionDecision'] = 'cancel'
                elif mutation == 'unsafe':
                    self.rows[2]['lastUnsafeHold'] = 100.21
                elif mutation == 'foreign':
                    self.result['motionFeedback'][0]['frames'] = ['foreign:1', 'foreign:2']
                elif mutation == 'deadline':
                    self.result['motionFeedback'][-1]['visualDeadline'] += 1
                elif mutation == 'duration':
                    self.result['action']['record'].update(endedAtMs=1300, elapsedMs=300)
                else:
                    self.result.update(executionState='not_sent')
                self.save(pre=mutation != 'false_state')
                audit_table_session(self.root)

    def test_unstable_admission_or_camera_fault_rejected(self):
        original = self.rows
        for index in (0, 1, 3, 4, None):
            with self.subTest(index=index), self.assertRaises(ValueError):
                self.rows = deepcopy(original)
                if index is None:
                    self.rows[0]['features'] = dict(self.rows[0]['features'], gap=55)
                else:
                    self.rows[index]['fault'] = True
                self.save()
                audit_table_session(self.root)

    def test_dissent_before_final_off_and_foreign_hold(self):
        self.check['offAt'][1] += .05
        self.rows.append(dict(self.rows[-1], frameId=f'{self.root.name}:5',
                              nearFrameId=f'{self.camera}:5', previousPair=self.rows[-1],
                              decidedAt=self.rows[-1]['decidedAt']+.02, preLiftDissent=True))
        self.save()
        with self.assertRaisesRegex(ValueError, 'grip_not_continuous'):
            audit_table_session(self.root)
        self.check.update(state='hold', reason='grip_not_continuous', frames=[self.ids(3), ['x', 'y']])
        self.save()
        with self.assertRaisesRegex(ValueError, 'foreign_pre_lift_frames'):
            audit_table_session(self.root)

    def test_no_inferred_progress_from_an_interrupted_attempt(self):
        self.save([], pre=False)
        self.assertEqual(audit_table_session(self.root)['firstStop']['reason'], 'no_action_record')
        for state in ('not_sent', 'outcome_unknown'):
            row = dict(commandId=self.result['commandId'], actionLabel=grip.CLOSE,
                       executionState=state, dispatchAttempted=state == 'outcome_unknown')
            self.save([row], pre=False)
            result = audit_table_session(self.root)
            self.assertEqual(result['firstStop']['reason'], state)
            self.assertFalse(result['outputs'])
            self.save([row, self.result], pre=False)
            with self.assertRaises(ValueError):
                audit_table_session(self.root)
        self.save([])
        with self.assertRaisesRegex(ValueError, 'orphan_pre_lift'):
            audit_table_session(self.root)

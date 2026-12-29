"""V2 모의 실행에서 생성한 출력·영상·정지 기록을 단일 회차로 대조한다."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import unittest

from learning.table_cycle_audit import audit_table_session
from tests import test_table_grip as grip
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

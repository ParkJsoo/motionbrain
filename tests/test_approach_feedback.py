"""원장이 확인된 접근 기록에서 제출 전 정보와 피드백 결과를 분리한다."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.approach_feedback import replay_feedback
from learning.visual_servo import VisualServo
from tests.test_close_goal import WRIST, pulse
from tests.test_close_observation import approach, images


class FeedbackReplayTest(unittest.TestCase):
    def setUp(self):
        self.policy = approach()
        self.policy.responses[WRIST].update(delta=[0, -4, 0, -3, 0], progressChannels=[1, 3])
        self.policy.timings[WRIST] = dict(onsetAllowanceMs=300)
        self.plan = dict(profiles={WRIST: pulse(2, 178)})
        self.pair = images(shift=9)
        start = self.policy.predict(*self.pair, eligible=[WRIST])
        self.assertEqual(start['action'], WRIST)
        self.rows = []
        for i, t in enumerate((1., 1.1, 1.4, 2.7, 2.8)):
            clock = dict(sourceEarliest=t)
            self.rows.append(dict(start, frameId=f's:{i}', nearFrameId=f'n:{i}', modelAction=WRIST,
                                  eligibleActions=[WRIST], extClock=clock, nearClock=clock))
        self.row = self.rows[2]
        self.row.update(activeCommandId='command', activeAcknowledgedAt=1.2, reason='visual_alignment',
                        action='hold', modelAction='hold', motionDecision='planned_stop',
                        observedAfterAckMs=int((1.4-1.2)*1000))
        poll = dict(postAckPair=True, decision='planned_stop', frames=['s:2', 'n:2'], modelReason='visual_alignment', modelAction='hold',
                    effectiveAction='hold', activeAcknowledgedAt=1.2, reason='visual_alignment')
        self.result = dict(commandId='command', actionLabel=WRIST, motionFeedback=[poll, poll.copy()],
                           admissionPairs=[['s:0', 'n:0'], ['s:1', 'n:1']], observedRunningPairs=1,
                           action=dict(startHostBounds=dict(latest=1.2), outputOffHostBounds=dict(latest=2.),
                                       record=dict(state='completed', reason='planned_stop')))
        self.raw = self.enterContext(patch('learning.approach_feedback.images'))
        self.raw.side_effect = lambda *args: (*self.pair, dict(side=args[-1]['frameId'], near=args[-1]['nearFrameId']))

    def replay(self):
        return replay_feedback(None, self.plan, self.policy, self.rows, [self.result], {})

    def test_repeated_poll_is_one_observation_and_replay_disagreement_survives(self):
        out = self.replay()
        self.assertEqual((out['commandCount'], out['observedPairs'], out['matchingPairs']), (1, 1, 0))
        self.assertFalse(out['trainingEligible'] or out['controlEligible'] or out['evaluationEligible'])
        sample = out['samples'][0]
        self.assertEqual(set(sample['inputs']), {'label', 'command', 'timing', 'features'})
        self.assertEqual(sample['observations'][0]['current']['motionDecision'], 'continue')
        self.assertEqual(sample['observations'][0]['recorded']['motionDecision'], 'planned_stop')
        self.assertTrue(sample['terminal']['settledTimeMet'])
        self.assertEqual(self.raw.call_count, 3)
        self.rows[3]['extClock']['sourceEarliest'] = 2.6
        second = self.replay()['samples'][0]
        self.assertFalse(second['terminal']['settledTimeMet'])
        self.assertEqual(sample['inputs'], second['inputs'])

    def test_recorded_settled_pair_cannot_be_replaced_by_tail_or_other_command(self):
        folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        path = folder/'settled-pairs.jsonl'
        self.plan.update(maxAge=.69, maxSkew=.69)
        self.result['settledCaptureUntil'] = 6.
        self.result['action'].update(outputSequenceBounds=dict(last=12), request=dict(motor=2))
        for r in self.rows[3:]:
            t = r['extClock']['sourceEarliest']
            r['extClock'].update(sourceLatest=t, availableAt=t+.01)
            r.update(decidedAt=t+.02, candidateVerifiedOffAt=2.61)
        self.rows[4]['previousPair'] = self.rows[3]
        self.rows.append(dict(self.rows[4], frameId='s:5', nearFrameId='n:5', decidedAt=4.))
        receipt = dict(commandId='command', outputSequence=12, offLatest=2., verifiedOffAt=2.61, selectedAt=2.85,
                       pairs=[['s:3', 'n:3'], ['s:4', 'n:4']])

        def run():
            return replay_feedback(folder, self.plan, self.policy, self.rows, [self.result], {})

        with self.assertRaisesRegex(ValueError, 'missing_settled_receipt'):
            run()
        def write(text):
            path.write_text(text)
            (folder/'settled-pairs.sha256').write_text(hashlib.sha256(text.encode()).hexdigest())

        write(json.dumps(receipt))
        from learning.approach_feedback import _settled_windows
        with self.assertRaisesRegex(ValueError, 'settled_receipt_changed'):
            _settled_windows(folder, self.plan, self.policy, self.rows, [self.result],
                             expected={'settled-pairs.jsonl': '0'*64})
        terminal = run()['samples'][0]['terminal']
        self.assertEqual(terminal['settledPairs'], receipt['pairs'])
        self.assertEqual(terminal['earliestEndpointAfterOffMs'], 700.)
        self.assertEqual(terminal['selectedAt'], 2.85)
        path.write_text(json.dumps(dict(receipt, pairs=[['s:4', 'n:4'], ['s:5', 'n:5']])))
        with self.assertRaisesRegex(ValueError, 'settled_receipt_changed'):
            run()
        for change in (dict(selectedAt=6.), dict(selectedAt=2.8),
                       dict(commandId='other'), dict(outputSequence=13), dict(verifiedOffAt=2.5),
                       dict(pairs=[]), dict(pairs=receipt['pairs'][::-1])):
            write(json.dumps(dict(receipt, **change)))
            with self.assertRaisesRegex(ValueError, 'settled'):
                run()
        write(json.dumps(receipt))
        old = self.rows[4]['features']
        self.rows[4]['features'] = dict(old, sx=old['sx']+3)
        with self.assertRaisesRegex(ValueError, 'invalid_settled_window'):
            run()
        self.rows[4]['features'] = old
        write((json.dumps(receipt)+'\n')*2)
        with self.assertRaisesRegex(ValueError, 'settled_command_mismatch'):
            run()

    def test_no_reassignment_to_another_command_or_changed_evidence(self):
        for key, val, error in [('activeCommandId', 'other', 'unbound_active_pair'),
                                ('reason', 'other', 'feedback_trace_changed'),
                                ('motionDecision', 'continue', 'feedback_decision_changed'),
                                ('observedAfterAckMs', 7, 'feedback_features_changed'),
                                ('features', {}, 'feedback_features_changed')]:
            old = self.row[key]
            self.row[key] = val
            with self.assertRaisesRegex(ValueError, error):
                self.replay()
            self.row[key] = old
        self.raw.side_effect = lambda *args: (*self.pair, dict(side='same', near=args[-1]['nearFrameId']))
        with self.assertRaisesRegex(ValueError, 'duplicate_feedback_image'):
            self.replay()

    def test_source_time_does_not_depend_on_optional_model_diagnostic(self):
        self.policy.timings.clear()
        expected = self.row.pop('observedAfterAckMs')
        sample = self.replay()['samples'][0]
        self.assertEqual(sample['observations'][0]['sourceAfterAckMs'], expected)

    def test_servo_limits_are_reconstructed_before_active_vote(self):
        policy = approach(VisualServo)
        with patch.object(policy, 'predict', side_effect=self.policy.predict):
            self.policy = policy
            with self.assertRaisesRegex(ValueError, 'feedback_limits_changed'):
                self.replay()
            self.result['descentLimits'] = list(policy.descent_limits)
            self.assertEqual(self.replay()['observedPairs'], 1)

    def test_controller_review_and_model_stop_are_distinct(self):
        self.row.update(action=WRIST, modelAction=WRIST, motionDecision='continue', reason='visual_continue')
        first, end = self.result['motionFeedback']
        for poll in (first, end):
            poll.update(modelReason='visual_continue', modelAction=WRIST, effectiveAction=WRIST)
        first.update(decision='continue', reason='visual_continue')
        with self.assertRaisesRegex(ValueError, 'feedback_decision_changed'):
            self.replay()
        end['reason'] = 'side_clearance_review'
        self.assertEqual(self.replay()['matchingPairs'], 1)

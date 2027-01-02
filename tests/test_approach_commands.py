"""저장된 명령과 시각별 재판정 대조. 합성 시계와 가짜 출력 원장만 사용한다."""
import hashlib
import io
import json
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.approach_replay import replay_approach, replay_commands, observed_changes
from learning.dual_view_capture import effective_vote
from learning.dual_view_policy import Catalog, VisualControl
from learning.relative_response_policy import RelativeResponsePolicy
from tests.test_action_execution import FakeClock, FakePort
from tests.test_relative_response_policy import artifact, features
from tools import run_dual_view_policy as runner


class RecordedCommandsTest(unittest.TestCase):
    def setUp(self):
        self.label = 'wrist/down'
        self.command = dict(kind='pulse', motor=2, pwm=-120, durationMs=800, targetDegrees=0, percent=0)
        self.data = artifact()
        self.data['responses'][self.label]['command'] = self.command
        self.policy = RelativeResponsePolicy(self.data, approach_evaluation='close_coordinates')
        self.plan = dict(maxAge=.69, maxSkew=.69, maxActions=2, gripperBootId='near', controllerBootId='a'*32,
                         profiles={self.label: dict(command=self.command)}, poseAwareCandidates=True)
        self.catalog = Catalog(self.plan['profiles'])

    def recording(self, *, change=False, expired=False, track_stops=False):
        req = self.catalog.request(self.label, 200, self.plan['controllerBootId'], 'cmd')
        port = FakePort(FakeClock())
        port.submit(req)
        action = dict(request=req, record=port.lookup(req), outputLog=port.outputs(),
                      startHostBounds=dict(clockId='host', earliest=1.28, latest=1.3),
                      outputOffHostBounds=dict(clockId='host', earliest=1.28, latest=2.2),
                      outputSequenceBounds=dict(first=1, last=2, evidenceRef='host-journal:cmd'))
        rows, trace, dissent = [], [], {}
        stops = {} if track_stops else None
        for i, t in enumerate((1., 1.2) if expired else (1., 1.2, 1.4, 1.6)):
            clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.02)
            active = dict(label=self.label, startFeatures=features()) if i >= 2 else None
            state = features(sy=-40, ny=12) if change and i == 3 else features()
            vote = self.policy.decide(state, active_action=active, eligible=None if active else [self.label])
            vote.update(frameId=f'side:{i}', nearFrameId=f'near:{i}', extClock=clock, nearClock=clock,
                        activeCommandId='cmd' if active else None, activeAcknowledgedAt=1.3 if active else None,
                        decidedAt=t+.04, previousPair=rows[-1] if rows else None, closeCommandId=None,
                        candidateVerifiedOffAt=.5, eligibleActions=[self.label])
            effective_vote(vote, dissent, .69, .69, stops=stops)
            rows.append(vote)
        now, sample = 1.28, rows[1]
        poll = VisualControl(lambda: sample, .69, .69, clock=lambda: now).feedback(self.label, .5, trace)
        for now, index in ([(1.9, 1)] if expired else [(1.31, 1), (1.5, 2), (1.55, 2), (1.7, 3)]):
            sample = rows[index]
            poll(req, 1.3)
        result = dict(commandId='cmd', actionLabel=self.label, executionState='known_terminal',
                      reason='controller_output_off', dispatchAttempted=True, automaticRetry=False,
                      startPoseChecks=[dict(shoulderDeg=200, offConfirmedAt=1.26)], offConfirmedAt=.5,
                      admissionPairs=[[r['frameId'], r['nearFrameId']] for r in rows[:2]],
                      motionFeedback=trace, observedRunningPairs=0 if expired else 2, action=action)
        if change or expired:
            result.update(cancelAttempted=True, cancelConfirmed=False,
                          cancelHostBounds=dict(clockId='host', earliest=2., latest=2.2))
        return rows, result

    def replay(self, rows, *actions):
        report = replay_approach(self.plan, self.policy, rows, session='side')
        return replay_commands(self.plan, self.policy, self.catalog, rows, report, actions)

    def test_observed_changes_require_two_off_pairs_before_next_command(self):
        rows, result = self.recording()
        commands = self.replay(rows, result)
        for i, t in enumerate((2.4, 2.6), 4):
            clock = dict(sourceEarliest=t, sourceLatest=t+.01, availableAt=t+.02)
            rows.append(dict(rows[0], frameId=f'side:{i}', nearFrameId=f'near:{i}',
                             extClock=clock, nearClock=clock, decidedAt=t+.03,
                             candidateVerifiedOffAt=2.3, features=features(sx=i+2)))
        def measure():
            return observed_changes(self.plan, rows, commands)[0]
        self.assertFalse(measure()['trainingEligible'])
        self.assertEqual(measure()['featureDelta']['sx'], 3.)
        self.assertEqual(measure()['postPairDifference']['sx'], 1.)
        commands.append(dict(commandId='other', executionState='outcome_unknown',
                             hostFeedback=dict(admissionPairs=[['side:4', 'near:4'], ['side:5', 'near:5']])))
        self.assertIn('featureDelta', measure())
        commands[-1]['hostFeedback']['admissionPairs'].pop()
        self.assertIn('excluded', measure())
        commands.pop()
        original = rows[-1]['nearClock']
        rows[-1]['nearClock'] = rows[-2]['nearClock']
        self.assertIn('excluded', measure())
        rows[-1]['nearClock'] = original
        rows[-1]['candidateVerifiedOffAt'] = 2.31
        self.assertIn('excluded', measure())
        rows[-1]['candidateVerifiedOffAt'] = 2.3
        rows[-1]['nearClock'] = dict(rows[-1]['nearClock'], sourceEarliest=2.29)
        self.assertIn('excluded', measure())
        commands[0]['cancelAttempted'] = True
        self.assertEqual(measure()['excluded'], 'cancel_attempted_or_no_output')
        commands[0]['controllerState'] = 'timed_out'
        self.assertEqual(measure()['excluded'], 'timed_out')

    def test_host_cancel_and_controller_completion_are_separate(self):
        rows, result = self.recording(change=True)
        for poll in result['motionFeedback']:
            del poll['activeCommandId'], poll['activeAcknowledgedAt'], poll['visualDeadline']
        item, = self.replay(rows, result)
        self.assertEqual((item['polls'], item['observedPairs']), (4, 2))
        self.assertEqual(item['firstPostAck']['decision'], 'continue')
        self.assertEqual(item['lastPoll']['decision'], 'cancel')
        self.assertTrue(item['nonzeroOutput'] and item['cancelAttempted'])
        self.assertFalse(item['cancelConfirmed'])
        self.assertEqual(item['controllerState'], 'completed')

    def test_terminal_expiry_uses_last_renewal_and_blocks_continuation(self):
        rows, result = self.recording()
        result['action']['outputOffHostBounds']['latest'] = 2.35
        result['observationExpiredAt'] = 1.6 + .69
        item, = self.replay(rows, result)
        self.assertEqual(item['observationExpiredAt'], 1.6 + .69)
        with self.assertRaisesRegex(ValueError, 'continued_after_stop'):
            self.replay(rows, result, result)
        result['observationExpiredAt'] = 1.2 + .69
        with self.assertRaisesRegex(ValueError, 'unverified_terminal_expiry'):
            self.replay(rows, result)
        result['motionFeedback'][-1]['visualDeadline'] = 1.2 + .69
        with self.assertRaisesRegex(ValueError, 'recorded_feedback_changed'):
            self.replay(rows, result)

    def test_completed_output_alone_cannot_supply_feedback_or_expiry_evidence(self):
        for missing in (True, False):
            with self.subTest(missing=missing):
                rows, result = self.recording(track_stops=True)
                if missing:
                    result.update(observedRunningPairs=0, motionFeedback=result['motionFeedback'][:1])
                else:
                    result['action']['outputOffHostBounds']['latest'] = 1.6+.69
                item, = self.replay(rows, result)
                self.assertEqual(item['controllerState'], 'completed')
                self.assertEqual(item['observedPairs'], 0 if missing else 2)
                self.assertIs(item.get('visualTerminationUnverified', False), missing)
                self.assertEqual(item['observationExpiredAt'], (1.2 if missing else 1.6)+.69)
                with self.assertRaisesRegex(ValueError, 'continued_after_stop'):
                    self.replay(rows, result, result)
                self.assertEqual(observed_changes(self.plan, rows, [item])[0]['excluded'], 'visual_termination_unverified')

    def test_false_missing_feedback_marker_is_not_accepted(self):
        rows, result = self.recording(track_stops=True)
        result['visualTerminationUnverified'] = True
        with self.assertRaisesRegex(ValueError, 'inconsistent_feedback_outcome'):
            self.replay(rows, result)

    def test_first_feedback_after_pulse_cannot_verify_motion(self):
        self.command['durationMs'] = 200
        self.catalog = Catalog(self.plan['profiles'])
        rows, result = self.recording(track_stops=True)
        rows.pop(2)
        rows[-1]['previousPair'] = rows[-2]
        result.update(motionFeedback=result['motionFeedback'][::3], observedRunningPairs=1)
        item, = self.replay(rows, result)
        self.assertEqual(item['observedPairs'], 1)
        self.assertTrue(item['visualTerminationUnverified'])
        with self.assertRaisesRegex(ValueError, 'continued_after_stop'):
            self.replay(rows, result, result)

    def test_expiry_before_first_pair_does_not_count_as_agreement(self):
        rows, result = self.recording(expired=True)
        result['action']['record'].update(state='cancelled', reason='cancelled')
        result['cancelConfirmed'] = True
        item, = self.replay(rows, result)
        self.assertIsNone(item['firstPostAck'])
        self.assertTrue(item['cancelConfirmed'])
        self.assertEqual(item['lastPoll']['reason'], 'observation_expired_or_camera_stopped')

    def test_recalculate_hold_history_before_accepting_a_recorded_cancel(self):
        rows, result = self.recording(change=True, track_stops=True)
        self.assertFalse(result['motionFeedback'][-1]['unsafeHoldSinceAdmission'])
        self.replay(rows, result)
        rows[0]['lastUnsafeHold'] = 1.
        with self.assertRaisesRegex(ValueError, 'recorded_hold_changed'):
            self.replay(rows, result)
        for row in rows:
            del row['lastUnsafeHold']
        with self.assertRaisesRegex(ValueError, 'recorded_feedback_changed'):
            self.replay(rows, result)

    def test_reject_continuation_after_expiry_and_resubmission_after_a_learned_step(self):
        for expired, reason in ((True, 'continued_after_stop'), (False, 'cancelled_action_reselected')):
            with self.subTest(expired=expired):
                rows, result = self.recording(change=not expired, expired=expired, track_stops=True)
                result['action']['record'].update(state='cancelled', reason='cancelled')
                result['cancelConfirmed'] = True
                next_action = dict(commandId='new', executionState='outcome_unknown', actionLabel=self.label,
                                   dispatchAttempted=True, reason='lost', automaticRetry=False)
                with self.assertRaisesRegex(ValueError, reason):
                    self.replay(rows, result, next_action)

    def test_reject_unlinked_or_changed_evidence(self):
        for mutate in (
                lambda r, a: a['admissionPairs'].reverse(),
                lambda r, a: a['action']['request'].update(bootId='b'*32),
                lambda r, a: a['action']['outputLog']['entries'].pop(),
                lambda r, a: a['action']['outputLog']['entries'][0].update(pwm=90),
                lambda r, a: a['action']['startHostBounds'].update(clockId='other'),
                lambda r, a: a['motionFeedback'][1].update(acknowledged=1.25),
                lambda r, a: a['motionFeedback'][1].update(at=1.35),
                lambda r, a: a['motionFeedback'][1].update(decision='cancel'),
                lambda r, a: a['motionFeedback'].insert(0, a['motionFeedback'][0]),
                lambda r, a: a.update(motionFeedback=[], observedRunningPairs=0),
                lambda r, a: a.update(gripperReleaseAfterAckAt=1.32),
                lambda r, a: a.update(observedRunningPairs=3),
                lambda r, a: a.update(cancelConfirmed=True),
                lambda r, a: r[-1].update(activeCommandId='foreign'),
                lambda r, a: r[-1].update(features=features(sy=-40, ny=12)),
                lambda r, a: r[-1].update(lastDissent={})):
            rows, result = self.recording()
            mutate(rows, result)
            with self.subTest(line=mutate.__code__.co_firstlineno), self.assertRaises(ValueError):
                self.replay(rows, result)

    def test_original_budget_and_pose_menu_are_binding(self):
        rows, result = self.recording()
        self.plan['maxActions'] = 1
        with self.assertRaisesRegex(ValueError, 'command_budget_exceeded'):
            self.replay(rows, result, result)
        self.plan['profiles']['elbow/down'] = dict(command=dict(self.command, motor=3, pwm=95))
        self.catalog = Catalog(self.plan['profiles'])
        with self.assertRaisesRegex(ValueError, 'unverified_dispatch'):
            self.replay(rows, result)

    def test_cancel_must_follow_poll_and_match_off_receipt(self):
        for change in (dict(clockId='other'), dict(earliest=0.), dict(latest=2.15)):
            rows, result = self.recording(change=True)
            result['cancelHostBounds'].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'unverified_cancel_time'):
                self.replay(rows, result)
        result['action']['record'].update(state='cancelled', reason='cancelled')
        result.update(cancelConfirmed=True, recoveredAfterReadError=True)
        with self.assertRaisesRegex(ValueError, 'unsupported_or_repeated_command'):
            self.replay(rows, result)

    def test_unknown_after_ack_does_not_infer_a_terminal_state(self):
        rows, result = self.recording()
        del result['action']
        # A defensive cancellation after the last poll may itself have a reply.
        self.plan['ackAlignedGripperCapture'] = True
        result.update(executionState='outcome_unknown', reason='TimeoutError',
                      cancelAttempted=True, cancelConfirmed=True, gripperPauseConfirmedAt=1.27,
                      alignedPoseAdmissions=[result['admissionPairs']],
                      gripperReleaseAfterAckAt=1.305)
        item, = self.replay(rows, result)
        self.assertFalse(item['feedbackVerified'])
        for key in ('controllerState', 'firstPostAck', 'nonzeroOutput', 'off', 'cancelConfirmed'):
            self.assertNotIn(key, item)
        votes = item['hostFeedback']
        self.assertEqual(votes['admissionPairs'], result['admissionPairs'])
        self.assertEqual((votes['polls'], votes['observedPairs']), (4, 2))
        self.assertEqual(votes['firstPostAck'], result['motionFeedback'][1])
        self.assertEqual(votes['lastPoll']['decision'], 'continue')
        self.assertNotIn('cancelConfirmed', votes)

    def test_unknown_replays_only_observed_polls_including_expiry(self):
        rows, result = self.recording(expired=True, track_stops=True)
        del result['action']
        result.update(executionState='outcome_unknown', reason='TimeoutError')
        item, = self.replay(rows, result)
        votes = item['hostFeedback']
        self.assertEqual((votes['polls'], votes['observedPairs']), (1, 0))
        self.assertIsNone(votes['firstPostAck'])
        self.assertEqual(votes['lastPoll']['decision'], 'cancel')
        for edit in (dict(cancelAttempted=False), dict(cancelHostBounds=dict(clockId='host',earliest=1.,latest=1.1)),
                     dict(cancelHostBounds=dict(clockId='host',earliest=2.,latest=1.9))):
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                self.replay(rows, dict(result, **edit))

    def test_host_only_rejects_a_cancel_reply_for_another_command(self):
        rows, result = self.recording()
        reply = result.pop('action')['record']
        result.update(executionState='outcome_unknown', reason='TimeoutError',
                      cancelAttempted=True, cancelConfirmed=True, cancelRecord=reply)
        item, = self.replay(rows, result)
        self.assertNotIn('controllerState', item)
        reply['commandId'] = 'foreign'
        with self.assertRaisesRegex(ValueError, 'action_record_mismatch'):
            self.replay(rows, result)

    def test_host_only_requires_consistent_aligned_capture_and_overlapping_pose(self):
        self.plan.update(ackAlignedGripperCapture=True, overlapPoseWithCapture=True, minDispatchVisualReserve=.4)
        rows, result = self.recording()
        del result['action']
        result['startPoseChecks'][-1].update(queryStartedAt=1.23)
        result.update(executionState='outcome_unknown', reason='TimeoutError', gripperPausedAt=1.25,
                      gripperPauseConfirmedAt=1.28, gripperReleaseAfterAckAt=1.305,
                      alignedPoseAdmissions=[result['admissionPairs']], dispatchVisualRemainingMs=620.)
        item, = self.replay(rows, result)
        self.assertEqual(item['hostFeedback']['polls'], 4)
        for key in ('gripperPausedAt', 'gripperPauseConfirmedAt', 'gripperReleaseAfterAckAt',
                    'dispatchVisualRemainingMs', 'alignedPoseAdmissions'):
            missing = result.copy()
            del missing[key]
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.replay(rows, missing)
        for edit in (dict(gripperPausedAt=1.23), dict(gripperPausedAt=1.27), dict(gripperPauseConfirmedAt=1.31),
                     dict(gripperReleaseAfterAckAt=1.32), dict(alignedPoseAdmissions=[result['admissionPairs'][::-1]]),
                     dict(dispatchVisualRemainingMs=0.), dict(dispatchVisualRemainingMs=650.),
                     dict(dispatchVisualRemainingMs=590.)):
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                self.replay(rows, dict(result, **edit))
        result['startPoseChecks'][-1].update(queryStartedAt=1.31)
        with self.assertRaisesRegex(ValueError, 'unverified_pose_overlap'):
            self.replay(rows, result)

    def test_host_feedback_cannot_start_with_an_expired_paused_frame(self):
        self.plan['ackAlignedGripperCapture'] = True
        rows, result = self.recording(expired=True)
        del result['action']
        result.update(executionState='outcome_unknown', reason='TimeoutError',
                      gripperPauseConfirmedAt=1.895, gripperReleaseAfterAckAt=1.8995,
                      alignedPoseAdmissions=[result['admissionPairs']])
        result['motionFeedback'][0]['acknowledged'] = 1.899
        with self.assertRaisesRegex(ValueError, 'unverified_aligned_admission'):
            self.replay(rows, result)

    def test_unresolved_command_cannot_hide_changed_admission_feedback_or_model_choice(self):
        for mutate in (
                lambda r, a: a.update(dispatchAttempted=False),
                lambda r, a: a.update(executionState='not_sent', dispatchAttempted=False),
                lambda r, a: a.update(observedRunningPairs=28),
                lambda r, a: a.update(motionFeedback=[]),
                lambda r, a: a['admissionPairs'].reverse(),
                lambda r, a: a.update(offConfirmedAt=.4),
                lambda r, a: a.update(gripperPauseConfirmedAt=1.31),
                lambda r, a: a.update(gripperReleaseAfterAckAt=1.32),
                lambda r, a: a['motionFeedback'][-1].update(decision='cancel'),
                lambda r, a: a['motionFeedback'][0].update(acknowledged=1.1),
                lambda r, a: a['motionFeedback'][1].update(acknowledged=1.31),
                lambda r, a: a['motionFeedback'][-1].update(at=1.49),
                lambda r, a: r[-1].update(features=features(sy=-40, ny=12)),
        ):
            rows, result = self.recording(track_stops=True)
            del result['action']
            result.update(executionState='outcome_unknown', reason='TimeoutError')
            mutate(rows, result)
            with self.subTest(line=mutate.__code__.co_firstlineno), self.assertRaises(ValueError):
                self.replay(rows, result)

    def test_unknown_does_not_attach_an_unpolled_foreign_capture(self):
        rows, result = self.recording()
        del result['action']
        result.update(executionState='outcome_unknown', reason='TimeoutError', observedRunningPairs=1)
        result['motionFeedback'].pop()
        rows[-1]['activeAcknowledgedAt'] = 1.31
        with self.assertRaisesRegex(ValueError, 'unmatched_active'):
            self.replay(rows, result)

    def test_active_capture_must_start_after_ack_even_if_never_polled(self):
        for change in (dict(activeAcknowledgedAt=None), dict(activeCommandId=None),
                       dict(activeAcknowledgedAt=1.6)):
            rows, result = self.recording()
            result['motionFeedback'].pop()
            result['observedRunningPairs'] = 1
            rows[-1].update(change)
            with self.assertRaisesRegex(ValueError, 'invalid_active_capture_time'):
                self.replay(rows, result)

    def test_missing_duplicate_and_unresolved_commands(self):
        rows, result = self.recording()
        with self.assertRaisesRegex(ValueError, 'unmatched_active'):
            self.replay(rows)
        with self.assertRaisesRegex(ValueError, 'repeated_command'):
            self.replay(rows, result, result)
        for state in ('not_sent', 'outcome_unknown'):
            stopped = dict(commandId='next', actionLabel=self.label, executionState=state,
                           dispatchAttempted=state != 'not_sent', reason='unavailable', automaticRetry=False)
            item, = self.replay(rows[:2], stopped)
            self.assertEqual(item['executionState'], state)
            self.assertNotIn('controllerState', item)
            with self.assertRaisesRegex(ValueError, 'unverified_command_history'):
                self.replay(rows, stopped, result)

    def test_cli_requires_actual_log_and_cannot_dispatch_or_exclude(self):
        rows, result = self.recording()
        with tempfile.TemporaryDirectory() as tmp, patch.object(runner, 'BoundedActionHTTP', side_effect=AssertionError), \
                patch.object(runner, 'capture_parent', side_effect=AssertionError):
            root = Path(tmp)/'side'
            root.mkdir()
            model = root/'model.json'
            model.write_text(json.dumps(self.data))
            self.plan.update(external=dict(viewConfigurationId=self.policy.view_id),
                             responsePolicy=dict(approachEvaluation='close_coordinates', artifact=str(model),
                                                 sha256=hashlib.sha256(model.read_bytes()).hexdigest()))
            plan = root/'plan.json'
            plan.write_text(json.dumps(self.plan))
            (root/'decisions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
            args = ['--plan', str(plan), '--replay-commands']
            with self.assertRaises(FileNotFoundError):
                runner.main(args)
            log = root/'actions.jsonl'
            log.write_text(json.dumps(result)+'\n')
            with redirect_stdout(io.StringIO()) as output:
                self.assertEqual(runner.main(args), 0)
            report = json.loads(output.getvalue())
            self.assertEqual(report['actionsSha256'], hashlib.sha256(log.read_bytes()).hexdigest())
            self.assertEqual(report['commands'], self.replay(rows, result))
            for flags in (['--execute'], ['--observe'], ['--replay-exclude', self.label]):
                with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    runner.main(args + flags)

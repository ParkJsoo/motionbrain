"""합성 시계와 저장된 모의 원장만 사용한다."""
from contextlib import redirect_stdout
from copy import deepcopy
import hashlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning import pick_approach_audit as audit
from learning.dual_view_policy import PoseRejected
from tests import test_approach_commands as recording
from tools import audit_pick_approaches as cli, run_dual_view_policy as runner


def encoded(value):
    return json.dumps(value, sort_keys=True).encode()


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


class AccountingTests(unittest.TestCase):
    def setUp(self):
        self.live = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.root = self.live/'capture'/'side'
        self.root.mkdir(parents=True)
        fixture = recording.RecordedCommandsTest()
        fixture.setUp()
        self.fixture = fixture
        self.rows, self.event = fixture.recording()
        model = self.live/'model.json'
        model.write_bytes(encoded(fixture.data))
        self.plan = dict(fixture.plan, maxActions=1, external=dict(viewConfigurationId=fixture.policy.view_id),
                         responsePolicy=dict(approachEvaluation='close_coordinates', artifact=str(model),
                                             sha256=digest(model.read_bytes())))
        self.end = dict(commandId='cmd',actionLabel=fixture.label,executionState='known_terminal',
                        outcome='action_budget',finalCursor=2,exitCode=0,ownedNonzeroEvents=1)
        self.registration = dict(policySha256=audit.policy_digest(self.plan),
            conditionsSha256='d'*64,criteriaSha256='e'*64,development=[],
            slots=[dict(trialId=n,placementId='p'+n,originEpisodeId='e'+n,splitGroupId='g'+n)
                   for n in audit.SLOTS])
        self.bind()
        self.save()

    def bind(self):
        self.raw = encoded(self.registration)
        self.sha = digest(self.raw)
        self.plan['pickTrial'] = dict(self.registration['slots'][0],registrationSha256=self.sha,sessionIndex=1)

    def save(self):
        (self.root/'plan.json').write_bytes(encoded(self.plan))
        (self.root/'decisions.jsonl').write_bytes(b''.join(encoded(v)+b'\n' for v in self.rows))
        (self.root/'actions.jsonl').write_bytes(encoded(self.event)+b'\n' if self.event else b'')
        (self.live/'end.json').write_bytes(encoded(self.end))

    def check(self):
        return audit.audit_session(self.live,cli.execution_profiles)

    def attempt(self):
        return dict(trialId='01',status='observed',intervention=False,
                    sessions=[dict(live=str(self.live),sourceSha256=self.check()['sourceSha256'])])

    def batch(self, *attempts):
        return audit.audit_ten(self.raw,self.sha,list(attempts),cli.execution_profiles)

    def blocked_close(self, *, overlap=False):
        close = 'gripper/close'
        self.plan['overlapPoseWithCapture'] = overlap
        self.plan['ackAlignedGripperCapture'] = overlap
        command = dict(self.fixture.command, motor=1, pwm=-95, durationMs=200)
        lift = dict(command, motor=4, kind='shoulder', pwm=0, targetDegrees=220, percent=75)
        for label, request in ((close, command), ('shoulder/up', lift)):
            self.plan['profiles'][label] = dict(command=request)
            self.fixture.data['responses'][label]['command'] = request
        model = Path(self.plan['responsePolicy']['artifact'])
        model.write_bytes(encoded(self.fixture.data))
        self.plan['responsePolicy']['sha256'] = digest(model.read_bytes())
        self.registration['policySha256'] = audit.policy_digest(self.plan)
        self.bind()
        catalog = runner.LiveApproachCatalog(cli.execution_profiles(json.loads(encoded(self.plan))))
        menu = catalog.eligible_at(219.99)
        self.assertEqual(menu, [close, 'shoulder/up', self.fixture.label])
        boot = self.plan['controllerBootId']
        with self.assertRaisesRegex(PoseRejected, 'autonomous_pwm_out_of_range'):
            catalog.request(self.fixture.label, 200, boot, 'w')
        with self.assertRaisesRegex(PoseRejected, 'return_path_unavailable'):
            catalog.validate(dict(command, bootId=boot, commandId='close'))
        policy = audit.load_policy(self.plan)
        features = dict(recording.features(sx=6, sy=32, ny=18), distalDepth=[55]*3, sideBox=[0,0,60,180])
        self.rows = self.rows[:2]
        dissent, stops = {}, {}
        for row in self.rows:
            row.update(policy.decide(features, eligible=menu), eligibleActions=menu)
            recording.effective_vote(row, dissent, .69, .69, stops=stops)
            self.assertEqual(row['action'], close)
        control = runner.VisualControl(lambda: self.rows[-1], .69, .69, clock=lambda: 1.25)
        executor, publish, events = Mock(), Mock(), []
        # A small change at the shoulder target removes lift only at the final pose.
        poses = iter([(219.99, .5), (220.01, 1.26)])
        outcome = runner.run_actions(control, catalog, executor, boot, poses.__next__,
                                     1, events.append, on_off_pose=publish, sleep=self.fail,
                                     overlap_pose_with_capture=overlap)
        publish.assert_called_once_with(menu, .5)
        self.assertEqual(executor.mock_calls, [])
        self.assertEqual(outcome, 'return_path_unavailable')
        self.event, = events
        self.end = dict(commandId=self.event['commandId'], actionLabel=close, executionState='not_sent',
                        outcome=outcome, exitCode=1, ownedNonzeroEvents=0, submitted=0)
        self.save()

    def test_blocked_close_is_a_stop_with_no_submission_or_output(self):
        self.blocked_close()
        report = self.batch(self.attempt())
        self.assertEqual((report['trialCount'], report['trialsWithOutput'], report['trialsWithUnknownOutput']),
                         (10, 0, 0))
        stop = report['trials'][0]['firstStop']
        self.assertEqual((stop['reason'], stop['dispatched']), ('return_path_unavailable', 0))
        self.assertIsNone(report['fullCycleSuccesses'])
        with redirect_stdout(io.StringIO()) as out:
            runner.main(['--plan', str(self.root/'plan.json'), '--replay-commands'])
        item, = json.loads(out.getvalue())['commands']
        self.assertIs(item['dispatchAttempted'], False)
        self.assertEqual(item['admissionPairs'], self.event['admissionPairs'])

    def test_live_preflight_preserves_close_stop_and_rejects_weak_commands(self):
        self.blocked_close()
        self.plan.update(seconds=10, helper=str(__file__), helperSha256=digest(Path(__file__).read_bytes()))
        self.save()
        with patch.object(runner, 'capture_parent', side_effect=AssertionError), redirect_stdout(io.StringIO()) as out:
            self.assertEqual(1, runner.main(['--plan', str(self.root/'plan.json')]))
        info = json.loads(out.getvalue())
        self.assertEqual(info['executionBlocked'], {'gripper/close':'return_path_unavailable',
            'shoulder/up':'shoulder_default_speed_unbound', self.fixture.label:'autonomous_pwm_out_of_range'})
        self.assertEqual(info['commissioned'], [])
        profiles = self.plan['profiles']
        profiles['gripper/open'] = dict(command=dict(profiles['gripper/close']['command'], pwm=95))
        catalog = runner.LiveApproachCatalog(profiles)
        with self.assertRaisesRegex(PoseRejected, 'autonomous_pwm_out_of_range'):
            catalog.request('gripper/open', 200, self.plan['controllerBootId'], 'open')
        with self.assertRaisesRegex(PoseRejected, 'return_path_unavailable'):
            catalog.request('gripper/close', 200, self.plan['controllerBootId'], 'closed')

    def test_blocked_close_must_match_vote_pose_no_dispatch_and_final_outcome(self):
        self.blocked_close()
        original = self.event
        for changes in (dict(actionLabel=self.fixture.label), dict(reason='outside_demonstrated_start_pose'),
                        dict(dispatchAttempted=True), dict(executionState='known_terminal'), dict(action={}),
                        dict(admissionPairs=original['admissionPairs'][::-1]), dict(offConfirmedAt=.4),
                        dict(candidateShoulderDeg=220.01),
                        dict(startPoseChecks=[dict(shoulderDeg=200, offConfirmedAt=1.1)]),
                        dict(motionFeedback=[{}]), dict(cancelAttempted=True), dict(trainingEligible=True)):
            self.event = dict(original, **changes)
            self.save()
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.check()
        self.event = original
        self.end['outcome'] = 'not_sent'
        self.save()
        with self.assertRaisesRegex(ValueError, 'host_outcome_changed'):
            self.check()

    def test_blocked_close_pose_query_follows_decision_and_precedes_reply(self):
        self.blocked_close(overlap=True)
        self.assertEqual(self.check()['terminal']['dispatched'], 0)
        pose, = self.event['startPoseChecks']
        for bad in (1.23, 1.27, None, False):
            pose['queryStartedAt'] = bad
            if bad is None:
                del pose['queryStartedAt']
            self.save()
            with self.subTest(query=bad), self.assertRaisesRegex(ValueError, 'unverified_close_pose_or_votes'):
                self.check()

    def test_cli_original_and_registered(self):
        with patch('tools.run_dual_view_policy.BoundedActionHTTP',side_effect=AssertionError), \
             patch('tools.run_dual_view_policy.capture_parent',side_effect=AssertionError):
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(cli.main(['--policy-plan',str(self.root/'plan.json')]),0)
            self.assertEqual(json.loads(out.getvalue())['policySha256'],self.registration['policySha256'])
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(cli.main(['--live',str(self.live)]),0)
            report=json.loads(out.getvalue())
            self.assertEqual((report['sessions'],report['commands'],report['sessionsWithOutput']),(1,1,1))
            self.assertIsNone(report['fullCycleSuccesses'])
            self.assertEqual(report['sessionOutcomes'],{'action_budget':1})
            registration = self.live/'register.json'
            registration.write_bytes(self.raw)
            attempts = self.live/'attempts.json'
            attempts.write_bytes(encoded([self.attempt()]))
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(cli.main(['--registration',str(registration),'--registration-sha256',self.sha,
                                           '--attempts',str(attempts)]),0)
            self.assertEqual(json.loads(out.getvalue()),self.batch(self.attempt()))

    def test_budget_is_not_success_and_unstarted_are_not_missing(self):
        report = self.batch(dict(self.attempt(),intervention=True),
            dict(trialId='02',status='not_started',reason='placement unavailable'),
            dict(trialId='03',status='missing',reason='recording unavailable'))
        self.assertFalse(report['controlEligible'] or report['evaluationComplete'])
        self.assertIsNone(report['fullCycleSuccesses'])
        self.assertEqual((report['trialCount'],report['trialsWithOutput'],report['reportedInterventions']),(10,1,1))
        self.assertEqual(report['trialsWithUnknownOutput'],1)
        self.assertEqual(report['statusCounts'],dict(observed=1,not_started=1,missing=1,pending=7))
        self.assertEqual(report['trials'][0]['firstStop']['reason'],'action_budget')
        self.assertIs(report['trials'][1]['nonzeroOutput'],False)
        self.assertIsNone(report['trials'][2]['nonzeroOutput'])
        self.assertEqual(self.batch()['statusCounts'],{'pending':10})
        excluded = [dict(trialId=i,status='not_started',reason='aborted') for i in audit.SLOTS]
        self.assertFalse(self.batch(*excluded)['evaluationComplete'])

    def test_duplicate_cross_group_reassignment_or_development_overlap(self):
        for edit in (dict(placementId='p01'),dict(originEpisodeId='e01'),dict(trialId='01'),
                     dict(originEpisodeId='e01',splitGroupId='g01')):
            original=self.registration['slots'][1]
            self.registration['slots'][1]=dict(original,**edit)
            self.bind()
            with self.subTest(edit=edit),self.assertRaises(ValueError):
                self.batch()
            self.registration['slots'][1]=original
        self.registration['development']=[dict(placementId='old',originEpisodeId='old',splitGroupId='g02')]
        self.bind()
        with self.assertRaises(ValueError):
            self.batch()

    def test_first_interruption_is_preserved(self):
        self.rows,self.event=self.fixture.recording(change=True)
        self.end.update(outcome='unowned_or_late_cancel',exitCode=1)
        self.save()
        s=self.check()
        self.assertFalse(s['firstCancellation']['confirmed'])
        self.assertEqual(s['commands'][0]['controllerState'],'completed')
        self.end.update(outcome='action_budget',exitCode=0)
        self.save()
        with self.assertRaisesRegex(ValueError,'late_cancel_hidden'):
            self.check()
        self.event['action']['record'].update(state='cancelled',reason='cancelled')
        self.event['cancelConfirmed']=True
        self.save()
        s=self.check()
        self.assertTrue(s['firstCancellation']['confirmed'])
        self.assertEqual(s['terminal']['outcome'],'action_budget')

    def test_new_cancel_must_end_on_expiry_even_with_budget_left(self):
        self.plan['maxActions'] = 4
        self.rows, self.event = self.fixture.recording(expired=True, track_stops=True)
        self.event['action']['record'].update(state='cancelled', reason='cancelled')
        self.event['cancelConfirmed'] = True
        self.end.update(outcome='action_cancelled', exitCode=1)
        self.save()
        report = self.check()
        self.assertFalse(report['commands'][0]['cancelAllowsReassessment'])
        self.assertEqual('action_cancelled', report['terminal']['outcome'])
        for other in ('fresh_pair_timeout', 'cancelled_action_reselected', 'action_budget'):
            self.end.update(outcome=other)
            self.save()
            with self.assertRaisesRegex(ValueError, 'cancel_stop_hidden'):
                self.check()

    def test_reselected_cancel_requires_matching_post_off_model_vote(self):
        self.plan['maxActions'] = 4
        self.rows, self.event = self.fixture.recording(change=True, track_stops=True)
        self.event['action']['record'].update(state='cancelled', reason='cancelled')
        self.event['cancelConfirmed'] = True
        self.end.update(outcome='cancelled_action_reselected', exitCode=1)
        action = self.event['action']
        drive, off = action['outputLog']['entries']
        action['outputLog']['entries'] = [drive] + [dict(off, motor=m, sequence=m+1) for m in range(1,6)]
        action['outputSequenceBounds']['last'] = self.end['finalCursor'] = 6
        self.save()
        with self.assertRaisesRegex(ValueError, 'unverified_transition_cursor'):
            self.check()
        self.event['transitionOffSequence'] = 0
        self.save()
        with self.assertRaisesRegex(ValueError, 'no_cancelled_action_candidate'):
            self.check()
        clock = dict(sourceEarliest=2.4, sourceLatest=2.45, availableAt=2.5)
        vote = self.fixture.policy.decide(recording.features(), eligible=[self.fixture.label])
        vote.update(frameId='side:5', nearFrameId='near:5', extClock=clock, nearClock=clock,
                    decidedAt=2.55, previousPair=self.rows[-1], eligibleActions=[self.fixture.label],
                    activeCommandId=None, closeCommandId=None, candidateVerifiedOffAt=2.3)
        recording.effective_vote(vote, self.rows[-1]['lastDissent'].copy(), .69, .69, stops={})
        self.rows.append(vote)
        self.save()
        report = self.check()
        self.assertTrue(report['commands'][0]['cancelAllowsReassessment'])
        self.assertEqual(['side:5','near:5'], report['terminal']['possibleReselectionFrames'])
        self.assertEqual(1, report['terminal']['dispatched'])
        vote['candidateVerifiedOffAt'] = 2.1
        self.save()
        with self.assertRaisesRegex(ValueError, 'no_cancelled_action_candidate'):
            self.check()
        vote['candidateVerifiedOffAt'] = 2.3
        for row in self.rows:
            del row['lastUnsafeHold']
        for poll in self.event['motionFeedback']:
            del poll['unsafeHoldSinceAdmission']
        self.save()
        with self.assertRaisesRegex(ValueError, 'recorded_feedback_changed'):
            self.check()

    def test_disputed_or_incomplete_live_stop_is_not_verified_output(self):
        self.rows, self.event = self.fixture.recording(track_stops=True)
        self.save()
        with self.assertRaisesRegex(ValueError, 'unverified_transition_cursor'):
            self.check()
        self.event['transitionOutputError'] = 'unverified_action_drive'
        self.save()
        with self.assertRaisesRegex(ValueError, 'unverified_transition_output'):
            self.check()
        del self.event['transitionOutputError']
        self.event['transitionOffSequence'] = 0
        self.save()
        with self.assertRaisesRegex(ValueError, 'unverified_five_axis_stop'):
            self.check()

    def test_multi_action_supervisor_can_stop_after_one_action(self):
        self.plan['maxActions']=4
        self.end=dict(submitted=1,finalCursor=2,outcome='hold_or_uncommissioned',
                      policyExitCode=0,runnerExitCode=0,exitCode=0)
        self.save()
        with self.assertRaisesRegex(ValueError,'no_stationary_hold_candidate'):
            self.check()
        clock=dict(sourceEarliest=2.4,sourceLatest=2.45,availableAt=2.5)
        vote=self.fixture.policy.decide(recording.features(sy=30),eligible=[self.fixture.label])
        vote.update(frameId='side:5',nearFrameId='near:5',extClock=clock,nearClock=clock,
                    decidedAt=2.55,previousPair=self.rows[-1],eligibleActions=[self.fixture.label],
                    activeCommandId=None,closeCommandId=None,candidateVerifiedOffAt=2.3)
        recording.effective_vote(vote,self.rows[-1]['lastDissent'].copy(),.69,.69)
        self.rows.append(vote)
        self.save()
        self.assertEqual(self.check()['terminal']['dispatched'],1)
        self.rows.pop()
        rec=self.event['action']['record']
        rec.update(state='timed_out',reason='deadline_exceeded',elapsedMs=801,overrunMs=1,
                   endedAtMs=rec['startedAtMs']+801)
        self.end.update(outcome='device_stopped',policyExitCode=1,runnerExitCode=1,exitCode=1)
        self.save()
        self.assertEqual(self.check()['terminal']['reason'],'deadline_exceeded')
        self.end.update(outcome='action_budget')
        self.save()
        with self.assertRaisesRegex(ValueError,'device_stop_hidden'):
            self.check()

    def test_operator_override_remains_visible_when_not_declared(self):
        self.event['action']['record'].update(state='cancelled',reason='operator_override')
        self.end.update(outcome='device_stopped',exitCode=1)
        self.save()
        a=self.attempt()
        report=self.batch(a)
        self.assertEqual(report['unreportedOverrides'],['01'])
        self.assertEqual(report['reportedInterventions'],0)
        self.assertEqual(report['trials'][0]['firstStop']['reason'],'operator_override')
        self.assertTrue(report['trials'][0]['controllerOverride'])
        self.assertFalse(self.batch(dict(a,intervention=True))['unreportedOverrides'])

    def test_no_commands_hold_and_unknown_are_distinct(self):
        self.rows=self.rows[:2]
        self.event=None
        self.end=dict(outcome='fresh_pair_timeout',exitCode=1)
        self.save()
        a=self.check()
        self.assertEqual(a['terminal']['dispatched'],0)
        self.assertFalse(a['outputUnknown'])
        self.event=dict(commandId='cmd',executionState='outcome_unknown',actionLabel='wrist/down',
                        dispatchAttempted=True,reason='lost',automaticRetry=False)
        self.end.update(outcome='outcome_unknown',commandId='cmd',actionLabel='wrist/down',
                        executionState='outcome_unknown')
        self.save()
        row=self.batch(self.attempt())['trials'][0]
        self.assertTrue(row['outputUnknown'])
        self.assertIsNone(row['nonzeroOutput'])
        self.assertEqual(row['firstStop']['reason'],'lost')
        self.event.update(cancelAttempted=True,cancelConfirmed=True)
        self.end.update(cancelAttempted=True,cancelConfirmed=True)
        self.save()
        report=self.check()
        self.assertTrue(report['outputUnknown'])
        self.assertEqual(report['terminal']['outcome'],'outcome_unknown')
        self.assertTrue(report['firstCancellation']['hostReportedConfirmed'])
        self.assertFalse(report['firstCancellation']['confirmed'])
        self.assertNotIn('controllerState',report['commands'][0])
        self.event['actionLabel']=self.end['actionLabel']='elbow/down'
        self.save()
        with self.assertRaisesRegex(ValueError,'unregistered_action'):
            self.check()

    def test_partial_host_feedback_does_not_resolve_an_unknown_trial(self):
        del self.event['action']
        self.event.update(executionState='outcome_unknown', reason='TransientDeviceReadError',
                          cancelAttempted=True, cancelConfirmed=True)
        self.end.update(outcome='outcome_unknown', executionState='outcome_unknown', exitCode=1,
                        cancelAttempted=True, cancelConfirmed=True)
        self.save()
        batch = self.batch(self.attempt())
        session, = batch['evidence']
        self.assertEqual(session['commands'][0]['hostFeedback']['observedPairs'], 2)
        self.assertTrue(session['firstCancellation']['hostReportedConfirmed'])
        self.assertFalse(session['firstCancellation']['confirmed'])
        self.assertEqual(session['firstCancellation']['reason'], 'TransientDeviceReadError')
        self.assertEqual(batch['statusCounts'], {'observed': 1, 'pending': 9})
        self.assertEqual((batch['trialsWithUnknownOutput'], batch['trialsWithOutput']), (1, 0))
        self.assertIsNone(batch['trials'][0]['nonzeroOutput'])
        self.assertEqual(batch['trials'][0]['firstStop']['reason'], 'TransientDeviceReadError')
        self.assertFalse(batch['evaluationComplete'])

    def test_camera_stop_preserves_previous_polls_and_separates_cancel_from_read_error(self):
        self.rows, self.event = self.fixture.recording(track_stops=True)
        action = self.event.pop('action')
        now, sample = 1.28, self.rows[1]
        trace = []
        poll = runner.VisualControl(lambda: sample, .69, .69, clock=lambda: now).feedback(
            self.fixture.label, .5, trace)
        for now, sample in ((1.31, self.rows[1]), (1.5, self.rows[2]), (1.55, self.rows[2]),
                            (1.7, dict(fault=True, action='hold'))):
            poll(action['request'], 1.3)
        self.event.update(executionState='outcome_unknown', reason='TimeoutError', motionFeedback=trace,
                          observedRunningPairs=1, cancelAttempted=True, cancelConfirmed=False)
        self.end.update(outcome='outcome_unknown', executionState='outcome_unknown', exitCode=1,
                        cancelAttempted=True, cancelConfirmed=False)
        self.save()
        batch = self.batch(self.attempt())
        session, = batch['evidence']
        votes = session['commands'][0]['hostFeedback']
        self.assertEqual((votes['polls'], votes['observedPairs']), (4, 1))
        self.assertEqual(votes['lastPoll']['frames'], [None, None])
        self.assertEqual(session['firstCancellation']['reason'], 'observation_expired_or_camera_stopped')
        self.assertEqual(batch['trials'][0]['firstStop']['reason'], 'TimeoutError')
        self.assertEqual(batch['trialsWithUnknownOutput'], 1)
        for change in (dict(frames=['side:3', None]), dict(decision='continue'), dict(postAckPair=True)):
            self.event['motionFeedback'] = [*trace[:-1], dict(trace[-1], **change)]
            self.save()
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.check()

    def test_reject_end_mismatch_or_changed_source(self):
        original = deepcopy(self.end)
        for edit in (dict(outcome='device_stopped'),dict(commandId='other'),dict(ownedNonzeroEvents=True),
                     dict(finalCursor=3),dict(submitted=2),dict(dispatchAttempted=False),
                     dict(cancelAttempted=True),dict(policyExitCode=1)):
            self.end = dict(original,**edit)
            self.save()
            with self.subTest(edit=edit),self.assertRaises(ValueError):
                self.check()
        self.end=original
        self.save()
        a=self.attempt()
        self.end.update(extra='changed')
        self.save()
        with self.assertRaisesRegex(ValueError,'session_changed'):
            self.batch(a)

    def test_reject_reordered_or_unbound_trial_and_budget_drift(self):
        a=self.attempt()
        for rows in ([a,a],[dict(a,trialId='02')],[dict(a,intervention=0)],
                     [dict(a,sessions=a['sessions']*2)],[dict(trialId='01',status='missing',reason='')]):
            with self.assertRaises(ValueError):
                self.batch(*rows)
        with self.assertRaisesRegex(ValueError,'registration_changed'):
            audit.audit_ten(self.raw,'0'*64,[],cli.execution_profiles)
        self.plan['seconds']=55
        self.save()
        with self.assertRaisesRegex(ValueError,'unregistered_session_or_policy'):
            self.batch(self.attempt())
        del self.plan['seconds'],self.plan['pickTrial']
        self.save()
        with self.assertRaisesRegex(ValueError,'unregistered_session_or_policy'):
            self.batch(self.attempt())

    def test_no_double_counting_across_sessions(self):
        a=self.check()
        with self.assertRaisesRegex(ValueError,'reused_session'):
            audit.summarize([a,a])
        b=deepcopy(a)
        b['sessionId']='second'
        with self.assertRaisesRegex(ValueError,'reused_frame'):
            audit.summarize([a,b])
        b['frameIds']=[['other:1','near:01']]
        with self.assertRaisesRegex(ValueError,'reused_frame'):
            audit.summarize([a,b])
        b['frameIds']=[['other:1','different:1']]
        with self.assertRaisesRegex(ValueError,'reused_command'):
            audit.summarize([a,b])
        b['commands'][0].update(commandId='second')
        with self.assertRaisesRegex(ValueError,'reused_ordinal'):
            audit.summarize([a,b])
        b['commands'][0].update(ordinal=2)
        with self.assertRaisesRegex(ValueError,'overlapping_outputs'):
            audit.summarize([a,b])
        b['commands'][0].update(first=3,last=4)
        self.assertEqual(audit.summarize([b,a])['sessions'],2)
        self.assertEqual(audit.summarize([a,b],ordered=True)['sessions'],2)
        with self.assertRaisesRegex(ValueError,'trial_order_disagrees_with_controller'):
            audit.summarize([b,a],ordered=True)
        b['bootId']='b'*32
        self.assertEqual(audit.summarize([b,a],ordered=True)['sessions'],2)

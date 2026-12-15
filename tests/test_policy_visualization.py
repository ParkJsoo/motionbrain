"""Recorded decisions cannot become fresh observations or foreign action outcomes."""
import json
from pathlib import Path
import tempfile
import unittest

from learning.policy_visualization import JsonLines, PolicyTrace, display_state


class PolicyVisualizationTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.command = dict(kind='pulse', motor=3, pwm=95, percent=0, targetDegrees=0, durationMs=550)
        self.plan = dict(controllerBootId='b'*32, gripperBootId='near', maxAge=.69, maxSkew=.69,
                         profiles={'elbow/down': {'command': self.command}},
                         responsePolicy={'sha256': 'c'*64})
        (self.root/'plan.json').write_text(json.dumps(self.plan))
        self.decisions = [self.decision(i, at, sy) for i, at, sy in
                          [(0, .6, 10), (1, .7, 12), (2, 1.9, 16), (3, 2.1, 18)]]
        request = dict(self.command, commandId='a'*32, bootId='b'*32)
        record = dict(motor=3, kind='pulse', durationMs=550, endedAtMs=651, targetReached=False,
                      ordinal=1, state='timed_out', outputOff=True, percent=0, overrunMs=1,
                      requestedPwm=95, targetDegrees=0., commandId='a'*32, startedAtMs=100,
                      reason='deadline_exceeded', bootId='b'*32, elapsedMs=551)
        self.result = dict(commandId='a'*32, executionState='known_terminal', reason='controller_output_off',
                           actionLabel='elbow/down', dispatchAttempted=True,
                           admissionPairs=[[f'{self.root.name}:{i}', f'near:{i}'] for i in (0, 1)],
                           action=dict(request=request, record=record,
                                       startHostBounds={'earliest': 1., 'latest': 1.01},
                                       outputOffHostBounds={'earliest': 1.5, 'latest': 1.7}))
        self.write()

    def decision(self, index, at, sy):
        clock = dict(sourceEarliest=at, sourceLatest=at+.01, availableAt=at+.02)
        return dict(frameId=f'{self.root.name}:{index}', nearFrameId=f'near:{index}',
                    extClock=clock, nearClock=clock.copy(), decidedAt=at+.03,
                    action='elbow/down', modelAction='elbow/down',
                    features=dict(sx=0., sy=sy, nx=0., ny=0., gap=100.),
                    predictedDelta=[0., 6., 0., 0., 0.],
                    candidateVerifiedOffAt=.1 if at < 1 else 1.8)

    def write(self):
        (self.root/'decisions.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in self.decisions))
        (self.root/'actions.jsonl').write_text(json.dumps(self.result)+'\n')

    def snapshot(self, mode='replay'):
        return PolicyTrace(self.root).snapshot(mode=mode, source_now=2.2, unix_now=100.)

    def test_observed_delta_uses_bound_precommand_and_post_off_pairs(self):
        command = self.snapshot()['commands'][0]
        self.assertEqual('observed_after_off', command['outcomeStatus'])
        self.assertEqual(6., command['measuredDelta']['sy'])
        self.assertEqual(0., command['absoluteError']['sy'])

    def test_controller_completion_does_not_confirm_a_late_host_cancel(self):
        self.assertEqual('not_recorded', self.snapshot()['commands'][0]['hostCancelStatus'])
        self.result.update(cancelAttempted=True, cancelConfirmed=False)
        self.result['action']['record'].update(state='completed', reason='duration_elapsed',
                                               endedAtMs=650, elapsedMs=550, overrunMs=0)
        self.write()
        command = self.snapshot()['commands'][0]
        self.assertEqual('completed', command['terminal']['state'])
        self.assertEqual('unconfirmed', command['hostCancelStatus'])
        self.assertEqual('observed_after_off', command['outcomeStatus'])

    def test_host_cancel_requires_both_confirmation_and_matching_terminal(self):
        self.result.update(cancelAttempted=True, cancelConfirmed=True)
        for reason, expected in [('operator_override', 'unconfirmed'), ('cancelled', 'confirmed')]:
            self.result['action']['record'].update(state='cancelled', reason=reason)
            self.write()
            self.assertEqual(expected, self.snapshot()['commands'][0]['hostCancelStatus'])
        self.result.update(executionState='outcome_unknown', action=None)
        self.write()
        self.assertEqual('unconfirmed', self.snapshot()['commands'][0]['hostCancelStatus'])
        for attempted in (False, 1):
            self.result.update(cancelAttempted=attempted)
            self.write()
            with self.assertRaisesRegex(ValueError, 'invalid_cancel_flags'):
                self.snapshot()

    def test_delayed_or_reused_post_off_observation_cannot_complete_outcome(self):
        self.decisions[-1]['nearFrameId'] = self.decisions[-2]['nearFrameId']
        self.write()
        self.assertEqual('waiting_for_post_off_pairs', self.snapshot()['commands'][0]['outcomeStatus'])
        self.decisions[-1]['nearFrameId'] = 'near:3'
        self.decisions[-1]['decidedAt'] += 1
        self.write()
        self.assertEqual('waiting_for_post_off_pairs', self.snapshot()['commands'][0]['outcomeStatus'])

    def test_foreign_command_or_changed_prediction_link_is_rejected(self):
        self.result['action']['request']['bootId'] = 'd'*32
        self.write()
        with self.assertRaisesRegex(ValueError, 'action_epoch_mismatch'):
            self.snapshot()
        self.result['action']['request']['bootId'] = 'b'*32
        self.decisions[1]['decidedAt'] = 1.1
        self.write()
        with self.assertRaisesRegex(ValueError, 'admission_observation_mismatch'):
            self.snapshot()

    def test_display_expires_when_exporter_stops_and_replay_stays_explicit(self):
        live = self.snapshot('live')
        self.assertEqual('fresh', display_state(live, 100.))
        self.assertEqual('stale', display_state(live, 101.))
        self.assertEqual('stale', display_state(live, 99.))
        self.assertEqual('replay', display_state(self.snapshot(), 10000.))

    def test_partial_append_is_ignored_until_complete_and_truncation_fails(self):
        path = self.root/'append.jsonl'
        path.write_text('{"a":')
        log = JsonLines(path)
        log.update()
        self.assertEqual([], log.rows)
        with path.open('a') as stream:
            stream.write('1}\n')
        log.update()
        self.assertEqual([{'a': 1}], log.rows)
        path.write_text('')
        with self.assertRaisesRegex(ValueError, 'truncated'):
            log.update()

    def test_unverified_terminal_is_preserved_without_inferred_outcome(self):
        self.result['executionState'] = 'unknown'
        self.result['action'] = None
        self.write()
        command = self.snapshot()['commands'][0]
        self.assertEqual('unverified', command['outcomeStatus'])
        self.assertNotIn('measuredDelta', command)

    def test_running_record_cannot_be_presented_as_verified_off(self):
        self.result['action']['record'].update(state='running', outputOff=False)
        self.write()
        with self.assertRaisesRegex(ValueError, 'action_off_not_verified'):
            self.snapshot()

    def test_missing_detection_is_preserved_as_coordinate_free_observation(self):
        self.decisions[-1].update(features=None, action='hold', reason='missing_object')
        self.write()
        snapshot = self.snapshot()
        self.assertEqual({}, snapshot['observation']['coordinates'])
        self.assertEqual('hold', snapshot['observation']['action'])

    def test_missing_prediction_does_not_hide_independent_measurement(self):
        self.decisions[1].pop('predictedDelta')
        self.write()
        command = self.snapshot()['commands'][0]
        self.assertEqual('observed_after_off', command['outcomeStatus'])
        self.assertEqual(6., command['measuredDelta']['sy'])
        self.assertEqual('prospective_prediction_missing', command['predictionStatus'])
        self.assertNotIn('absoluteError', command)

    def test_unknown_later_dispatch_cannot_contaminate_previous_outcome(self):
        with (self.root/'actions.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(commandId='next', actionLabel='elbow/down',
                executionState='outcome_unknown', dispatchAttempted=True, action=None))+'\n')
        command = self.snapshot()['commands'][0]
        self.assertEqual('unverified_later_dispatch', command['outcomeStatus'])
        self.assertNotIn('measuredDelta', command)

    def test_other_camera_boot_and_reordered_decisions_are_rejected(self):
        self.decisions[-1]['nearFrameId'] = 'other:3'
        self.write()
        with self.assertRaisesRegex(ValueError, 'observation_epoch_mismatch'):
            self.snapshot()
        self.decisions[-1]['nearFrameId'] = 'near:3'
        self.decisions.reverse()
        self.write()
        with self.assertRaisesRegex(ValueError, 'observation_order_mismatch'):
            self.snapshot()

    def test_expired_admission_and_skewed_live_pair_are_not_qualified(self):
        self.decisions[0]['extClock'].update(sourceEarliest=.1, sourceLatest=.11)
        self.write()
        with self.assertRaisesRegex(ValueError, 'admission_observation_mismatch'):
            self.snapshot()
        self.decisions[0] = self.decision(0,.6,10)
        self.decisions[-1]['nearClock'].update(sourceEarliest=1.4,sourceLatest=1.41)
        self.write()
        self.assertEqual('stale',self.snapshot('live')['state'])


if __name__ == '__main__':
    unittest.main()

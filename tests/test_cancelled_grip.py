import unittest
from copy import deepcopy
from unittest.mock import patch

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_PREFIX
from learning.cancelled_grip import review
from learning.table_grip import CLOSE
from tests.test_table_grip import opened


def frame(i, when, moving=False):
    clock = dict(sourceEarliest=when, sourceLatest=when+.01, availableAt=when+.02)
    f = dict(opened(), sideTracking='paired_markers', sideOverlapDepth=[61]*3)
    if not moving:
        f.update(gap=100, contourDistances=[14, 24], nx=0)
    return dict(frameId=f'side:{i}', nearFrameId=f'cam:{i}', extClock=clock, nearClock=clock,
                decidedAt=when+.03, action=CLOSE if moving else 'hold', features=f, candidateVerifiedOffAt=1.,
                reason='table_close_trial' if moving else 'stationary')


class CancelledGripTest(unittest.TestCase):
    def setUp(self):
        req = dict(bootId='boot', commandId=V2_CLOSE_PREFIX+'1'*24,
                   kind='pulse', motor=1, pwm=-153, durationMs=1500)
        action = dict(record=dict(state='cancelled'), startHostBounds=dict(earliest=2.),
                      outputOffHostBounds=dict(latest=3.))
        result = dict(cancelConfirmed=True, commandId=req['commandId'], action=action)
        self.rows = [dict(request=dict(sequenceProfile=SEQUENCE_V2, action=req),
                          phase='known_terminal', result=result)]
        self.start = [frame(1, 1.6, True), frame(2, 1.8, True)]
        self.stop = [frame(3, 4.), frame(4, 4.2)]
        self.receipt = dict(deepcopy(result), actionLabel=CLOSE,
                            admissionPairs=[[t['frameId'], t['nearFrameId']] for t in self.start])
        self.receipt.update(offConfirmedAt=1., alignedPoseAdmissions=[deepcopy(self.receipt['admissionPairs'])])
        self.before = dict(capability=dict(bootId='boot'), outputs=dict(last=7))
        motor = dict(enabled=False, speed=0, directionBits=0, pwmDutyRaw=0)
        status = dict(state='IDLE', motorEnabled=False, lastCommand=dict(type='disarm', success=True),
                      motors={f'M{i}': motor.copy() for i in range(1, 6)})
        self.snapshots = [dict(at=n, actions=self.before['capability'], outputs=self.before['outputs'],
                               status=deepcopy(status), leases=dict(opsArmed=False, bootId='boot'),
                               cameraBoot='cam') for n in (10, 11)]
        mock = patch('learning.cancelled_grip.verify_cancelled_before')
        self.verify = mock.start()
        self.addCleanup(mock.stop)

    def check(self, reason):
        report = review(None, self.rows, {}, self.before, self.receipt, self.start, self.stop, self.snapshots)
        self.assertEqual(report['reason'], reason)
        self.assertFalse(report['controlEligible'] or report['executionAuthorized'] or report['trainingEligible'])
        self.assertNotIn('command', report)
        return report

    def test_evidence_never_authorizes(self):
        r = self.check('cancelled_close_release_unsupported')
        self.assertTrue(r['cancelVerified'] and r['openPoseVerified'] and r['stoppedPoseVerified'])
        self.verify.assert_called_once_with(None, self.rows, {}, self.before)

    def test_latest_cancel_must_be_table_close(self):
        for update in [dict(motor=3), dict(pwm=153), dict(commandId='other')]:
            row = deepcopy(self.rows[0])
            row['request']['action'].update(update)
            self.rows.append(row)
            self.check('table_close_required')
            self.rows.pop()
        self.rows[0]['result']['action']['record']['state'] = 'completed'
        self.check('confirmed_cancel_required')

    def test_only_the_verified_admission_is_accepted(self):
        self.receipt['alignedPoseAdmissions'].append([])
        self.check('admission_mismatch')
        self.receipt['alignedPoseAdmissions'].pop()
        self.start[0]['candidateVerifiedOffAt'] = .9
        self.check('admission_off_mismatch')
        self.start[0]['candidateVerifiedOffAt'] = 1.
        self.start[0]['features']['nearBox'][0] -= 100
        self.check('open_pose_unverified')

    def test_reused_frames_and_activity_cannot_verify_a_stop(self):
        for k in ('activeAcknowledgedAt', 'closeCommandId'):
            self.stop[-1][k] = 'stale'
            self.check('pair_time_or_activity')
            del self.stop[-1][k]
        for key in ('nearFrameId', 'frameId'):
            self.stop = [frame(3, 4.), frame(4, 4.2)]
            for a, b in zip(self.start, self.stop):
                b[key] = a[key]
            self.check('reused_frame')
        self.stop[0]['frameId'], self.stop[1]['frameId'] = 'new:1', 'new:2'
        self.assertTrue(self.check('cancelled_close_release_unsupported')['stoppedPoseVerified'])

    def test_wrong_receipt_or_history(self):
        self.verify.side_effect = ValueError('v2_cancel_record_required')
        self.check('v2_cancel_record_required')
        self.receipt['commandId'] = 'old'
        self.check('receipt_mismatch')

    def test_mixed_boot_output_or_disarm(self):
        self.snapshots[1]['leases']['bootId'] = 'other'
        self.check('snapshot_epoch_changed')
        self.snapshots[1]['leases']['bootId'] = 'boot'
        self.snapshots[1]['outputs'] = dict(last=9)
        self.check('snapshot_epoch_changed')
        self.snapshots[1]['outputs'] = self.before['outputs']
        self.snapshots[1]['status']['motors']['M1']['speed'] = 1
        self.check('idle_off_unverified')

    def test_no_selection_around_missing_evidence(self):
        self.stop.append(dict(frame(5, 4.4), features=None))
        r = self.check('stopped_landmarks_missing')
        self.assertTrue(r['openPoseVerified'])
        self.stop[-1]['nearFrameId'] = 'different:5'
        self.check('camera_boot_changed')
        self.start.reverse()
        self.check('admission_mismatch')

    def test_post_off_observations_and_object(self):
        self.stop[0] = frame(3, 3.5)
        self.check('pair_time_or_activity')
        self.stop[0] = frame(3, 4.)
        self.stop[1]['features']['nearBox'][0] += 5
        self.check('object_moved')
        self.stop[1] = frame(4, 4.2)
        self.stop[1]['features']['gap'] = 120
        self.check('opening_room_unverified')
        self.stop[1]['features'].update(gap=100, contourDistances=[3, 21])
        self.check('contact_unresolved')

    def test_no_frame_skips_or_one_sided_change(self):
        self.stop[-1]['frameId'] = 'side:7'
        self.check('pair_gap')
        self.stop[-1] = frame(4, 4.2)
        self.stop[-1]['features']['contourDistances'] = [10, 28]
        self.check('bilateral_change_unverified')

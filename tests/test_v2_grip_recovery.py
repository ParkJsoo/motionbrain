"""임시 V2 원장으로 취소 2건과 수동 이력을 재현한다. 실제 장비·운영 원장을 열지 않는다."""
from copy import deepcopy
import unittest
from unittest.mock import patch

from learning.action_execution import BoundedActionExecutor, _action_evidence
from learning.dual_view_policy import VisualControl
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.m3_sequence_maintenance import append_manual_checkpoint
from learning.v2_grip_recovery import review
from tests import test_m3_sequence_maintenance as maint
from tests.test_cancelled_grip import frame
from tests.test_partial_release import poses, recovery
from tests.test_table_grip import OPEN
from tools.review_v2_grip_recovery import replay

BOOT = '7'*32
CAMERA = 'a'*32


def _manual(case, other):
    data = maint.evidence(BOOT)
    log = data['outputs']['entries']
    for m, pwm in [(2 if other else 1, -10), (1, 0), (1, 10), (1, 0)]:
        log.append(dict(sequence=len(log)+1, actionOrdinal=0, motor=m, pwm=pwm,
                        atMs=1000+len(log)*50, reason='driver_write'))
    log.extend(dict(sequence=9+i, actionOrdinal=0, motor=i, pwm=0, reason='forced_off', atMs=1500)
               for i in range(1, 6))
    case.reader.capability.side_effect = [data['initialCapability'], data['capability']]
    case.reader.output_status.side_effect = [maint._status(BOOT, 14, t) for t in (1600, 1700)]
    case.reader.outputs.return_value = data['outputs']
    with patch('learning.m3_maintenance.time') as clock:
        clock.monotonic.side_effect = [30., 30.3]
        append_manual_checkpoint(case.db, case.reader)


def _cancel_open(case, plan):
    boot = plan['controllerBootId']
    row, err = case.reserve(case.db, maint.proposal(10, bootId=boot, motor=1, pwm=153, durationMs=1500))
    case.assertIsNone(err)
    result = maint.stopped(row['request']['action'], cancelled=True)
    action = result['action']
    output = action['outputLog']
    output.update(bootId=boot)
    output['entries'][0].update(motor=1, pwm=10)
    common = dict(clockId='host', evidenceRef='host-journal:causal-http')
    action['startHostBounds'].update(**common, earliest=30.96, method='submit_round_trip')
    action['outputOffHostBounds'].update(**common, earliest=30.96, method='terminal_round_trip')
    result.update(lookupOutstandingAtCancel=True,
                  cancelHostBounds=dict(common, earliest=31.03, latest=31.1, method='cancel_round_trip'))
    case.db.save(row['commandId'], 'known_terminal', result)
    before = maint.evidence(boot)
    before['outputs']['entries'].extend(output['entries'])
    before.update(terminalRecord=dict(action['record'], taskSuccess=None, visuallySettled=None),
                  initialStatus=maint._status(boot, 11, 1300), outputStatus=maint._status(boot, 11, 1400))
    for key in ('initialCapability', 'capability'):
        before[key].update(sequenceLocked=True, recordCount=1)
    case.maintain(maint.evidence(BOOT), cancelled_before=before)


def _normal(case):
    row, err = case.reserve(case.db, maint.proposal(11, bootId=BOOT, motor=1, pwm=153, durationMs=1500))
    case.assertIsNone(err)
    req = row['request']['action']
    record = dict(req, ordinal=1, state='completed', reason='duration_elapsed', startedAtMs=2000,
                  endedAtMs=3397, elapsedMs=1397, overrunMs=0, outputOff=True, targetReached=False)
    record['requestedPwm'] = record.pop('pwm')
    log = maint.evidence(BOOT)['outputs']
    output = [dict(sequence=14+i, motor=1, actionOrdinal=1, atMs=2000+50*i, pwm=min(10*i, 153),
                   reason='driver_write') for i in range(1, 17)]
    output.extend(dict(sequence=31+i, motor=m, actionOrdinal=1, atMs=3397, pwm=0, reason='forced_off')
                  for i,m in enumerate((1, 1, 2, 3, 4, 5)))
    log.update(entries=output)
    common = dict(clockId='host', evidenceRef='host-journal:causal-http', earliest=31.)
    action = _action_evidence(req, record, log, dict(common, method='submit_round_trip', latest=31.03),
                              dict(common, method='terminal_round_trip', latest=32.46))
    result = BoundedActionExecutor._result(row['commandId'], 'known_terminal', 'controller_output_off',
                                           True, action=action)
    case.db.save(row['commandId'], 'known_terminal', result)
    return result


def _pair(i, t, f):
    row = frame(i, t)
    return dict(row, nearClock=row['nearClock'].copy(), features=deepcopy(f), nearFrameId=f'{CAMERA}:{i}')


def _window(report, before=True, previous=None):
    cursor, t, num = (14, 30.75, 20) if before else (36, 33.2, 28)
    off = t-(.05 if before else .7)
    pairs = [dict(_pair(num+i, t+i*.1, poses()[int(before)]), candidateVerifiedOffAt=off,
                  previousCommandId=previous, action=OPEN if before else 'hold', modelAction=OPEN if before else 'hold') for i in range(2)]
    def snapshot(at):
        state = maint._status(BOOT, cursor, int((at-28.9)*1000))
        state.update(state='ARMED')
        state['shoulderAngle']['angleDeg'] = 214.5
        return dict(at=at, state=state)
    return dict(clockId='host', configurationSha256='e'*64, manualSha256=report['manualSha256'], maintenanceSha256=report['maintenanceSha256'],
                cameraBoot=CAMERA, pairs=pairs, off=snapshot(off), endOff=snapshot(t+.15))


class RecoveryTest(unittest.TestCase):
    def setUp(self):
        self.case = maint.MaintenanceSequenceTests()
        self.addCleanup(self.case.doCleanups)
        self.case.setUp()
        self.plan = recovery(self.case)
        self.plan['external'] = dict(viewConfigurationId=LEGACY_SIDE_VIEW, configurationSha256='e'*64)
        _cancel_open(self.case, self.plan)

    def check(self, **kwargs):
        db = self.case.db
        rows = db.records()
        result = review(db.connection, rows, {}, self.plan, **kwargs)
        self.assertFalse(result['controlEligible'] or result['executionAuthorized'] or result['trainingEligible'])
        self.assertEqual(result['action'], 'hold')
        self.assertEqual(db.records(), rows)
        return result

    def test_manual_output_is_not_normal_release(self):
        self.assertFalse(self.check()['historyVerified'])
        _manual(self.case, False)
        r = self.check()
        self.assertTrue(r['historyVerified'])
        self.assertFalse(r['releaseOutputVerified'] or r['recoveryVerified'])
        self.assertEqual(r['manualCursor'], 14)
        self.assertEqual(r['reason'], 'fresh_post_manual_observations_required')
        before = _window(r)
        self.assertTrue(self.check(before=before)['openingRoomVerified'])
        for change in [lambda w: w.update(manualSha256='0'*64),
                       lambda w: w['off']['state'].update(uptimeMs=1500),
                       lambda w: w.update(configurationSha256='f'*64),
                       lambda w: w['off']['state']['outputProof'].update(sequenceAfter=15),
                       lambda w: w['pairs'][1]['nearClock'].update(sourceEarliest=30.851),
                       lambda w: w['pairs'][1].update(features=poses()[0]),
                       lambda w: w['pairs'][0].update(activeCommandId='other'),
                       lambda w: w['pairs'][1].update(nearFrameId=CAMERA+':20'),
                       lambda w: w['endOff'].update(at=31.6)]:
            w = deepcopy(before)
            change(w)
            self.assertFalse(self.check(before=w)['openingRoomVerified'])
        self.plan['tableGrip']['cancelledClose']['historySha256'] = '1'*64
        self.assertFalse(self.check()['historyVerified'])

    def test_other_manual_joint_rejected(self):
        _manual(self.case, True)
        self.assertEqual(self.check()['reason'], 'manual_grip_sequence_required')

    def test_offline_replay_reads_the_locked_snapshot_without_changes(self):
        _manual(self.case, False)
        expected = self.check()
        self.case.db.close()
        path, = self.case.root.glob('*.db')
        saved = path.read_bytes()
        self.assertEqual(replay(path, self.plan), expected)
        self.assertEqual(saved, path.read_bytes())

    def test_isolated_release_needs_both_output_and_separation(self):
        _manual(self.case, False)
        r = self.check()
        before = _window(r)
        result = _normal(self.case)
        cid = result['commandId']
        ids = [[p['frameId'],p['nearFrameId']] for p in before['pairs']]
        receipt = dict(result, actionLabel=OPEN, observedRunningPairs=3, offConfirmedAt=before['off']['at'],
                       admissionPairs=ids, alignedPoseAdmissions=[ids])
        active = [dict(_pair(i+22, t, poses()[1]), activeCommandId=cid, activeAcknowledgedAt=31.03,
                       action=OPEN, modelAction=OPEN, lastDissent={}, lastUnsafeHold=0.,
                       reason='visual_continue', motionDecision='continue') for i,t in enumerate((31.2, 31.7, 32.22))]
        active[-1]['features'].update(sx=10, sy=63, gap=114., contourDistances=[24., 20.])
        trace = receipt['motionFeedback'] = []
        sample, now = before['pairs'][-1], 31.
        control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
        feedback = control.feedback(OPEN, receipt['offConfirmedAt'], trace, sequence_v2=True)
        for sample in active:
            now = sample['decidedAt']+.01
            self.assertEqual(feedback(result['action']['request'], 31.03), 'continue')
        release = dict(receipt=receipt, active=active, after=_window(r, False, cid))
        output = self.check(before=before)
        self.assertTrue(output['releaseOutputVerified'], output)
        self.assertFalse(output['recoveryVerified'])
        verified = self.check(before=before, release=release)
        self.assertTrue(verified['recoveryVerified'], verified)
        held = deepcopy(before)
        for pair in held['pairs']:
            pair.update(action='hold', modelAction='hold')
        self.assertFalse(self.check(before=held, release=release)['recoveryVerified'])
        moved, changed = deepcopy(before), deepcopy(release)
        for group in (moved, changed['after']):
            for key in ('off', 'endOff'):
                group[key]['state']['shoulderAngle']['angleDeg'] = 220.
        self.assertFalse(self.check(before=moved, release=changed)['recoveryVerified'])
        late = deepcopy(before)
        late['endOff']['state']['uptimeMs'] = 2001
        self.assertFalse(self.check(before=late, release=release)['recoveryVerified'])
        for change in [lambda v: v['active'].pop(),
                       lambda v: v['active'][0].update(supervisedMotor=1),
                       lambda v: v['active'][1].update(motionDecision='cancel'),
                       lambda v: v['receipt'].update(transitionOutputError='error'),
                       lambda v: v['receipt'].update(observationExpiredAt=31.6),
                       lambda v: v['receipt']['motionFeedback'][0].update(sideStop={}),
                       lambda v: v['receipt']['motionFeedback'][1].update(frames=['else:1', 'cam:9']),
                       lambda v: v['after']['off']['state'].update(uptimeMs=2000),
                       lambda v: v['active'][0].update(action='hold'),
                       lambda v: v['active'][1]['features'].update(gap=116),
                       lambda v: v['active'][1].update(activeCommandId='other'),
                       lambda v: v['active'][1]['nearClock'].update(sourceEarliest=31.702),
                       lambda v: v['after']['pairs'][1].update(previousCommandId='other'),
                       lambda v: v['after']['pairs'][0].update(features=poses()[1]),
                       lambda v: v['after']['endOff']['state']['shoulderAngle'].update(angleDeg=215.),
                       lambda v: v['receipt']['motionFeedback'][1].update(decision='cancel'),
                       lambda v: v['receipt'].update(admissionPairs=[])]:
            v = deepcopy(release)
            change(v)
            report = self.check(before=before, release=v)
            self.assertTrue(report['releaseOutputVerified'])
            self.assertFalse(report['recoveryVerified'])

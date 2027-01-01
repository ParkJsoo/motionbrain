"""운영 원장이나 모터 없이 V2 취소 정비와 부분 열기의 경계를 검증한다."""
from copy import deepcopy
import unittest
from unittest.mock import patch

from learning.action_execution import V2_CLOSE_PREFIX
from learning.action_journal import digest
from learning.instruction_guard import PARTIAL_RELEASE
from learning.partial_release import PartialReleasePolicy
from learning.table_grip import CLOSE, OPEN, TableGripCatalog, after_grip
from tests import test_m3_sequence_maintenance as maint
from tests import test_table_grip as table
from tests.test_cancelled_grip import frame
from tests.test_table_grip import menu, opened, plan, policy


def poses():
    anchor = dict(opened(), sideTracking='paired_markers', sideOverlapDepth=[61]*3,
                  contourDistances=[34., 30.], leftMargin=34, rightMargin=30)
    part = dict(anchor, closingExtension=True, gap=104., sx=0., sy=73., distalDepth=[97]*3,
                edgeOverlapDepth=[95]*3, sideOverlapDepth=[94]*3, leftMargin=19, rightMargin=15,
                contourDistances=[19., 15.])
    return anchor, part


def recovery(case):
    case.maintain()
    close = V2_CLOSE_PREFIX+'1'*24
    row, error = case.reserve(case.db, maint.proposal(commandId=close, motor=1, pwm=-153, durationMs=1500))
    case.assertIsNone(error)
    result = maint.stopped(row['request']['action'], cancelled=True)
    a = result['action']
    a['outputLog']['entries'][0]['motor'] = 1
    common = dict(clockId='host', evidenceRef='host-journal:causal-http')
    a['startHostBounds'].update(**common, earliest=30.96, method='submit_round_trip')
    a['outputOffHostBounds'].update(**common, earliest=30.96, method='terminal_round_trip')
    result.update(lookupOutstandingAtCancel=True,
                  cancelHostBounds=dict(common, earliest=31.03, latest=31.1, method='cancel_round_trip'))
    case.db.save(close, 'known_terminal', result)
    before = maint.evidence()
    before['outputs']['entries'].extend(a['outputLog']['entries'])
    before.update(terminalRecord=dict(a['record'], taskSuccess=None, visuallySettled=None),
                  initialStatus=maint._status(maint.BOOT, 11, 1300), outputStatus=maint._status(maint.BOOT, 11, 1400))
    for key in ('initialCapability', 'capability'):
        before[key].update(sequenceLocked=True, recordCount=1)
    boot = '8'*32
    proof = case.maintain(maint.evidence(boot), cancelled_before=before)
    camera = 'a'*32
    anchor, part = poses()
    admission = [frame(1, 30.6, True), frame(2, 30.8, True)]
    stopped = [frame(3, 32.), frame(4, 32.2)]
    for i, t in enumerate(admission+stopped):
        t.update(nearFrameId=f'{camera}:{i}', features=deepcopy(anchor if i < 2 else part))
    ids = [[t['frameId'], t['nearFrameId']] for t in admission]
    receipt = dict(result, admissionPairs=ids, alignedPoseAdmissions=[ids], offConfirmedAt=1., actionLabel=CLOSE)
    motor = dict(enabled=False, speed=0, directionBits=0, pwmDutyRaw=0)
    status = dict(state='IDLE', motorEnabled=False, lastCommand=dict(type='disarm', success=True),
                  motors={f'M{i}': motor.copy() for i in range(1, 6)}, uptimeMs=2000,
                  shoulderAngle=dict(available=True, sensorConnected=True, sensorFresh=True,
                                     sensorReady=True, ageMs=5, angleDeg=214.5))
    snapshots = [dict(at=n, actions=before['capability'], outputs=before['outputs'], status=status,
                      leases=dict(opsArmed=False, bootId=maint.BOOT), cameraBoot=camera) for n in (10, 11)]
    event = dict(priorBoot=maint.BOOT, maintenanceSha256=proof['maintenanceSha256'],
                 historySha256=digest(case.db.records()), receipt=receipt, admission=admission,
                 settled=stopped, snapshots=snapshots)
    p = plan(OPEN, close)
    p['tableGrip'].update(openReference=anchor, cancelledClose=event)
    return dict(p, controllerBootId=boot, gripperBootId=camera, taskInstruction=PARTIAL_RELEASE)


class PartialReleaseTest(unittest.TestCase):
    def setUp(self):
        case = maint.MaintenanceSequenceTests()
        self.addCleanup(case.doCleanups)
        case.setUp()
        self.cfg = recovery(case)
        self.db = case.db
        self.boot = self.cfg['controllerBootId']
        self.catalog = menu(self.cfg)
        self.anchor, self.part = poses()
        self.active = dict(label=OPEN, startFeatures=self.part)
        with patch('tests.test_table_grip.TableGripPolicy', PartialReleasePolicy):
            self.policy = policy(self.cfg)

    def test_only_the_first_new_boot_slot(self):
        c = self.catalog
        cid = c.command_id(OPEN, '2'*32)
        with self.assertRaises(ValueError):
            c.request(OPEN, 214.5, self.boot, cid)
        c.check_parent(self.db, self.boot, 5)
        self.assertEqual(c.request(OPEN, 214.5, self.boot, cid)['pwm'], 153)
        for cursor, ordinal in [(6, 1), (5, 2)]:
            with self.assertRaises(ValueError):
                c.check_reservation(dict(sequenceCursor=cursor, sequenceOrdinal=ordinal))
        c.check_reservation(dict(sequenceCursor=5, sequenceOrdinal=1))
        with self.assertRaises(ValueError):
            c.check_reservation(dict(sequenceCursor=5, sequenceOrdinal=1))
        for boot, cursor in [(self.boot, 6), (maint.BOOT, 5)]:
            with self.assertRaises(ValueError):
                c.check_parent(self.db, boot, cursor)
        with self.assertRaises(ValueError):
            c.request(OPEN, 214.5, self.boot, cid)

    def test_control_loop_observes_after_stop_and_does_not_reclose(self):
        self.catalog.check_parent(self.db, self.boot, 5)
        with patch.object(table, 'menu', return_value=self.catalog), patch.object(
                table, 'policy', return_value=self.policy), patch.object(
                table, 'opened', return_value=self.anchor), patch.object(
                table, 'held', return_value=self.part), patch.object(table.v2, 'BOOT', self.boot):
            loop = table.TableGripTest()
            self.assertEqual(loop.cycle(OPEN, self.anchor), 'table_released_close_locked')
            self.assertEqual([r['actionLabel'] for r in loop.rows], [OPEN])

    def test_old_context_and_other_actions_rejected(self):
        with self.assertRaises(ValueError):
            TableGripCatalog(self.cfg)
        with self.assertRaises(ValueError):
            policy(self.cfg)
        for change in [dict(taskInstruction=None), dict(gripperBootId='0'*32),
                       dict(controllerBootId=maint.BOOT), dict(maxActions=2),
                       dict(tableGrip=dict(self.cfg['tableGrip'], action=CLOSE))]:
            with self.assertRaises(ValueError):
                menu(dict(self.cfg, **change))

    def test_changed_history_or_reused_images_block(self):
        for k in ('historySha256', 'maintenanceSha256', 'priorBoot', 'settled'):
            p = deepcopy(self.cfg)
            event = p['tableGrip']['cancelledClose']
            if k == 'settled':
                event[k][-1]['nearFrameId'] = event[k][0]['nearFrameId']
            else:
                event[k] = '0'*len(event[k])
            with self.subTest(k=k), self.assertRaises(ValueError):
                menu(p).check_parent(self.db, self.boot, 5)

    def test_matching_partial_pose_and_bilateral_progress(self):
        decide = self.policy.decide
        self.assertEqual(decide(self.part, eligible=[OPEN])['action'], OPEN)
        for change in [dict(gap=108.), dict(closingExtension=False), dict(bothVisible=False),
                       dict(nearBox=[128, 99, 48, 70]), dict(contourDistances=[3., 16.])]:
            self.assertEqual(decide(dict(self.part, **change), eligible=[OPEN])['action'], 'hold')
        self.assertEqual(decide(self.part, active_action=self.active)['motionDecision'], 'continue')
        for change in [dict(gap=114., contourDistances=[24., 20.]), dict(sx=8., sy=65.),
                       dict(gap=114., sx=7., sy=66., contourDistances=[29., 15.])]:
            self.assertNotIn('motionDecision', decide(dict(self.part, **change), active_action=self.active))

    def test_braking_and_no_automatic_reclose(self):
        decide = self.policy.decide
        brake = dict(self.anchor, gap=128., contourDistances=[31., 27.], sx=16., sy=57.)
        self.assertEqual(decide(brake, active_action=self.active)['motionDecision'], 'planned_stop')
        self.assertEqual(decide(self.anchor, active_action=self.active)['motionDecision'], 'planned_stop')
        self.assertNotIn('motionDecision', decide(self.part, active_action=self.active))
        self.assertEqual(decide(self.part, eligible=[OPEN])['action'], 'hold')
        pairs = [decide(self.anchor, eligible=[OPEN]) for _ in range(2)]
        prior = dict(start=self.part, commandId='release', label=OPEN, releaseOutputVerified=False)
        self.assertEqual(after_grip(prior, pairs, self.catalog), 'table_released_close_locked')
        pairs[1]['reason'] = 'partial_release_unverified'
        self.assertEqual(after_grip(prior, pairs, self.catalog), 'release_unverified')

    def test_stalled_side_after_progress(self):
        decide = self.policy.decide
        moved = dict(self.part, sx=10, sy=63, gap=114, contourDistances=[24, 20])
        self.assertEqual(decide(moved, active_action=self.active)['motionDecision'], 'continue')
        stalled = dict(moved, gap=126, contourDistances=[30, 26])
        self.assertNotIn('motionDecision', decide(stalled, active_action=self.active))

    def test_off_requires_consistent_progress_and_no_reversal(self):
        decide = self.policy.decide
        decide(self.part, active_action=self.active)
        bad = dict(self.anchor, sx=3, sy=70, contourDistances=[22, 18], distalDepth=[94]*3)
        self.assertEqual(decide(bad)['reason'], 'partial_release_unverified')
        self.assertEqual(decide(self.anchor, active_action=self.active)['motionDecision'], 'planned_stop')
        reversed_pose = dict(self.anchor, sx=14, sy=59, gap=124, contourDistances=[29, 25])
        self.assertEqual(decide(reversed_pose)['reason'], 'partial_release_unverified')
        for change in [dict(leftMargin=19), dict(rightMargin=15), dict(distalDepth=[88]*3)]:
            self.assertEqual(decide(dict(self.anchor, **change))['reason'], 'partial_release_unverified')

"""합성 양안·제어기 기록으로 후반 전이와 보류를 분리한다."""
import copy
import hashlib
import io
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
from PIL import Image

from learning import postclose_cycle as cycle
from learning.action_execution import BoundedActionExecutor
from tests.test_action_execution import FakeClock, FakePort
from tests.test_action_port import status
from tests.test_dual_view_policy import command
from tests.test_limited_scene_cycle_assessment import near

BOOT = 'b'*32
PROFILES = {k: dict(command=command(*cycle.ACTIONS[k])) for k in cycle.LABELS}


def off(t, cursor, angle):
    s = status()
    s['shoulderAngle'].update(manualCalibrationUnlock=False, manualGuardBlocked=False,
                              angleDeg=angle, manualDownBoundaryDeg=120, manualUpBoundaryDeg=300)
    s.update(schemaVersion='collection.v1', motorEnabled=False, outputProof=dict(
        schemaVersion='driver_cursor.v1', bootId=BOOT, stable=True, sequenceBefore=cursor, sequenceAfter=cursor))
    return dict(at=t, state=s)


def sample(t, gap, rise, label, parent):
    stamp = dict(sourceEarliest=t, sourceLatest=t+.02, availableAt=t+.05)
    obj = dict(center=[690, 740-rise], bottom=830-rise, upright=True, bbox=[660, 650-rise, 60, 180])
    n = near(gap, version=3)
    return dict(schema=cycle.SCHEMA, viewId=cycle.LEGACY_SIDE_VIEW, referenceHeight=180,
                external=dict(imageSha256='a'*64, object=obj), near=n, nearSha256=n['imageSha256'],
                extClock=stamp, nearClock=stamp.copy(), decidedAt=t+.06, frameId=f'side:{round(t*100)}',
                nearFrameId=f'cam:{round(t*100)}', policyAction=label, action=label, modelAction=label,
                previousCommandId=parent, tipY=610, trackingMode='paired_markers')


def episode():
    rows = [sample(t, 100, 0, cycle.LABELS[0], None) for t in (1., 1.2)]
    for r in rows:
        r.update(stage="close", bankSha256="e"*64)
    start = dict(bankSha256="e"*64, bootId=BOOT, cursor=5, clockId='host', pairs=rows, off=off(.8, 5, 200))
    steps = []
    for i, label in enumerate(cycle.LABELS):
        cid = f'cmd-{i}'
        req = dict(PROFILES[label]['command'], bootId=BOOT, commandId=cid)
        m, sign = cycle.ACTIONS[label]
        rec = dict(req, ordinal=i+1, requestedPwm=req['pwm'], startedAtMs=10000*i, endedAtMs=10000*i+500,
                   elapsedMs=500, overrunMs=0, state='completed', targetReached=m==4, outputOff=True,
                   reason='target_reached' if m==4 else 'duration_elapsed')
        del rec['pwm']
        cursor = 5+2*i
        entries = [dict(sequence=cursor+1+j, atMs=10000*i+offset, motor=m, pwm=pwm,
                        actionOrdinal=i+1, reason='driver_write')
                   for j, (offset, pwm) in enumerate([(20, 10*sign), (500, 0)])]
        log = dict(bootId=BOOT, dropped=0, clockDomain='controller_boot_millis',
                   evidence='driver_write', entries=entries)
        t = rows[-1]['decidedAt']+.05
        action = dict(request=req, record=rec, outputLog=log, outputSequenceBounds=dict(first=cursor+1, last=cursor+2,
                                                                                  evidenceRef='host-journal:'+cid),
                      startHostBounds=dict(clockId='host', earliest=t, latest=t+.01),
                      outputOffHostBounds=dict(clockId='host', earliest=t, latest=t+.55))
        result = dict(commandId=cid, actionLabel=label, executionState='known_terminal', dispatchAttempted=True,
                      motionFeedback=[dict(at=t+.25, acknowledged=t+.01, decision='continue',
                                           frames=[f'side:{round(t*100)+20}',f'cam:{round(t*100)+20}'],
                                           postAckPair=True, modelAction=label, effectiveAction=label)],
                      automaticRetry=False, action=action, admissionPairs=[[r['frameId'],r['nearFrameId']] for r in rows[-2:]])
        following = (cycle.LABELS+('hold',))[i+1]
        rows = [sample(t+.7+j*.25, 100 if i>=3 else 60, 30 if i==1 else 0, following, cid)
                for j in range(2 if i in (0,3) else 14)]
        for r in rows:
            r.update(stage=(cycle.STAGES+('done',))[i+1], bankSha256='e'*64,
                     closeCommandId=cid if i == 0 else None)
        angle = (200,220,200,200,220)[i]
        steps.append(dict(result=result, pairs=rows, off=off(t+.6, cursor+2, angle),
                          endOff=off(rows[-1]['decidedAt']+.01, cursor+2, angle)))
    return start, steps


class PostcloseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = episode()

    def setUp(self):
        self.start, self.steps = copy.deepcopy(self.source)

    def run_history(self, count=5):
        return cycle.replay_postclose(PROFILES, self.start, self.steps[:count])

    def test_frozen_bank_is_view_bound_and_advance_cannot_move(self):
        data = io.BytesIO()
        stages = np.repeat(['close','held_lift','lower','release','retreat'], 2)
        labels = [item for label in cycle.LABELS for item in (label,'advance')]
        images = np.tile(np.array([[0.], [1.]], dtype=np.float32), (5,4608))
        np.savez(data, stages=stages, labels=labels, features=images)
        raw = data.getvalue()
        proposer = cycle.PostcloseProposer(raw, hashlib.sha256(raw).hexdigest(), 'a'*64)

        def vote(color, config='a'*64):
            return proposer.vote('lower', Image.new('RGB',(1920,1080),color),
                                 Image.new('RGB',(320,240),color), view_id=cycle.LEGACY_SIDE_VIEW,
                                 configuration_sha256=config)

        self.assertEqual(vote('black')['action'], 'shoulder/down')
        self.assertEqual(vote('white')['action'], 'hold')
        with self.assertRaises(ValueError):
            vote('black','b'*64)
        with self.assertRaises(ValueError):
            cycle.PostcloseProposer(raw, 'd'*64, 'a'*64)

    def test_every_prefix_and_final_hold(self):
        for i, label in enumerate(cycle.LABELS):
            r = self.run_history(i)
            self.assertEqual(r['action'], label, r)
            self.assertFalse(r['complete'] or r['controlEligible'])
        r = self.run_history()
        self.assertTrue(r['complete'], r)
        self.assertEqual(r['action'], 'hold')
        self.assertFalse(r['controlEligible'])

    def test_observer_keeps_source_and_dissent(self):
        rgb = np.zeros((1080,1920,3), np.uint8)
        rgb[650:830,660:720] = (240,20,100)
        image = np.full((240,320,3), 180, np.uint8)
        for x in (130,190):
            cv2.rectangle(image,(x-5,20),(x+5,95),(30,30,30),-1)
        cv2.rectangle(image,(140,80),(179,120),(100,20,240),-1)
        raw = cv2.imencode('.jpg',image)[1].tobytes()
        sample_row = dict(self.steps[0]['pairs'][0], fault=True)
        pair = cycle.prism_pair(rgb,raw,180,cycle.LEGACY_SIDE_VIEW,sample_row)
        self.assertTrue(pair['fault'])
        self.assertEqual(pair['nearSha256'],hashlib.sha256(raw).hexdigest())
        self.assertEqual(pair['external']['object']['bottom'],830)
        with self.assertRaises(ValueError):
            cycle.prism_pair(rgb,b'',180,cycle.LEGACY_SIDE_VIEW,sample_row,retreat=True)

    def test_actual_pose_and_feedback_must_agree(self):
        self.steps[1]['endOff']['state']['shoulderAngle']['angleDeg'] = 200
        self.assertEqual(self.run_history()['reason'], 'post_stop_target_unverified')
        self.steps[1]['result']['motionFeedback'][0]['activeCommandId'] = 'old'
        self.assertEqual(self.run_history()['reason'], 'motion_feedback_unverified')

    def test_no_lift_without_round_trip(self):
        p = dict(PROFILES)
        del p['shoulder/down']
        self.assertIn('lower_profile_missing', cycle.replay_postclose(p, self.start, self.steps[:1])['blockers'])
        self.steps[0]['endOff']['state']['shoulderAngle']['angleDeg'] = 229.92
        self.assertIn('lift_pose_unsupported', self.run_history(1)['blockers'])

    def test_first_rejected_pair_distinguishes_visibility_from_excess_gap(self):
        for gap, offset, reason in ((62, 0, 'postclose_gap_too_wide'),
                                    (60, 60, 'postclose_visibility_failed'),
                                    (80, 60, 'postclose_visibility_failed')):
            with self.subTest(gap=gap, offset=offset):
                row = self.steps[0]['pairs'][1]
                row['near'] = near(gap, offset, version=3)
                row['nearSha256'] = row['near']['imageSha256']
                result = self.run_history(1)
                self.assertEqual((result['stage'], result['action'], result['reason']), ('close', 'hold', reason))
                failure = result['checks'][-1]['failedPair']
                self.assertEqual(failure['frames'], [row['frameId'], row['nearFrameId']])
                if offset:
                    self.assertNotIn('gapAboveVisibleWidthPx', failure)
                else:
                    self.assertEqual(failure['gapAboveVisibleWidthPx'], 22.)
                    self.assertEqual(failure['limitPx'], 20.)

    def test_gap_equal_to_limit_is_allowed_but_later_excess_stops_each_stage(self):
        self.assertEqual(self.run_history(1)['action'], 'shoulder/up')
        for i in (1, 2):
            with self.subTest(stage=cycle.STAGES[i]):
                original = self.steps[i]['pairs'][5]
                measurement = near(80, version=3)
                self.steps[i]['pairs'][5] = dict(original, near=measurement, nearSha256=measurement['imageSha256'])
                result = self.run_history(i + 1)
                self.steps[i]['pairs'][5] = original
                self.assertEqual(result['reason'], 'postclose_gap_too_wide')
                self.assertEqual(result['action'], 'hold')
                self.assertEqual(result['stage'], cycle.STAGES[i])

    def test_lift_checks_closed_baseline_before_later_pairs(self):
        baseline = self.steps[0]['pairs'][-1]
        rows = self.steps[1]['pairs']
        for row, measurement in ((baseline, near(60, 60, version=3)), (rows[3], near(80, version=3))):
            row.update(near=measurement, nearSha256=measurement['imageSha256'])
        result = cycle.assess_window('lift', baseline, rows, after=self.steps[1]['off']['at'])
        self.assertEqual(result['reason'], 'postclose_visibility_failed')
        self.assertEqual(result['failedPair'], dict(frames=[baseline['frameId'], baseline['nearFrameId']]))

    def test_intermediate_slip_drift_gap_and_occlusion(self):
        for i in (1,2,4):
            for edit in ('drift', 'gap', 'missing'):
                with self.subTest(phase=i, edit=edit):
                    rows = self.steps[i]['pairs']
                    old = copy.deepcopy(rows)
                    if edit == 'drift':
                        obj = rows[5]['external']['object']
                        obj['center'][0] += 9
                        obj['bbox'][0] += 9
                    elif edit == 'gap':
                        del rows[5:9]
                    else:
                        del rows[5]['external']
                    self.assertFalse(self.run_history()['complete'])
                    self.steps[i]['pairs'] = old

    def test_short_hold_and_insufficient_rise(self):
        rows = self.steps[1]['pairs']
        self.assertFalse(cycle.assess_window('lift', self.steps[0]['pairs'][-1], rows[:-1],
                                            after=self.steps[1]['off']['at'])['accepted'])
        rows[5]['external'] = sample(1, 60, 19, 'hold', None)['external']
        self.assertEqual(self.run_history()['reason'], 'insufficient_lift')

    def test_still_high_cannot_open(self):
        self.steps[2]['pairs'][3]['external'] = sample(1, 60, 13, 'hold', None)['external']
        self.assertEqual(self.run_history(3)['reason'], 'object_not_at_saved_table_image_position')

    def test_close_timeout_contract_does_not_extend_to_lift(self):
        for i in (0,1):
            self.steps[i]['result']['action']['record'].update(
                state='timed_out', reason='deadline_exceeded', elapsedMs=501,
                endedAtMs=i*10000+501, overrunMs=1, targetReached=False)
            self.assertEqual(self.run_history()['complete'], i==0)

    def test_invalid_lower_target_blocks_lift(self):
        profiles = copy.deepcopy(PROFILES)
        profiles['shoulder/down']['command']['targetDegrees'] = 100
        result = cycle.replay_postclose(profiles, self.start, self.steps[:1])
        self.assertIn('lower_target_outside_feedback_range', result['blockers'])

    def test_motion_stop_and_repeated_ordinal(self):
        result = self.steps[2]['result']
        result['motionFeedback'].append(dict(sideStop={}, terminalAlreadyObserved=True))
        self.assertEqual(self.run_history()['reason'], 'motion_feedback_unverified')
        result['motionFeedback'].pop()
        a = result['action']
        a['record']['ordinal'] = 1
        for e in a['outputLog']['entries']:
            e['actionOrdinal'] = 1
        self.assertEqual(self.run_history()['reason'], 'nonconsecutive_action_ordinal')

    def test_unbound_baseline_and_missing_retreat_source(self):
        table = copy.deepcopy(self.start['pairs'][-1])
        table['frameId'] = 'wrong:1'
        result = cycle.assess_window('release', table, self.steps[3]['pairs'],
                                     after=self.steps[3]['off']['at'], before_open=self.steps[2]['pairs'][-1])
        self.assertFalse(result['accepted'])
        del self.steps[4]['pairs'][5]['nearSha256']
        self.assertFalse(self.run_history()['complete'])

    def test_real_executor_receipt_from_mock_port(self):
        clock = FakeClock()
        port = FakePort(clock)
        self.start.update(cursor=0, clockId=port.host_clock_id, off=off(.8, 0, 200))
        step = self.steps[0]
        saved = step['result']
        req = saved['action']['request']
        clock.now = saved['action']['startHostBounds']['earliest']
        port.running_reads = 10
        trace = []

        def feedback(request, ack):
            row = saved['motionFeedback'][0]
            trace.append(dict(row, at=clock.now, acknowledged=ack, postAckPair=clock.now-ack >= .2))
            return 'continue'

        with tempfile.TemporaryDirectory() as tmp:
            executor = BoundedActionExecutor(Path(tmp)/'actions.sqlite', port, cycle.Catalog(PROFILES), clock=clock)
            self.addCleanup(executor.close)
            executor.propose(req)
            result = executor.confirm(req['commandId'], confirmed_request=req,
                                      dispatch_guard=lambda _: None, motion_feedback=feedback)
            step['result'] = dict(result, actionLabel=saved['actionLabel'], motionFeedback=trace,
                                  admissionPairs=saved['admissionPairs'])
            for key in ('off','endOff'):
                step[key]['state']['outputProof'].update(sequenceBefore=2, sequenceAfter=2)
            verdict = self.run_history(1)
            self.assertEqual(verdict['action'], 'shoulder/up', (verdict, clock.now, result.get('reason')))
            result['action']['outputSequenceBounds']['evidenceRef'] = 'host-journal:wrong'
            self.assertEqual(self.run_history(1)['action'], 'hold')

    def test_feedback_and_close_context_cannot_be_recycled(self):
        for row in self.steps[0]['pairs']:
            row['closeCommandId'] = 'old'
        self.assertEqual(self.run_history(1)['action'], 'hold')
        result = self.steps[0]['result']
        result['motionFeedback'][0]['frames'] = result['admissionPairs'][0]
        self.assertEqual(self.run_history(1)['reason'], 'motion_feedback_unverified')

    def test_unverified_output_or_reuse(self):
        result = self.steps[1]['result']
        entries = result['action']['outputLog']['entries']
        for target, key, invalid in [(result,'executionState','outcome_unknown'), (result,'cancelAttempted',True),
                                     (result,'automaticRetry',True), (result,'commandId','cmd-0'),
                                     (entries[0],'pwm',-10), (entries[1],'sequence',999),
                                     (self.steps[1]['off']['state']['motors']['M5'],'speed',1),
                                     (self.steps[1]['endOff']['state']['outputProof'],'sequenceAfter',12)]:
            with self.subTest(key=key):
                old = target.copy()
                target[key] = invalid
                self.assertFalse(self.run_history()['complete'])
                target.clear()
                target.update(old)

    def test_release_and_retreat_need_distinct_evidence(self):
        self.steps[4]['pairs'][7]['tipY'] = 650
        self.assertEqual(self.run_history()['reason'], 'retreat_not_clear')
        row = self.steps[3]['pairs'][1]
        row['near'] = near(70, version=3)
        row['nearSha256'] = row['near']['imageSha256']
        self.assertEqual(self.run_history()['reason'], 'release_gap_did_not_increase')

    def test_reject_stale_dissent_wrong_epoch_or_session(self):
        row = self.steps[0]['pairs'][-1]
        for key, invalid in [('action','hold'), ('modelAction','hold'), ('fault',True), ('stage','retreat'), ('bankSha256','a'*64),
                             ('activeCommandId','old'), ('lastDissent',{'shoulder/up':999}),
                             ('previousCommandId','older'), ('viewId','wide'),
                             ('nearFrameId','other:999'), ('decidedAt',row['decidedAt']+1)]:
            old = row.copy()
            row[key] = invalid
            self.assertEqual(self.run_history(1)['action'], 'hold')
            row.clear()
            row.update(old)

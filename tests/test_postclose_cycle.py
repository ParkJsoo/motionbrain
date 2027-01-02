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
from learning.stationary_pick_policy import _near_evidence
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


def slipped_object():
    """턱 사이에 보이지만 닫기 때보다 위로 밀린 물체."""
    image = np.full((240, 320, 3), 180, np.uint8)
    for x in (130, 190):
        cv2.rectangle(image, (x-5, 20), (x+5, 95), (30, 30, 30), -1)
    cv2.rectangle(image, (140, 36), (179, 76), (100, 20, 240), -1)
    ok, raw = cv2.imencode('.png', image)
    assert ok
    return cycle.NearGripperTipObserver(policy_version=3).observe(raw.tobytes())


def set_jaws(row, gap, half_widths=(8, 8), *, top=80, depth=64, dx=0):
    """근접 영상은 합성 픽셀을 판독한다. 외부 표식 턱의 3열 투영은 별도 합성값이다."""
    image = np.full((240, 320, 3), 180, np.uint8)
    for x, w in zip((160-gap//2, 160+gap//2), half_widths):
        cv2.rectangle(image, (x-w, 20), (x+w, 95), (30, 30, 30), -1)
    cv2.rectangle(image, (140+dx, top), (179+dx, top+40), (100, 20, 240), -1)
    raw = cv2.imencode('.png', image)[1].tobytes()
    n = cycle.NearGripperTipObserver(policy_version=3).observe(raw)
    evidence = _near_evidence(dict(sideJawComponentVerified=True, sideOverlapDepthPx=[depth-1, depth, depth],
                                   sideDistalDepthPx=[depth+1, depth+2, depth+2]), raw, n, check_profile=True)
    row.update(near=n, nearSha256=n['imageSha256'], jawEvidence=evidence)
    row['jawBinding'] = cycle._jaw_binding(row)


def sample(t, gap, rise, label, parent):
    stamp = dict(sourceEarliest=t, sourceLatest=t+.02, availableAt=t+.05)
    obj = dict(center=[690, 740-rise], bottom=830-rise, upright=True, bbox=[660, 650-rise, 60, 180])
    row = dict(schema=cycle.SCHEMA, viewId=cycle.LEGACY_SIDE_VIEW, referenceHeight=180,
                external=dict(imageSha256='a'*64, object=obj),
                extClock=stamp, nearClock=stamp.copy(), decidedAt=t+.06, frameId=f'side:{round(t*100)}',
                nearFrameId=f'cam:{round(t*100)}', policyAction=label, action=label, modelAction=label, lastUnsafeHold=0,
                previousCommandId=parent, tipX=700, tipY=610, trackingMode='paired_markers')
    set_jaws(row, gap)
    return row


def episode(*, simulation=False, offset=0):
    catalog = cycle.Catalog(PROFILES)
    rows = [sample(t+offset, 100, 0, cycle.LABELS[0], None) for t in (1., 1.2)]
    for r in rows:
        if simulation:
            set_jaws(r, 116, top=85, depth=74)
        r.update(stage="close", bankSha256="e"*64, candidateVerifiedOffAt=.8+offset,
                 eligibleActions=catalog.eligible_at(200), lastDissent={})
    start = dict(bankSha256="e"*64, bootId=BOOT, cursor=5, clockId='host', pairs=rows, off=off(.8+offset, 5, 200))
    steps = []
    for i, label in enumerate(cycle.LABELS):
        cid = f'cmd-{i}'
        req = dict(PROFILES[label]['command'], bootId=BOOT, commandId=cid)
        m, sign = cycle.ACTIONS[label]
        rec = dict(req, ordinal=i+1, requestedPwm=req['pwm'], startedAtMs=10000*i, endedAtMs=10000*i+500,
                   elapsedMs=500, overrunMs=0, state='completed', targetReached=m==4, outputOff=True,
                   reason='target_reached' if m==4 else 'duration_elapsed')
        del rec['pwm']
        cursor = 5+6*i
        entries = [dict(sequence=cursor+1, atMs=10000*i+20, motor=m, pwm=10*sign,
                        actionOrdinal=i+1, reason='driver_write')]
        entries.extend(dict(sequence=cursor+1+j, atMs=10000*i+500, motor=j, pwm=0,
                            actionOrdinal=i+1, reason='forced_off') for j in range(1,6))
        log = dict(bootId=BOOT, dropped=0, clockDomain='controller_boot_millis',
                   evidence='driver_write', entries=entries)
        t = rows[-1]['decidedAt']+.05
        action = dict(request=req, record=rec, outputLog=log, outputSequenceBounds=dict(first=cursor+1, last=cursor+6,
                                                                                  evidenceRef='host-journal:'+cid),
                      startHostBounds=dict(clockId='host', earliest=t, latest=t+.01),
                      outputOffHostBounds=dict(clockId='host', earliest=t, latest=t+.55))
        result = dict(commandId=cid, actionLabel=label, executionState='known_terminal', dispatchAttempted=True,
                      transitionOffSequence=cursor,
                      offConfirmedAt=rows[-1]['candidateVerifiedOffAt'],
                      startPoseChecks=[dict(shoulderDeg=(200,200,220,200,200)[i], offConfirmedAt=t-.01)],
                      motionFeedback=[dict(at=t+.25, acknowledged=t+.01, decision='continue', visualDeadline=t+.2+cycle.AGE,
                                           activeCommandId=cid, activeAcknowledgedAt=t+.01, unsafeHoldSinceAdmission=False,
                                           frames=[f'side:{round(t*100)+20}',f'cam:{round(t*100)+20}'],
                                           postAckPair=True, modelAction=label, effectiveAction=label)],
                      automaticRetry=False, action=action, admissionPairs=[[r['frameId'],r['nearFrameId']] for r in rows[-2:]])
        if m == 4:
            result['m4PreflightEvidence'] = dict(schemaVersion='motionbrain.m4_preflight.v1',
                verified=True, request=req.copy(), fullStatusReceipt=dict(status=200,
                json=dict(shoulderAngle=dict(motorDefaultSpeed=100))))
        following = (cycle.LABELS+('hold',))[i+1]
        wait = (1.85 if m == 4 else 1.25) if simulation else .7
        rows = [sample(t+wait+j*.25, 100 if i>=3 else 60, 30 if i==1 else 0, following, cid)
                for j in range(2 if i in (0,3) else 14)]
        angle = (200,220,200,200,220)[i]
        for r in rows:
            r.update(stage=(cycle.STAGES+('done',))[i+1], bankSha256='e'*64,
                     candidateVerifiedOffAt=t+.6, eligibleActions=catalog.eligible_at(angle), lastDissent={},
                     closeCommandId=cid if i == 0 else None)
            if i == 4:
                del r['near'], r['jawEvidence']
                r['retreatDepthPx'] = [-22]*3
                r['jawBinding'] = cycle._jaw_binding(r)
        steps.append(dict(result=result, pairs=rows, off=off(t+.6, cursor+6, angle),
                          endOff=off(rows[-1]['decidedAt']+.01, cursor+6, angle)))
    return start, steps


class PostcloseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = episode()

    def setUp(self):
        self.start, self.steps = copy.deepcopy(self.source)

    def run_history(self, count=5):
        return cycle.replay_postclose(PROFILES, self.start, self.steps[:count])

    def test_gap_and_visibility_alone_do_not_establish_bilateral_proximity(self):
        step = self.steps[0]
        row = step['pairs'][1]
        set_jaws(row, 60, (8, 5))
        self.assertTrue(cycle.assess_window('close', self.start['pairs'][-1], step['pairs'],
                                           after=step['off']['at'])['accepted'])
        report = self.run_history(1)
        self.assertEqual((report['action'], report['reason']), ('hold', 'one_sided_close'))
        self.assertEqual(report['checks'][-1]['failedPair']['frames'], [row['frameId'], row['nearFrameId']])

    def test_each_source_interval_is_bound_to_jaw_measurement(self):
        for key in cycle.CLOCKS:
            stamp = self.steps[0]['pairs'][-1][key]
            original = stamp['sourceEarliest']
            stamp['sourceEarliest'] += .01
            self.assertEqual(self.run_history(1)['reason'], 'jaw_evidence_unbound')
            stamp['sourceEarliest'] = original

    def test_hidden_hold_or_changed_observer_blocks_return_and_final_completion(self):
        for i in (2, 4):
            row = self.steps[i]['pairs'][6]
            for field in ('nearObservationMode', 'sideObservationMode'):
                row[field] = 'fallback'
                self.assertEqual(self.run_history()['reason'], 'observation_mode_changed')
                del row[field]
            row['unsafeMotionCommandId'] = row['previousCommandId']
            self.assertEqual(self.run_history()['reason'], 'unsafe_motion_before_off')
            del row['unsafeMotionCommandId']

    def test_retreat_checks_actual_tip_range_and_both_off_readings(self):
        for axis, value in (('tipX', 690), ('tipY', 400)):
            step = self.steps[-1]
            for row in step['pairs'][::2]:
                row[axis] = value
            self.assertEqual(self.run_history()['reason'], 'retreat_tip_unstable')
            self.steps[-1] = copy.deepcopy(self.source[1][-1])
        step = self.steps[-1]
        for key, angle in (('off', 219.5), ('endOff', 220.5)):
            step[key]['state']['shoulderAngle']['angleDeg'] = angle
        self.assertEqual(self.run_history()['reason'], 'post_stop_drift')
        step['off']['state']['shoulderAngle']['angleDeg'] = 220.32
        self.assertTrue(self.run_history()['complete'])

    def test_gap_upper_bound_must_fit_even_when_shortest_possible_gap_fits(self):
        for key in cycle.CLOCKS:
            step = copy.deepcopy(self.source[1][-1])
            self.steps[-1] = step
            # 650ms 최소 간격에 두 노출 구간의 불확실성 120ms가 더해진다.
            a, b = step['pairs'][-2:]
            t = a[key]['sourceEarliest']
            a[key].update(sourceLatest=t+.04, availableAt=t+.05)
            b[key].update(sourceEarliest=t+.69, sourceLatest=t+.77, availableAt=t+.78)
            b['decidedAt'] = t+.79
            step['endOff']['at'] = t+.8
            self.assertEqual(self.run_history()['reason'], 'observation_gap')

    def test_each_transition_requires_bound_and_consistent_jaw_evidence(self):
        for i, field, value, reason in (
            (0, 'nearContourDistancesPx', None, 'jaw_contours_unverified'),
            (1, 'sideOverlapDepthPx', [40, 50, 40], 'postclose_side_overlap_unverified'),
            (2, 'sideJawComponentVerified', False, 'postclose_side_overlap_unverified'),
            (3, 'nearContourDistancesPx', [4, 20], 'released_contours_not_clear'),
        ):
            with self.subTest(stage=i):
                row = self.steps[i]['pairs'][0]
                original = copy.deepcopy(row)
                row['jawEvidence'][field] = value
                self.assertEqual(self.run_history(i+1)['reason'], 'jaw_evidence_unbound')
                row['jawBinding'] = cycle._jaw_binding(row)
                self.assertEqual(self.run_history(i+1)['reason'], reason)
                self.steps[i]['pairs'][0] = original
        self.steps[0]['pairs'][0]['external']['imageSha256'] = 'd'*64
        self.assertEqual(self.run_history(1)['reason'], 'jaw_evidence_unbound')

    def test_lower_transition_needs_two_ordered_bilateral_hold_references(self):
        closed, raised = (s['pairs'][-1] for s in self.steps[:2])
        step = self.steps[2]

        def test_refs(refs):
            return cycle.assess_transition('lower', self.start['pairs'][-1], step['pairs'],
                                           after=step['off']['at'], hold_references=refs)

        self.assertTrue(test_refs((closed, raised))['accepted'])
        for refs in ((), (closed,), (closed, closed), (raised, closed),
                     tuple(self.steps[0]['pairs']), tuple(self.steps[1]['pairs'][-2:])):
            self.assertFalse(test_refs(refs)['accepted'])
        set_jaws(closed, 60, (8, 5))
        self.assertEqual(test_refs((closed, raised))['reason'], 'one_sided_close')

    def test_planned_lower_stop_cannot_authorize_release_even_at_table(self):
        result = self.steps[2]['result']
        cid = 'auto-m4-204-'+'a'*32
        result.update(commandId=cid, plannedStopAttempted=True, plannedStopConfirmed=True)
        action = result['action']
        action['record'].update(reason='planned_stop', targetReached=False, commandId=cid)
        action['request'].update(commandId=cid)
        action['outputSequenceBounds']['evidenceRef'] = 'host-journal:'+cid
        report = self.run_history(3)
        self.assertEqual((report['action'], report['reason']), ('hold', 'shoulder_not_settled'))

    def test_settled_v2_lower_requires_consistent_stop_flags_speed_and_budget(self):
        # 기존 합성 기록의 하강만 V2로 바꾼다. 250ms 차단 뒤 600ms 정착하고 5축을 끈다.
        profiles = copy.deepcopy(PROFILES)
        step = self.steps[2]
        result = step['result']
        action = result['action']
        record = action['record']
        cid = 'auto-m4-204-'+'a'*32
        result['commandId'] = result['motionFeedback'][0]['activeCommandId'] = cid
        poll = result['motionFeedback'][0]
        poll['at'] += .1
        poll['visualDeadline'] += .1
        poll['frames'] = [f"{view}:{int(seq)+10}" for view, seq in (v.rsplit(':', 1) for v in poll['frames'])]
        action['request']['commandId'] = cid
        record.update(commandId=cid, elapsedMs=850, endedAtMs=record['startedAtMs']+850)
        bounds = action['outputSequenceBounds']
        bounds['evidenceRef'] = 'host-journal:'+cid
        bounds['last'] += 1
        writes = action['outputLog']['entries']
        for entry in writes[1:]:
            entry.update(sequence=entry['sequence']+1, atMs=record['endedAtMs'])
        writes.insert(1, dict(writes[1], motor=4, sequence=bounds['first']+1, atMs=record['startedAtMs']+250))
        action['outputOffHostBounds']['latest'] += .4
        for key in ('off', 'endOff'):
            snapshot = step[key]
            snapshot['at'] += .4
            for field in ('sequenceBefore', 'sequenceAfter'):
                snapshot['state']['outputProof'][field] += 1
        for pair in step['pairs']:
            pair['previousCommandId'] = cid
            pair['candidateVerifiedOffAt'] += .4
            pair['decidedAt'] += .4
            for clock in cycle.CLOCKS:
                for key in pair[clock]:
                    pair[clock][key] += .4
            pair['jawBinding'] = cycle._jaw_binding(pair)

        def replay(*, speed=204, duration=1200, **flags):
            profiles['shoulder/down']['command']['durationMs'] = duration
            record['durationMs'] = action['request']['durationMs'] = duration
            proof = result['m4PreflightEvidence']
            proof['request'] = action['request'].copy()
            proof['fullStatusReceipt']['json']['shoulderAngle']['motorDefaultSpeed'] = speed
            history = self.steps[:2]+[dict(step, result=dict(result, **flags))]
            report = cycle.replay_postclose(profiles, self.start, history)
            return report['action'], report['reason']

        self.assertEqual(replay(), ('hold', 'settling_interval_missing'))
        for flags in (dict(plannedStopAttempted=True, plannedStopConfirmed=False),
                      dict(plannedStopConfirmed=True), dict(plannedStopAttempted=True, plannedStopConfirmed=True)):
            with self.subTest(flags=flags):
                self.assertEqual(replay(**flags), ('hold', 'shoulder_not_settled'))
        for invalid in (dict(speed=100), dict(duration=999), dict(duration=1501)):
            with self.subTest(invalid=invalid):
                self.assertEqual(replay(**invalid), ('hold', 'sequence_shoulder_limits'))
        writes[1]['atMs'] += 1
        self.assertEqual(replay(), ('hold', 'sequence_shoulder_timing_unverified'))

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

        move, stop = vote('black'), vote('white')
        self.assertEqual((move['action'], move['nearestBankRows']), ('shoulder/down', [4]))
        self.assertEqual((stop['proposal'], stop['action'], stop['nearestBankRows']), ('advance', 'hold', [5]))
        with self.assertRaises(ValueError):
            vote('black','b'*64)
        with self.assertRaises(ValueError):
            cycle.PostcloseProposer(raw, 'd'*64, 'a'*64)

    def test_bank_source_indices_cover_all_ties_even_on_conflicting_labels(self):
        stages = ['approach', *cycle.STAGES, 'lower', 'lower', *cycle.STAGES]
        phases = ['held_lift' if s == 'lift' else s for s in stages]
        labels = ['wrist/down', *cycle.LABELS, 'shoulder/down', 'advance', *(['advance'] * 5)]
        images = np.ones((len(labels), 4608), dtype=np.float32)
        images[[0, 3, 6]] = 0.
        for conflict in (False, True):
            with self.subTest(conflict=conflict):
                if conflict:
                    images[7] = 0.
                data = io.BytesIO()
                np.savez(data, stages=phases, labels=labels, features=images)
                raw = data.getvalue()
                sha = hashlib.sha256(raw).hexdigest()
                proposer = cycle.PostcloseProposer(raw, sha, 'a'*64)
                vote = proposer.vote('lower', Image.new('RGB', (1920, 1080)), Image.new('RGB', (320, 240)),
                                     view_id=cycle.LEGACY_SIDE_VIEW, configuration_sha256='a'*64)
                self.assertEqual((vote['bankSha256'], vote['nearestMse']), (sha, 0.))
                self.assertEqual(vote['nearestBankRows'], [3, 6, 7] if conflict else [3, 6])
                self.assertEqual(vote['proposal'], 'ambiguous' if conflict else 'shoulder/down')
                self.assertEqual(vote['action'], 'hold' if conflict else 'shoulder/down')

    def test_replay_cannot_substitute_motion_for_an_explicit_stage_end(self):
        row = self.steps[2]['pairs'][-2]
        row['proposal'] = 'gripper/open'
        self.assertEqual(self.run_history(3)['visualProposal'], 'gripper/open')
        for proposal in ('advance', 'ambiguous', 'shoulder/down', None):
            with self.subTest(proposal=proposal):
                row['proposal'] = proposal
                result = self.run_history()
                self.assertEqual((result['stage'], result['action'], result['complete']),
                                 ('release', 'hold', False))

    def test_every_prefix_and_final_hold(self):
        for i, label in enumerate(cycle.LABELS):
            r = self.run_history(i)
            if i == 3:
                self.assertEqual((r['action'], r['visualProposal']), ('hold', label))
            else:
                self.assertEqual(r['action'], label, r)
            self.assertFalse(r['complete'] or r['controlEligible'])
        r = self.run_history()
        self.assertTrue(r['complete'], r)
        self.assertEqual(r['action'], 'hold')
        self.assertFalse(r['controlEligible'])

    def test_model_open_is_never_physical_load_transfer_evidence(self):
        for delayed in (False, True):
            start, history = episode(simulation=delayed)
            history[2].update(tableSupported=True, loadTransferVerified=True, virtualSupport=dict(supported=True))
            before = cycle.replay_postclose(PROFILES, start, history[:3])
            self.assertEqual(before['action'], 'hold')
            self.assertEqual(before['visualProposal'], 'gripper/open')
            self.assertEqual(before['reason'], 'load_transfer_unverified' if delayed else 'settling_interval_missing')
            self.assertFalse(before['releaseAllowed'] or before['loadTransferVerified'])
            self.assertTrue(before['visualReturnObserved'])
            self.assertFalse(before['visualReleaseObserved'])
            self.assertEqual(before['loadReturn']['position'], 'table_height_between_jaws')
            after = cycle.replay_postclose(PROFILES, start, history)
            self.assertTrue(after['visualReleaseObserved'] and after['complete'])
            self.assertFalse(after['releaseAllowed'] or after['loadTransferVerified'])
            self.assertEqual(after['loadReturn'], before['loadReturn'])
            history[3]['pairs'][0]['fault'] = True
            failed = cycle.replay_postclose(PROFILES, start, history)
            self.assertFalse(failed['visualReleaseObserved'] or failed['complete'])
            self.assertEqual(failed['loadReturn'], before['loadReturn'])

    def test_return_observations_do_not_equate_height_or_angle_with_support(self):
        table = self.start['pairs'][-1]
        def assess(rows, angles=(191.77, 191.77), at=8.):
            return cycle.assess_load_return(table, rows, after=3., decision_at=at,
                                            table_deg=191.77, stopped_degrees=angles)
        for rise, position in ((8, 'above_table_between_jaws'), (6, 'table_height_between_jaws'),
                               (1, 'table_height_between_jaws'), (0, 'table_height_between_jaws')):
            rows = [sample(4.4+.25*i, 60, rise, 'hold', 'lower') for i in range(15)]
            result = assess(rows)
            self.assertEqual(result['position'], position)
            self.assertFalse(result['releaseAllowed'] or result['loadTransferVerified'])
            self.assertEqual(result['support'], 'unknown')
        self.assertEqual(assess(rows, ())['reason'], 'return_angle_unavailable')
        self.assertEqual(assess(rows, (191.77,))['reason'], 'two_off_angles_required')
        self.assertEqual(assess(rows, (190.28, 190.28))['reason'], 'table_pose_lost')
        self.assertEqual(assess(rows, (191.77, 192.0))['reason'], 'post_stop_drift')
        self.assertEqual(assess(rows, at=9.)['reason'], 'expired_return_observation')
        self.assertEqual(assess(rows, at=7.9)['position'], 'unknown')
        self.assertIn('observation_gap', assess(rows[:3]+rows[6:])['blockers'])
        self.assertEqual(assess([])['reason'], 'no_return_pairs')
        self.assertIn('two_new_pairs_required', assess(rows[-1:])['blockers'])
        for field in ('unsafeMotionCommandId', 'activeAcknowledgedAt'):
            table[field] = 'unexpected'
            self.assertEqual(assess(rows)['reason'], 'invalid_table_reference')
            del table[field]
        set_jaws(table, 60)
        self.assertEqual(assess(rows)['position'], 'unknown')
        set_jaws(table, 100)
        rows[1]['previousCommandId'] = 'other'
        self.assertEqual(assess(rows)['reason'], 'invalid_return_observation')
        rows[1]['previousCommandId'] = 'lower'
        set_jaws(rows[2], 60, (8, 5))
        self.assertEqual(assess(rows)['reason'], 'one_sided_close')

    def test_lower_cannot_advance_on_incomplete_or_over_limit_output(self):
        for fault, expected in (
                ('over_limit', 'unverified_action_drive'), ('missing_speed', 'shoulder_drive_limit_unverified'),
                ('lost_axis', 'unverified_five_axis_stop'), ('blocked', 'unverified_or_repeated_action'),
                ('missing_cursor', 'unverified_or_repeated_action'), ('mixed_cursor', 'unverified_or_repeated_action'),
                ('missing_owner', 'motion_feedback_unverified'), ('missing_ack', 'motion_feedback_unverified'),
                ('unsafe_hold', 'motion_feedback_unverified')):
            with self.subTest(fault=fault):
                start, steps = copy.deepcopy(self.source)
                result = steps[2]['result']
                writes = result['action']['outputLog']['entries']
                feedback = result['motionFeedback'][0]
                if fault == 'over_limit':
                    writes[0]['pwm'] = -76
                elif fault == 'missing_speed':
                    del result['m4PreflightEvidence']
                elif fault == 'lost_axis':
                    writes[-1]['motor'] = 4
                elif fault == 'blocked':
                    result['transitionOutputError'] = 'action_stop_late'
                elif fault == 'missing_cursor':
                    del result['transitionOffSequence']
                elif fault == 'mixed_cursor':
                    result['transitionOffSequence'] += 1
                elif fault == 'missing_owner':
                    del feedback['activeCommandId']
                elif fault == 'missing_ack':
                    del feedback['activeAcknowledgedAt']
                else:
                    feedback['unsafeHoldSinceAdmission'] = True
                verdict = cycle.replay_postclose(PROFILES, start, steps)
                self.assertEqual(('lower', 'hold', expected), (verdict['stage'], verdict['action'], verdict['reason']))
                self.assertFalse(verdict['complete'])

    def test_no_lift_after_blocked_close_or_unbound_stationary_vote(self):
        for key in ('closeTransitionBlocked', 'candidateVerifiedOffAt', 'lastDissent', 'eligibleActions'):
            with self.subTest(key=key):
                start, steps = copy.deepcopy(self.source)
                if key == 'closeTransitionBlocked':
                    steps[0]['result'][key] = True
                else:
                    del steps[0]['pairs'][0][key]
                self.assertEqual('hold', cycle.replay_postclose(PROFILES, start, steps[:1])['action'])

    def test_mid_window_and_final_retreat_must_belong_to_the_same_command(self):
        for i in (1, 2, 4):
            for key, value in [('previousCommandId','other'), ('bankSha256','0'*64),
                               ('activeAcknowledgedAt',1.), ('candidateVerifiedOffAt',.8)]:
                with self.subTest(i=i, key=key):
                    start, steps = copy.deepcopy(self.source)
                    steps[i]['pairs'][3][key] = value
                    result = cycle.replay_postclose(PROFILES, start, steps)
                    self.assertEqual(result['stage'], cycle.STAGES[i])
                    self.assertEqual(result['reason'], 'unbound_stationary_observation')
                    self.assertFalse(result['complete'])

    def test_observer_keeps_source_and_dissent(self):
        rgb = np.zeros((1080,1920,3), np.uint8)
        rgb[650:830,660:720] = (240,20,100)
        image = np.full((240,320,3), 180, np.uint8)
        for x in (130,190):
            cv2.rectangle(image,(x-5,20),(x+5,95),(30,30,30),-1)
        cv2.rectangle(image,(140,80),(179,120),(100,20,240),-1)
        raw = cv2.imencode('.jpg',image)[1].tobytes()
        sample_row = dict(self.steps[0]['pairs'][0], fault=True, proposal='ambiguous', lastUnsafeHold=1.25,
                          nearestMse=.005, nearestBankRows=[9, 16])
        sample_row['unsafeMotionCommandId'] = 'previous'
        pair = cycle.prism_pair(rgb,raw,180,cycle.LEGACY_SIDE_VIEW,sample_row)
        self.assertEqual(pair['unsafeMotionCommandId'], 'previous')
        sample_row['nearestBankRows'].clear()
        self.assertEqual((pair['proposal'], pair['nearestMse'], pair['nearestBankRows']),
                         ('ambiguous', .005, [9, 16]))
        self.assertTrue(pair['fault'])
        self.assertEqual(pair['lastUnsafeHold'], 1.25)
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
        for key in ('off', 'endOff'):
            self.steps[0][key]['state']['shoulderAngle']['angleDeg'] = 229.92
        self.assertIn('lift_pose_unsupported', self.run_history(1)['blockers'])

    def test_changed_menu_between_off_checks_or_at_submit_invalidates_lift(self):
        # 0.1° 이동은 정지 허용차 안이지만 200° 하강 목표를 지나 후보가 바뀐다.
        self.steps[0]['off']['state']['shoulderAngle']['angleDeg'] = 200.1
        self.assertEqual(self.run_history(1)['reason'], 'pose_candidate_menu_changed')
        for change in ('submission', 'previous_stop', 'future_check'):
            with self.subTest(change=change):
                start, steps = copy.deepcopy(self.source)
                result = steps[1]['result']
                if change == 'submission':
                    result['startPoseChecks'][-1]['shoulderDeg'] = 229.92
                elif change == 'previous_stop':
                    result['offConfirmedAt'] = .8
                else:
                    result['startPoseChecks'][-1]['offConfirmedAt'] = result['action']['startHostBounds']['latest']
                self.assertEqual(cycle.replay_postclose(PROFILES, start, steps)['reason'], 'unverified_dispatch_pose')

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
        for rise in (8, 13):
            self.steps[2]['pairs'][3]['external'] = sample(1, 60, rise, 'hold', None)['external']
            result = self.run_history(3)
            self.assertEqual((result['stage'], result['action'], result['reason']),
                             ('lower', 'hold', 'object_not_at_saved_table_image_position'))

    def test_standalone_release_requires_table_position_before_opening(self):
        table = self.start['pairs'][-1]
        before = self.steps[2]['pairs'][-1]
        release = self.steps[3]
        for rise, dx, expected in ((6, 12, True), (-6, -12, True), (8, -2.5, False),
                                   (-7, 0, False), (0, -13, False), (0, 13, False)):
            with self.subTest(rise=rise, dx=dx):
                before['external'] = sample(1, 60, rise, 'hold', None)['external']
                obj = before['external']['object']
                obj['center'][0] += dx
                obj['bbox'][0] += dx
                result = cycle.assess_window('release', table, release['pairs'],
                                             after=release['off']['at'], before_open=before)
                self.assertIs(result['accepted'], expected)
                if not expected:
                    self.assertEqual(result['reason'], 'before_open_not_at_table')
                    self.assertEqual(result['failedPair'], dict(
                        frames=[before['frameId'], before['nearFrameId']],
                        bottomDeltaPx=-rise, centerXDeltaPx=dx))

    def test_close_timeout_contract_does_not_extend_to_lift(self):
        for i in (0,1):
            self.steps[i]['result']['action']['record'].update(
                state='timed_out', reason='deadline_exceeded', elapsedMs=501,
                endedAtMs=i*10000+501, overrunMs=1, targetReached=False)
            self.assertEqual(self.run_history()['complete'], i==0)

    def test_lower_target_must_match_preclose_pose_before_any_proposal(self):
        profiles = copy.deepcopy(PROFILES)
        profiles['shoulder/down']['command']['targetDegrees'] = 201
        result = cycle.replay_postclose(profiles, self.start, [])
        self.assertIn('lower_target_not_at_table_pose', result['blockers'])
        self.assertEqual(result['action'], 'hold')

    def test_no_zero_output_or_marginal_return_before_close(self):
        profiles = copy.deepcopy(PROFILES)
        for lift in (200.375, 200.875, 201.):
            profiles['shoulder/up']['command']['targetDegrees'] = lift
            result = cycle.replay_postclose(profiles, self.start, [])
            self.assertEqual(result['action'], 'gripper/close' if lift == 201 else 'hold')
            if lift < 201:
                self.assertIn('lower_travel_too_small', result['blockers'])
                self.assertIn('retreat_travel_too_small', result['blockers'])
            if lift == 200.375:
                self.assertIn('lift_travel_too_small', result['blockers'])

    def test_replay_checks_remaining_time_at_dispatch(self):
        for row in self.start['pairs']:
            for key in ('sourceEarliest', 'sourceLatest'):
                row['nearClock'][key] -= .185
            row['jawBinding'] = cycle._jaw_binding(row)
        self.assertEqual(self.run_history()['reason'], 'insufficient_visual_time_before_submit')

    def test_no_release_proposal_if_reserve_already_lost_at_final_off(self):
        for row in self.steps[2]['pairs'][-2:]:
            for key in ('sourceEarliest', 'sourceLatest'):
                row['nearClock'][key] -= .225
            row['jawBinding'] = cycle._jaw_binding(row)
        result = self.run_history(3)
        self.assertEqual((result['stage'], result['action'], result['reason']),
                         ('release', 'hold', 'insufficient_visual_time_before_submit'))

    def test_lowering_checks_every_pair_against_held_object(self):
        row = self.steps[2]['pairs'][4]
        moved = slipped_object()
        row.update(near=moved, nearSha256=moved['imageSha256'])
        result = self.run_history()
        self.assertEqual((result['stage'], result['action'], result['reason']), ('lower', 'hold', 'object_slipped'))
        self.assertGreater(result['checks'][-1]['failedPair']['shiftPx'], 25)

    def test_table_and_target_tolerances_cannot_accumulate(self):
        self.start['off']['state']['shoulderAngle']['angleDeg'] = 199.625
        self.assertTrue(self.run_history()['complete'])
        for i in (2, 3):
            for k in ('off', 'endOff'):
                with self.subTest(stage=i, sample=k):
                    steps = copy.deepcopy(self.steps)
                    steps[i][k]['state']['shoulderAngle']['angleDeg'] = 200.375
                    result = cycle.replay_postclose(PROFILES, self.start, steps[:i+1])
                    self.assertEqual(result['reason'], 'table_pose_lost')
        self.start['off']['state']['shoulderAngle']['angleDeg'] = 200
        self.steps[3]['result']['startPoseChecks'][-1]['shoulderDeg'] = 199.25
        self.assertEqual(self.run_history()['reason'], 'table_pose_lost')

    def test_lower_dispatch_rechecks_last_observed_pose(self):
        self.steps[2]['result']['startPoseChecks'][-1]['shoulderDeg'] = 220.75
        self.assertEqual(self.run_history()['reason'], 'pose_changed_since_observation')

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
        class FiveAxisPort(FakePort):
            def outputs(self):
                log = super().outputs()
                drive, zero = log['entries']
                log['entries'] = [drive] + [dict(zero, sequence=i+1, motor=i) for i in range(1,6)]
                return log
        port = FiveAxisPort(clock)
        self.start.update(cursor=0, clockId=port.host_clock_id, off=off(.8, 0, 200))
        step = self.steps[0]
        saved = step['result']
        req = saved['action']['request']
        clock.now = saved['action']['startHostBounds']['earliest']
        port.running_reads = 10
        trace = []

        def feedback(request, ack):
            row = saved['motionFeedback'][0]
            expiry = (row['visualDeadline'] if clock.now-ack >= .2
                      else self.start['pairs'][-1]['extClock']['sourceEarliest'] + cycle.AGE)
            trace.append(dict(row, at=clock.now, acknowledged=ack, activeAcknowledgedAt=ack,
                              postAckPair=clock.now-ack >= .2, visualDeadline=expiry))
            return 'continue'

        with tempfile.TemporaryDirectory() as tmp:
            executor = BoundedActionExecutor(Path(tmp)/'actions.sqlite', port, cycle.Catalog(PROFILES), clock=clock)
            self.addCleanup(executor.close)
            executor.propose(req)
            result = executor.confirm(req['commandId'], confirmed_request=req,
                                      dispatch_guard=lambda _: None, motion_feedback=feedback)
            step['result'] = dict(result, actionLabel=saved['actionLabel'], motionFeedback=trace,
                                  admissionPairs=saved['admissionPairs'], transitionOffSequence=0,
                                  offConfirmedAt=saved['offConfirmedAt'], startPoseChecks=saved['startPoseChecks'])
            for key in ('off','endOff'):
                step[key]['state']['outputProof'].update(sequenceBefore=6, sequenceAfter=6)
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

    def test_individually_fresh_release_images_can_expire_before_retreat(self):
        step = self.steps[3]
        first, second = step['pairs']
        # Two independent release observations can both be valid at capture
        # while the first is already too old when the second is available.
        for key in cycle.CLOCKS:
            for field in ('sourceEarliest', 'sourceLatest', 'availableAt'):
                second[key][field] += .88
        second['decidedAt'] += .88
        second['jawBinding'] = cycle._jaw_binding(second)
        step['endOff']['at'] += .88
        self.assertGreater(second['decidedAt']-first['nearClock']['sourceEarliest'], cycle.AGE)
        result = self.run_history(4)
        self.assertTrue(result['checks'][-1]['accepted'])
        self.assertEqual(('retreat', 'hold', 'fresh_agreeing_model_votes_required'),
                         (result['stage'], result['action'], result['reason']))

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

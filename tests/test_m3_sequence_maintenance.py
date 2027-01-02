"""실제 장치나 운영 원장에 접근하지 않는 V2 부팅 정비·예약 회귀 검사."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import SCHEMA, V2_CLOSE_PREFIX, BoundedActionExecutor, _action_evidence
from learning.action_journal import BoundedActionJournal, digest, observe_resolution, resolution_valid
from learning.m3_sequence_maintenance import (PROFILE, _progress, append_maintenance, append_manual_checkpoint,
                                               check_entry, load_prior, verify_cancelled_before, verify_m4_before,
                                               verify_prior)
from tests.test_m3_maintenance import OLD, after, _status
from tests.test_m3_recovery_trial import recovered


BOOT = '9' * 32


def evidence(boot=BOOT):
    data = after()
    for key in ('initialStatus', 'outputStatus'):
        data[key]['outputProof']['bootId'] = boot
    data['outputs']['bootId'] = boot
    for key in ('initialCapability', 'capability'):
        cap = data[key]
        del cap['m3CutoffMs']
        cap.update(bootId=boot, profile=PROFILE, recordCapacity=32, stopReserveMs=100, shoulderDownCutoffMs=650,
                   sequenceLocked=False, shoulderSpeedBinding=True)
    return data


def proposal(i=1, **fields):
    action = dict(bootId=BOOT, commandId=f'seq-v2-{i:032x}', kind='pulse', motor=3,
                  pwm=-178, durationMs=1200, percent=0, targetDegrees=0)
    action.update(fields)
    return dict(action=action, executorSchema=SCHEMA, createdMonotonic=30., sequenceProfile=PROFILE)


def stopped(command, *, cancelled=False):
    record = dict(command, ordinal=1, state='cancelled' if cancelled else 'completed',
                  reason='cancelled' if cancelled else 'planned_stop',
                  startedAtMs=1000, endedAtMs=1080, elapsedMs=80, overrunMs=0,
                  outputOff=True, targetReached=False)
    record['requestedPwm'] = record.pop('pwm')
    log = evidence()['outputs']
    log['entries'] = [dict(sequence=6, motor=3, actionOrdinal=1, reason='driver_write', pwm=-10, atMs=1040)]
    for i in range(1, 6):
        log['entries'].append(dict(sequence=i+6, motor=i, actionOrdinal=1, reason='forced_off', pwm=0, atMs=1080))
    action = _action_evidence(command, record, log, dict(clockId='host', latest=31.),
                              dict(clockId='host', latest=31.1))
    extra = dict(cancelAttempted=True, cancelConfirmed=True) if cancelled else dict(
        plannedStopAttempted=True, plannedStopConfirmed=True)
    return BoundedActionExecutor._result(command['commandId'], 'known_terminal', 'controller_output_off',
                                         True, action=action, **extra)


class MaintenanceSequenceTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.rows, self.prior = recovered()
        self.reader = Mock(spec=['capability', 'output_status', 'outputs'])
        self.db = self.journal()

    def journal(self):
        path = self.root / f'{len(list(self.root.iterdir()))}.db'
        journal = BoundedActionJournal(path, 1000)
        self.addCleanup(journal.close)
        for r in self.rows:
            journal.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
            journal.save(r['commandId'], r['phase'], r['result'])
        return journal

    @staticmethod
    def reserve(db, value):
        cid = value['action']['commandId']
        fingerprint = sha256(json.dumps(value['action'], sort_keys=True).encode()).hexdigest()
        db.insert(cid, fingerprint, value, 50., BoundedActionExecutor._result(cid, 'not_sent', 'awaiting_confirmation'))
        return db.reserve(cid)

    def maintain(self, data=None, *, db=None, disconnected=True, connected=True, locked_before=None,
                 cancelled_before=None, m4_before=None):
        data = data or evidence()
        self.reader.capability.side_effect = [data['initialCapability'], data['capability']]
        self.reader.output_status.side_effect = [data['initialStatus'], data['outputStatus']]
        self.reader.outputs.return_value = data['outputs']
        with patch('learning.m3_maintenance.time') as clock:
            clock.monotonic.side_effect = [30., 30.3]
            return append_maintenance(db or self.db, self.prior, self.reader,
                                      motor_disconnected=disconnected, devices_connected=connected,
                                      locked_before=locked_before, cancelled_before=cancelled_before,
                                      m4_before=m4_before)

    def cancelled_pulse(self):
        self.maintain()
        self.manual()
        before = evidence()
        before['outputs']['entries'].extend(self.reader.outputs.return_value['entries'])
        row, error = self.reserve(self.db, proposal(motor=5, pwm=-204, durationMs=1500))
        self.assertIsNone(error)
        result = stopped(row['request']['action'], cancelled=True)
        action = result['action']
        action['record'].update(startedAtMs=2000, endedAtMs=2080)
        action['outputSequenceBounds'].update(first=12, last=17)
        log = action['outputLog']['entries']
        log[0]['motor'] = 5
        for entry in log:
            entry['sequence'] += 6
            entry['atMs'] += 1000
        common = dict(clockId='host', evidenceRef='host-journal:causal-http')
        action['startHostBounds'].update(**common, earliest=30.96, method='submit_round_trip')
        action['outputOffHostBounds'].update(**common, earliest=30.96, method='terminal_round_trip')
        result.update(lookupOutstandingAtCancel=True,
                      cancelHostBounds=dict(common, earliest=31.03, latest=31.1, method='cancel_round_trip'))
        self.db.save(row['commandId'], 'known_terminal', result)
        before['outputs']['entries'].extend(log)
        before.update(terminalRecord=dict(action['record'], taskSuccess=None, visuallySettled=None),
                      initialStatus=_status(BOOT, 17, 2300), outputStatus=_status(BOOT, 17, 2400))
        for key in ('initialCapability', 'capability'):
            before[key].update(sequenceLocked=True, recordCount=1)
        return before

    def test_confirmed_cancel_retains_lock_and_requires_independent_maintenance(self):
        before = self.cancelled_pulse()
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 17)
        with self.assertRaises(ValueError):
            self.maintain(cancelled_before=before)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), disconnected=False, cancelled_before=before)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32))
        self.assertFalse(self.maintain(evidence('8'*32), cancelled_before=before)['executionAuthorized'])
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 17)
        check_entry(self.db, '8'*32, 5)
        self.maintain(evidence('7'*32))
        check_entry(self.db, '7'*32, 5)
        self.assertEqual(self.db.records(), rows)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        row, error = self.reserve(self.db, proposal(2, bootId='7'*32))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))

    def test_confirmed_cancel_rejects_changed_receipts_unlocked_controller_and_later_actions(self):
        before = self.cancelled_pulse()
        rows = self.db.records()
        for change in (lambda e: e['terminalRecord'].update(reason='operator_override'),
                       lambda e: e['terminalRecord'].update(commandId='seq-v2-'+'b'*32),
                       lambda e: e['terminalRecord'].update(ordinal=2),
                       lambda e: e['outputs']['entries'][6].update(atMs=1550),
                       lambda e: e['outputs']['entries'][11].update(atMs=2041),
                       lambda e: e['outputs']['entries'][-1].update(motor=4),
                       lambda e: e['initialStatus'].update(state='ARMED'),
                       lambda e: e['outputStatus']['outputProof'].update(sequenceAfter=18),
                       lambda e: e['initialCapability'].update(sequenceLocked=False),
                       lambda e: e['capability'].update(active=True)):
            invalid = deepcopy(before)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, invalid)
        for change in (lambda r: r.update(cancelConfirmed=False), lambda r: r.update(plannedStopConfirmed=True),
                       lambda r: r.update(cancelApplied=False), lambda r: r['cancelHostBounds'].update(latest=31.03),
                       lambda r: r['cancelHostBounds'].update(earliest=31.099)):
            invalid = deepcopy(rows)
            change(invalid[-1]['result'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, invalid, {}, before)
        for change in (lambda r: r['request'].update(createdMonotonic=40.), lambda r: r.update(expiresAt=30.96)):
            invalid = deepcopy(rows)
            change(invalid[-1])
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'v2_cancel_receipt_invalid'):
                verify_cancelled_before(self.db.connection, invalid, {}, before)
        self.assertEqual(self.reserve(self.db, proposal(2))[1], 'unresolved_outcome_unknown')
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        self.assertEqual(self.db.connection.execute('SELECT count(*) FROM m3_sequence_maintenance').fetchone(), (1,))

    def test_read_only_cli_revalidates_cancel_and_manual_checkpoint(self):
        self.maintain(evidence('8'*32), cancelled_before=self.cancelled_pulse())
        self.assert_read_only_cli()

    def lookup_cancelled(self, *, motor=3, pwm=-178, duration=1200, first=False, over_budget=False, polled=False):
        boot = '8'*32
        self.maintain(evidence(boot), locked_before=self.locked_m5())
        before = evidence(boot)
        entries = before['outputs']['entries']
        descent = first and motor == 3
        if descent:
            self.manual(boot=boot)
            entries.extend(self.reader.outputs.return_value['entries'])
        start = 2000 if descent else 1000
        label = 'wrist/up' if motor == 2 else ('elbow/up' if pwm < 0 else 'elbow/down')
        row, error = self.reserve(self.db, proposal(3, bootId=boot, motor=motor, pwm=pwm, durationMs=duration))
        self.assertIsNone(error)
        cid = row['commandId']
        elapsed = 414 if descent else 298 if first else 490
        record = dict(row['request']['action'], ordinal=1, state='cancelled', reason='cancelled',
                      outputOff=True, targetReached=False, startedAtMs=start, endedAtMs=start+elapsed,
                      elapsedMs=elapsed, overrunMs=0)
        record['requestedPwm'] = record.pop('pwm')
        pending = BoundedActionExecutor._result(
            cid, 'outcome_unknown', 'TransientDeviceReadError', True,
            outputBaseline=dict(verifiedOffSequence=len(entries), dropped=0),
            lookupFailure=dict(cause='deadline', stage='headers', poll=1 if first or polled else 2, elapsedUs=160000),
            cancelAttempted=True, cancelConfirmed=False)
        if over_budget:
            pending['lookupFailure'].update(cause='over_budget', stage='validate', elapsedUs=165600)
        if first:
            self.db.save(cid, 'dispatching', BoundedActionExecutor._result(
                cid, 'outcome_unknown', 'dispatch_reserved', True, outputBaseline=pending['outputBaseline']))
        self.db.save(cid, 'outcome_unknown', pending)
        result = dict(pending, cancelConfirmed=True, cancelApplied=True, cancelRecord=record)
        self.db.save(cid, 'outcome_unknown', result)
        for key in ('initialCapability', 'capability'):
            before[key].update(sequenceLocked=True, recordCount=1)
        for i in range(1, 6 if first and not descent else 9):
            entries.append(dict(sequence=len(entries)+1, motor=motor, actionOrdinal=1,
                                reason='driver_write', pwm=(10 if pwm > 0 else -10)*i,
                                atMs=start+55*i-(35 if descent else 0)))
        for motor in range(1, 6):
            entries.append(dict(sequence=len(entries)+1, motor=motor, actionOrdinal=1,
                                reason='forced_off', pwm=0, atMs=start+elapsed-1))
        sample = dict(at=31.32, acknowledged=31., decision='continue', unsafeHoldSinceAdmission=False,
                      modelAction=label, effectiveAction=label, postAckPair=True,
                      activeCommandId=cid, activeAcknowledgedAt=31., reason='visual_continue', frames=['a', 'b'])
        last = len(entries)
        before.update(initialStatus=_status(boot, last, start+800), outputStatus=_status(boot, last, start+900),
                      terminalRecord=dict(record, taskSuccess=None, visuallySettled=None),
                      afterDisarm=dict(at=32., boot=boot, cap=deepcopy(before['capability']),
                                       ring=deepcopy(before['outputs']), cursor=last, state=_status(boot, last, start+700)),
                      hostAction=dict(result, actionLabel=label, gripperPauseConfirmedAt=30.95,
                                      observedRunningPairs=1, motionFeedback=[
                                          dict(sample, at=31., postAckPair=False, activeCommandId=None,
                                               activeAcknowledgedAt=None, reason='awaiting_post_ack_pair'),
                                          sample]))
        return before

    def first_lookup(self, *, descent=False):
        before = self.lookup_cancelled(motor=3 if descent else 2, pwm=178, duration=1100 if descent else 1200,
                                       first=True)
        host = before['hostAction']
        label = host['actionLabel']
        reason = 'visual_direction_gain' if descent else 'clear_before_descent'
        frames = [[f'ext:{i}', f'near:{i}'] for i in range(4)]
        host.update(observedRunningPairs=0, offConfirmedAt=29.8, gripperPausedAt=30.91,
                    gripperReleaseAfterAckAt=31.0001, clearanceReviewMs=500, dispatchVisualRemainingMs=450.1,
                    admissionPairs=frames[:2], alignedPoseAdmissions=[frames[:2]],
                    startPoseChecks=[dict(shoulderDeg=217.7, queryStartedAt=t, offConfirmedAt=t+.01)
                                     for t in (29.98, 30.8, 30.92)])
        if descent:
            host.pop('clearanceReviewMs')
            host['startPoseChecks'].pop(1)
            host['startPoseChecks'][1].update(queryStartedAt=30.89)
        first = dict(host['motionFeedback'][0], frames=frames[1], modelReason=reason,
                     visualDeadline=30.71+.69)
        host['motionFeedback'] = [dict(first, at=31.+ms/1000) for ms in range(1, 220, 25)]
        decisions = before['captureDecisions'] = []
        for i, (source, at) in enumerate(((30.5, 30.68), (30.71, 30.9), (31.01, 31.24), (31.25, 31.39))):
            active = i >= 2
            clock = dict(sourceEarliest=source, sourceLatest=source+.01, availableAt=source+.1)
            decision = dict(frameId=frames[i][0], nearFrameId=frames[i][1], extClock=clock, nearClock=clock.copy(),
                            decidedAt=at, action=label, modelAction=label, candidateVerifiedOffAt=29.8,
                            features=dict(nx=5.+i),
                            lastUnsafeHold=29., lastDissent={'wrist/up': 29.}, unsafeMotionCommandId=None,
                            closeCommandId=None, activeCommandId=host['commandId'] if active else None,
                            activeAcknowledgedAt=31. if active else None, motionDecision='continue' if active else None,
                            reason='visual_continue' if active else reason)
            if descent:
                decision['features'].update(sx=0., sy=-108., ny=36., gap=139., sideTracking='paired_markers',
                                            sideBox=[859, 667, 62, 200])
                if active:
                    decision.update(observedAfterAckMs=int((source-31.)*1000), onsetPhase='starting',
                                    measuredDeltaPx=[0., 0., i-1., 0., 0.])
            if i:
                decision['previousPair'] = deepcopy(decisions[-1])
            decisions.append(decision)
        return before

    def test_first_descent_lookup_only_reviews_late_pairs_and_preserves_unknown(self):
        before = self.first_lookup(descent=True)
        rows = self.db.records()
        original = deepcopy(before)
        self.reader.reset_mock()
        changes = self.db.connection.total_changes
        verify_cancelled_before(self.db.connection, rows, {}, before)
        self.assertEqual(self.db.connection.total_changes, changes)
        self.assertEqual(self.db.records(), rows)
        self.assertEqual(before, original)
        self.assertFalse(self.reader.mock_calls)
        self.assertEqual(rows[-1]['phase'], 'outcome_unknown')
        self.assertEqual(rows[-1]['result']['outputBaseline']['verifiedOffSequence'], 11)
        self.assertEqual(before['hostAction']['observedRunningPairs'], 0)
        with self.assertRaises(ValueError):
            check_entry(self.db, '8'*32, before['afterDisarm']['cursor'])
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32), disconnected=False, cancelled_before=before)

    def test_first_elbow_lookup_keeps_earlier_running_pair_path(self):
        for pwm, duration in ((-178, 1200), (178, 1100)):
            self.db = self.journal()
            before = self.lookup_cancelled(pwm=pwm, duration=duration, polled=True)
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_first_lookup_rejects_duplicated_history_tail_and_changed_initial_result(self):
        for descent in (False, True):
            self.db = self.journal()
            before = self.first_lookup(descent=descent)
            rows = self.db.records()
            verify_cancelled_before(self.db.connection, rows, {}, before)
            self.db.connection.execute('INSERT INTO action_history(command_id,before_json,after_json) '
                                       'SELECT command_id,before_json,after_json FROM action_history '
                                       'WHERE command_id=? ORDER BY id LIMIT 2 OFFSET 1', (rows[-1]['commandId'],))
            with self.subTest(descent=descent, altered='repeat'), self.assertRaisesRegex(
                    ValueError, 'v2_lookup_dispatch_changed'):
                verify_cancelled_before(self.db.connection, rows, {}, before)

            self.db = self.journal()
            insert = self.db.insert
            with patch.object(self.db, 'insert', side_effect=lambda *args:
                              insert(*args[:-1], dict(args[-1], dispatchAttempted=True))):
                before = self.first_lookup(descent=descent)
            with self.subTest(descent=descent, altered='initial'), self.assertRaisesRegex(
                    ValueError, 'v2_lookup_dispatch_changed'):
                verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_first_lookup_requires_matching_admission_modes_in_both_original_and_previous_pair(self):
        for descent in (False, True):
            self.db = self.journal()
            before = self.first_lookup(descent=descent)
            rows = self.db.records()
            for key in ('nearObservationMode', 'sideObservationMode'):
                for field in ('first', 'second', 'previous', 'both'):
                    invalid = deepcopy(before)
                    first, second = invalid['captureDecisions'][:2]
                    if field in ('first', 'both'):
                        first[key] = 'other'
                    if field in ('previous', 'both'):
                        second['previousPair'][key] = 'other'
                    if field == 'second':
                        second[key] = 'other'
                    with self.subTest(descent=descent, key=key, field=field), self.assertRaisesRegex(
                            ValueError, 'v2_lookup_frames_changed'):
                        verify_cancelled_before(self.db.connection, rows, {}, invalid)

    def test_first_descent_after_manual_requires_decision_before_consuming_pair(self):
        before = self.first_lookup(descent=True)
        host = before['hostAction']
        host['observedRunningPairs'] = 1
        decision = before['captureDecisions'][2]
        sample = dict(host['motionFeedback'][-1], at=31.25, postAckPair=True, modelReason='visual_continue',
                      reason='visual_continue', activeCommandId=host['commandId'], activeAcknowledgedAt=31.,
                      visualDeadline=31.01+.69, frames=[decision['frameId'], decision['nearFrameId']])
        host['motionFeedback'].append(sample)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        for fields in (dict(at=31.23), dict(visualDeadline=31.8), dict(frames=['a', 'b'])):
            invalid = deepcopy(before)
            invalid['hostAction']['motionFeedback'][-1].update(fields)
            with self.subTest(fields=fields), self.assertRaisesRegex(ValueError, 'v2_lookup_feedback_changed'):
                verify_cancelled_before(self.db.connection, rows, {}, invalid)
        for i in (2, 3):
            for fields in (dict(observedAfterAckMs=0), dict(onsetPhase='progress'), dict(measuredDeltaPx=[999]),
                           dict(supervisedMotor=3), dict(modelDecision='cancel'), dict(policyAction='hold')):
                invalid = deepcopy(before)
                invalid['captureDecisions'][i].update(fields)
                with self.subTest(index=i, fields=fields), self.assertRaises(ValueError):
                    verify_cancelled_before(self.db.connection, rows, {}, invalid)

    def test_first_descent_lookup_rejects_forged_feedback_or_changed_history(self):
        before = self.first_lookup(descent=True)
        rows = self.db.records()
        for change in (lambda b: b.pop('captureDecisions'),
                       lambda b: b['captureDecisions'].pop(),
                       lambda b: b['captureDecisions'][2].update(decidedAt=31.2),
                       lambda b: b['captureDecisions'][3].update(decidedAt=30.71+.69),
                       lambda b: b['captureDecisions'][3].update(activeCommandId='other'),
                       lambda b: b['captureDecisions'][3].update(supervisedMotor=3),
                       lambda b: b['captureDecisions'][3].update(modelDecision='cancel'),
                       lambda b: b['captureDecisions'][3].update(policyAction='hold'),
                       lambda b: b['captureDecisions'][3].update(observedAfterAckMs=0),
                       lambda b: b['captureDecisions'][3].update(onsetPhase='progress'),
                       lambda b: b['captureDecisions'][3]['features'].update(sx=1.),
                       lambda b: b['captureDecisions'][3]['nearClock'].update(sourceEarliest=31.015),
                       lambda b: b['captureDecisions'][3]['lastDissent'].update({'elbow/down': 31.}),
                       lambda b: b['captureDecisions'][3]['previousPair'].update(nearFrameId='changed'),
                       lambda b: b['hostAction'].update(clearanceReviewMs=500),
                       lambda b: b['hostAction'].update(gripperPausedAt=30.94),
                       lambda b: b['hostAction']['motionFeedback'][0].update(visualDeadline=31.5),
                       lambda b: b['hostAction']['startPoseChecks'][1].update(queryStartedAt=30.92)):
            invalid = deepcopy(before)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, invalid)
        forged = deepcopy(before)
        del forged['captureDecisions']
        host = forged['hostAction']
        host['observedRunningPairs'] = 1
        host['motionFeedback'][-1].update(postAckPair=True, reason='visual_continue',
                                          activeCommandId=host['commandId'], activeAcknowledgedAt=31.)
        with self.assertRaisesRegex(ValueError, 'v2_lookup_decisions_required'):
            verify_cancelled_before(self.db.connection, rows, {}, forged)
        self.db.connection.execute('INSERT INTO action_history(command_id,before_json,after_json) '
                                   'SELECT command_id,before_json,after_json FROM action_history '
                                   'WHERE command_id=? ORDER BY id DESC LIMIT 1', (rows[-1]['commandId'],))
        with self.assertRaisesRegex(ValueError, 'v2_lookup_dispatch_changed'):
            verify_cancelled_before(self.db.connection, rows, {}, before)

    def test_first_lookup_timeout_preserves_no_running_pairs_and_requires_new_boot(self):
        before = self.first_lookup()
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, '8'*32, 15)
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32), cancelled_before=before, disconnected=False)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        self.assertFalse(self.maintain(evidence('7'*32), cancelled_before=before)['executionAuthorized'])
        check_entry(self.db, '7'*32, 5)
        self.maintain(evidence('6'*32))
        check_entry(self.db, '6'*32, 5)
        self.assertEqual(before['hostAction']['observedRunningPairs'], 0)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        row, error = self.reserve(self.db, proposal(4, bootId='6'*32))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))
        self.assertEqual(self.db.records()[:-1], rows)

    def test_first_lookup_requires_matching_start_and_late_camera_decisions(self):
        before = self.first_lookup()
        rows = self.db.records()
        forged = deepcopy(before)
        del forged['captureDecisions']
        host = forged['hostAction']
        host['observedRunningPairs'] = 1
        host['motionFeedback'][-1].update(postAckPair=True, reason='visual_continue',
                                          activeCommandId=host['commandId'], activeAcknowledgedAt=31.)
        with self.assertRaisesRegex(ValueError, 'v2_first_lookup_required'):
            verify_cancelled_before(self.db.connection, rows, {}, forged)
        stale = deepcopy(before)
        for key in ('extClock', 'nearClock'):
            old = stale['captureDecisions'][0][key]
            old.update({k: v-.35 for k, v in old.items()})
            stale['captureDecisions'][1]['previousPair'][key] = old.copy()
        with self.assertRaisesRegex(ValueError, 'v2_lookup_decision_changed'):
            verify_cancelled_before(self.db.connection, rows, {}, stale)
        for change in (lambda b: b.pop('captureDecisions'),
                       lambda b: b['captureDecisions'].pop(),
                       lambda b: b['captureDecisions'][2].update(activeCommandId='other'),
                       lambda b: b['captureDecisions'][2].update(decidedAt=31.2),
                       lambda b: b['captureDecisions'][2].update(unsafeMotionCommandId=rows[-1]['commandId']),
                       lambda b: b['captureDecisions'][3].update(motionDecision='cancel'),
                       lambda b: b['captureDecisions'][3].update(activeAcknowledgedAt=31.2),
                       lambda b: b['captureDecisions'][3]['nearClock'].update(sourceEarliest=30.9),
                       lambda b: b['captureDecisions'][3]['previousPair'].update(frameId='wrong'),
                       lambda b: b['captureDecisions'][1]['previousPair'].update(candidateVerifiedOffAt=1000),
                       lambda b: b['captureDecisions'][1]['previousPair'].update(closeCommandId='wrong'),
                       lambda b: b['captureDecisions'][1]['previousPair']['features'].update(nx=6.),
                       lambda b: b['captureDecisions'][1].update(candidateVerifiedOffAt=29.9),
                       lambda b: b['hostAction'].update(dispatchVisualRemainingMs=399),
                       lambda b: b['hostAction'].update(gripperReleaseAfterAckAt=30.9),
                       lambda b: b['hostAction'].update(gripperPausedAt=30.6),
                       lambda b: b['hostAction']['startPoseChecks'][0].update(offConfirmedAt=30.1),
                       lambda b: b['hostAction']['startPoseChecks'][2].update(shoulderDeg=220.),
                       lambda b: b['hostAction']['motionFeedback'][2].update(frames=['x', 'y']),
                       lambda b: b['hostAction']['motionFeedback'][1].update(visualDeadline=31.7),
                       lambda b: b['hostAction']['motionFeedback'][0].update(postAckPair=True),
                       lambda b: b['afterDisarm']['state'].update(state='ARMED'),
                       lambda b: b['afterDisarm']['ring']['entries'][-1].update(pwm=10)):
            invalid = deepcopy(before)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, invalid)
        for case, error in ((dict(poll=2), 'v2_first_lookup_required'),
                            (dict(elapsedUs=260000), 'v2_first_lookup_time_invalid')):
            invalid, changed = deepcopy(before), deepcopy(rows)
            invalid['hostAction']['lookupFailure'].update(case)
            changed[-1]['result']['lookupFailure'].update(case)
            with self.subTest(case=case), self.assertRaisesRegex(ValueError, error):
                verify_cancelled_before(self.db.connection, changed, {}, invalid)

    def test_wrist_lookup_cancel_preserves_unknown_and_requires_matching_feedback(self):
        before = self.lookup_cancelled(motor=2, pwm=178)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        for change in (lambda e: e['hostAction'].update(actionLabel='elbow/up'),
                       lambda e: e['hostAction']['motionFeedback'][-1].update(modelAction='wrist/down'),
                       lambda e: e['outputs']['entries'][5].update(motor=3),
                       lambda e: e['afterDisarm']['ring']['entries'][-1].update(pwm=10)):
            altered = deepcopy(before)
            change(altered)
            with self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, altered)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        self.assertFalse(self.maintain(evidence('7'*32), cancelled_before=before)['executionAuthorized'])
        check_entry(self.db, '7'*32, 5)
        self.assertEqual(self.db.records(), rows)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')

    def test_wrist_lookup_cancel_rejects_descent(self):
        before = self.lookup_cancelled(motor=2, pwm=-178, duration=1050)
        with self.assertRaisesRegex(ValueError, 'v2_lookup_wrist_up_required'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_wrist_lookup_cancel_rejects_other_duration(self):
        before = self.lookup_cancelled(motor=2, pwm=178, duration=1150)
        with self.assertRaisesRegex(ValueError, 'v2_lookup_wrist_up_required'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_late_body_descent_requires_confirmed_cancellation_and_disconnected_new_boot(self):
        before = self.lookup_cancelled(pwm=178, duration=1100, over_budget=True)
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, '8'*32, 18)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32), disconnected=False, cancelled_before=before)
        self.assertFalse(self.maintain(evidence('7'*32), cancelled_before=before)['executionAuthorized'])
        check_entry(self.db, '7'*32, 5)
        self.assertEqual(self.db.records(), rows)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')

    def test_late_body_descent_rejects_wrong_failure_or_missing_feedback(self):
        before = self.lookup_cancelled(pwm=178, duration=1100, over_budget=True)
        rows = self.db.records()
        for change in (dict(cause='deadline'), dict(stage='headers'), dict(stage='body'),
                       dict(poll=1), dict(elapsedUs=159999), dict(elapsedUs=500000)):
            bad, invalid = deepcopy(rows), deepcopy(before)
            bad[-1]['result']['lookupFailure'].update(change)
            invalid['hostAction']['lookupFailure'].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'v2_lookup_(timeout_required|descent_required|time_invalid)'):
                verify_cancelled_before(self.db.connection, bad, {}, invalid)
        for change in (dict(cancelApplied=False), dict(motionFeedback=[]), dict(observedRunningPairs=0)):
            invalid = deepcopy(before)
            invalid['hostAction'].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, rows, {}, invalid)

    def test_late_body_rejects_m3_ascent(self):
        before = self.lookup_cancelled(over_budget=True)
        with self.assertRaisesRegex(ValueError, 'v2_lookup_descent_required'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_late_body_rejects_wrist(self):
        before = self.lookup_cancelled(motor=2, pwm=178, over_budget=True)
        with self.assertRaisesRegex(ValueError, 'v2_lookup_descent_required'):
            verify_cancelled_before(self.db.connection, self.db.records(), {}, before)

    def test_lookup_timeout_keeps_all_unknowns_and_permits_only_a_fresh_boot(self):
        before = self.lookup_cancelled()
        rows = self.db.records()
        verify_cancelled_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, '8'*32, 18)
        with self.assertRaises(ValueError):
            self.maintain(evidence('8'*32), cancelled_before=before)
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32))
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32), disconnected=False, cancelled_before=before)
        self.assertFalse(self.maintain(evidence('7'*32), cancelled_before=before)['executionAuthorized'])
        check_entry(self.db, '7'*32, 5)
        self.maintain(evidence('6'*32))
        check_entry(self.db, '6'*32, 5)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        row, error = self.reserve(self.db, proposal(4, bootId='6'*32))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))
        self.assertEqual(self.db.records()[:-1], rows)

    def test_lookup_timeout_requires_matching_host_cancel_and_complete_disarmed_outputs(self):
        before = self.lookup_cancelled()
        rows = self.db.records()
        self.reader.reset_mock()
        for change in (lambda e: e['terminalRecord'].update(ordinal=2),
                       lambda e: e['capability'].update(sequenceLocked=False),
                       lambda e: e['afterDisarm'].update(boot=BOOT),
                       lambda e: e['afterDisarm']['state'].update(state='ARMED'),
                       lambda e: e['afterDisarm']['state'].update(uptimeMs=1489),
                       lambda e: e['afterDisarm']['ring']['entries'][6].update(atMs=1111),
                       lambda e: e['outputs'].update(dropped=1),
                       lambda e: e['hostAction'].update(cancelApplied=False),
                       lambda e: e['hostAction'].update(observedRunningPairs=0),
                       lambda e: e['hostAction'].update(plannedStopApplied=True),
                       lambda e: e['hostAction'].update(stopHostBounds={}),
                       lambda e: e['hostAction'].update(lookupOutstandingAtStop=True),
                       lambda e: e['hostAction'].update(lookupOutstandingAtCancel=True),
                       lambda e: e['hostAction']['motionFeedback'].pop(0),
                       lambda e: e['hostAction']['motionFeedback'][1].update(at=31.45),
                       lambda e: e['hostAction']['motionFeedback'][1].update(activeCommandId='another'),
                       lambda e: e['hostAction']['motionFeedback'][0].update(acknowledged=32.),
                       lambda e: e['hostAction']['motionFeedback'][1].update(frames=[])):
            invalid = deepcopy(before)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.maintain(evidence('7'*32), cancelled_before=invalid)
        self.reader.capability.assert_not_called()
        for change in (lambda r: r.update(cancelApplied=False), lambda r: r.update(cancelConfirmed=False),
                       lambda r: r.update(reason='ValueError'), lambda r: r.update(plannedStopAttempted=True),
                       lambda r: r['lookupFailure'].update(stage='body'),
                       lambda r: r['lookupFailure'].update(cause='connection'),
                       lambda r: r['lookupFailure'].update(poll=0),
                       lambda r: r['lookupFailure'].update(poll=True),
                       lambda r: r['lookupFailure'].update(elapsedUs=159999),
                       lambda r: r['lookupFailure'].update(elapsedUs=600000)):
            bad_rows, invalid = deepcopy(rows), deepcopy(before)
            change(bad_rows[-1]['result'])
            change(invalid['hostAction'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_cancelled_before(self.db.connection, bad_rows, {}, invalid)
        rows[-1]['result']['lookupFailure']['elapsedUs'] += 1
        before['hostAction']['lookupFailure']['elapsedUs'] += 1
        with self.assertRaisesRegex(ValueError, 'v2_lookup_history_changed'):
            verify_cancelled_before(self.db.connection, rows, {}, before)

    def locked_m4(self, *, pwm=178, duration=1200, target=218.5):
        boot = '7'*32
        self.maintain(evidence(boot), cancelled_before=self.lookup_cancelled())
        wrist, error = self.reserve(self.db, proposal(4, bootId=boot, motor=2, pwm=pwm, durationMs=duration))
        self.assertIsNone(error)
        completed = stopped(wrist['request']['action'])
        log = completed['action']['outputLog']
        log['bootId'] = boot
        log['entries'][0].update(motor=2, pwm=10 if pwm > 0 else -10)
        self.db.save(wrist['commandId'], 'known_terminal', completed)
        cid, clock = 'auto-m4-204-'+'e'*32, 'f'*32
        row, error = self.reserve(self.db, proposal(commandId=cid, bootId=boot, kind='shoulder',
                                                    durationMs=1500, percent=75, motor=4, pwm=0, targetDegrees=target))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (11, 2))
        request = row['request']['action']
        full = dict(_status(boot, 11, 1200), state='ARMED')
        full['shoulderAngle'].update(motorDefaultSpeed=204, angleDeg=219.28)
        compact = dict(_status(boot, 11, 1300), state='ARMED')
        compact['shoulderAngle'].update(angleDeg=219.28)
        get = dict(device='controller', method='GET', hostClockId=clock, status=200, query={})
        pre = dict(schemaVersion='motionbrain.m4_preflight.v1', request=request, maximumAgeMs=20,
                   verified=True, fullStatusReceipt=dict(get, path='/status', json=full,
                                                        requestStartedMonotonic=31.2, receivedMonotonic=31.3),
                   collectionStatusReceipt=dict(get, path='/collection_status', json=compact,
                                                requestStartedMonotonic=31.31, receivedMonotonic=31.4))
        pending = BoundedActionExecutor._result(
            cid, 'outcome_unknown', 'planned_stop_reserved', True, plannedStopAttempted=True,
            plannedStopConfirmed=False, m4PreflightEvidence=pre, outputBaseline=dict(verifiedOffSequence=11, dropped=0))
        self.db.save(cid, 'outcome_unknown', pending)
        stop = dict(clockId=clock, method='stop_round_trip', evidenceRef='host-journal:causal-http',
                    earliest=32.5, latest=32.6)
        self.db.save(cid, 'outcome_unknown', dict(pending, reason='ValueError', stopHostBounds=stop,
                                                 lookupOutstandingAtStop=False))
        before = evidence(boot)
        record = dict(request, ordinal=2, state='outcome_unknown', reason='output_unconfirmed',
                      startedAtMs=2000, endedAtMs=2502, elapsedMs=502, outputOff=True, overrunMs=0,
                      targetReached=False, taskSuccess=None, visuallySettled=None)
        record['requestedPwm'] = record.pop('pwm')
        before.update(terminalRecord=record, initialStatus=_status(boot, 18, 2700), outputStatus=_status(boot, 18, 2800))
        for key in ('initialCapability', 'capability'):
            before[key].update(recordCount=2, active=True, sequenceLocked=True)
        entries = before['outputs']['entries']
        entries.extend(log['entries'])
        for motor, at in zip([4, 4, 1, 2, 3, 4, 5], [2032, 2490]+[2501]*5):
            entries.append(dict(sequence=len(entries)+1, motor=motor, pwm=0, actionOrdinal=2,
                                reason='forced_off', atMs=at))
        return dict(deepcopy(before), afterDisarm=before,
                    initialStatus=_status(boot, 18, 3000), outputStatus=_status(boot, 18, 3100))

    def test_locked_m4_only_new_boot_preserves_previous_locks_and_wrist(self):
        before = self.locked_m4()
        rows = self.db.records()
        verify_m4_before(self.db.connection, rows, {}, before)
        with self.assertRaises(ValueError):
            check_entry(self.db, '7'*32, 18)
        for args in (dict(), dict(m4_before=before, disconnected=False),
                     dict(m4_before=before, data=evidence('7'*32))):
            with self.assertRaises(ValueError):
                self.maintain(**args)
        self.assertFalse(self.maintain(evidence('6'*32), m4_before=before)['executionAuthorized'])
        check_entry(self.db, '6'*32, 5)
        self.maintain(evidence('5'*32))
        check_entry(self.db, '5'*32, 5)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        row, error = self.reserve(self.db, proposal(5, bootId='5'*32))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))
        self.assertEqual(rows, self.db.records()[:-1])

    def test_locked_m4_requires_unchanged_prior_outputs_and_no_nonzero_write(self):
        before = self.locked_m4()
        self.reader.reset_mock()
        for change in (lambda b: b['outputs']['entries'][5].update(atMs=1041),
                       lambda b: b['outputs']['entries'][11].update(reason='driver_write', pwm=-10),
                       lambda b: b['outputs']['entries'][-1].update(motor=4),
                       lambda b: b['outputs'].update(dropped=1),
                       lambda b: b['terminalRecord'].update(elapsedMs=501),
                       lambda b: b['terminalRecord'].update(ordinal=1),
                       lambda b: b['terminalRecord'].update(targetReached=True),
                       lambda b: b['terminalRecord'].update(state='completed'),
                       lambda b: b['terminalRecord'].update(outputOff=False),
                       lambda b: b['capability'].update(sequenceLocked=False),
                       lambda b: b['initialStatus'].update(state='ARMED')):
            invalid = deepcopy(before)
            change(invalid)
            change(invalid['afterDisarm'])
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.maintain(evidence('6'*32), m4_before=invalid)
        for change in (lambda b: b['afterDisarm']['terminalRecord'].update(endedAtMs=2501),
                       lambda b: b['afterDisarm']['outputs']['entries'][-1].update(atMs=2502),
                       lambda b: b['afterDisarm']['initialStatus'].update(state='ARMED'),
                       lambda b: b['initialStatus'].update(uptimeMs=2800)):
            invalid = deepcopy(before)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.maintain(evidence('6'*32), m4_before=invalid)
        self.reader.capability.assert_not_called()
        rows = self.db.records()
        for key in ('fullStatusReceipt', 'collectionStatusReceipt'):
            for angle in (218.99, 219.51):
                invalid = deepcopy(rows)
                invalid[-1]['result']['m4PreflightEvidence'][key]['json']['shoulderAngle']['angleDeg'] = angle
                with self.subTest(receipt=key, angle=angle), self.assertRaisesRegex(ValueError, 'v2_m4_angle_changed'):
                    verify_m4_before(self.db.connection, invalid, {}, before)
        for change in (lambda r: r[-2]['result'].update(plannedStopConfirmed=False),
                       lambda r: r[-1]['result'].update(plannedStopConfirmed=True),
                       lambda r: r[-1]['result']['outputBaseline'].update(verifiedOffSequence=10),
                       lambda r: r[-1]['result']['stopHostBounds'].update(latest=31.),
                       lambda r: r[-1]['result']['m4PreflightEvidence'].update(verified=False)):
            invalid = deepcopy(rows)
            change(invalid)
            with self.subTest(change=change), self.assertRaises(ValueError):
                verify_m4_before(self.db.connection, invalid, {}, before)
        with self.assertRaises(ValueError):
            verify_m4_before(self.db.connection, rows, {rows[-1]['commandId']: {}}, before)

    def test_locked_m4_rejects_different_wrist_pulse_or_shoulder_target(self):
        for args in (dict(pwm=-178), dict(duration=1050), dict(target=218.75)):
            self.db = self.journal()
            before = self.locked_m4(**args)
            with self.subTest(args=args), self.assertRaisesRegex(ValueError, 'v2_m4_(previous_required|request_changed)'):
                verify_m4_before(self.db.connection, self.db.records(), {}, before)

    def test_locked_m4_revalidates_stop_history_after_later_boot(self):
        self.maintain(evidence('6'*32), m4_before=self.locked_m4())
        self.maintain(evidence('5'*32))
        for i, reason in ((-1, 'v2_m4_history_changed'), (-3, 'v2_lookup_history_changed')):
            self.db.connection.execute('SAVEPOINT mock_history')
            self.db.connection.execute('INSERT INTO action_history(command_id,before_json,after_json) VALUES (?,?,?)',
                                       (self.db.records()[i]['commandId'], '{}', '{}'))
            with self.assertRaisesRegex(ValueError, reason):
                check_entry(self.db, '5'*32, 5)
            self.db.connection.execute('ROLLBACK TO mock_history')
            self.db.connection.execute('RELEASE mock_history')
        self.assert_read_only_cli()

    def locked_m5(self, *, previous=None):
        before = evidence()
        if previous == 'resolved':
            _, resolution = self.resolve_timer()
            before['outputs'] = deepcopy(resolution['freshEvidence']['outputs'])
        else:
            self.maintain()
            if previous == 'completed':
                first, error = self.reserve(self.db, proposal())
                self.assertIsNone(error)
                result = stopped(first['request']['action'])
                self.db.save(first['commandId'], 'known_terminal', result)
                before['outputs']['entries'].extend(result['action']['outputLog']['entries'])
        row, error = self.reserve(self.db, proposal(2, motor=5, pwm=-204, durationMs=1420))
        self.assertIsNone(error)
        cursor, ordinal = row['sequenceCursor'], row['sequenceOrdinal']
        record = dict(row['request']['action'], ordinal=ordinal, state='outcome_unknown', reason='output_unconfirmed',
                      startedAtMs=4000, endedAtMs=5324, elapsedMs=1324, outputOff=True, overrunMs=0,
                      targetReached=False)
        record['requestedPwm'] = record.pop('pwm')
        result = BoundedActionExecutor._result(
            row['commandId'], 'outcome_unknown', 'DeviceReadError', True, cancelAttempted=True,
            cancelConfirmed=False, cancelRecord=record, outputBaseline=dict(verifiedOffSequence=cursor, dropped=0))
        self.db.save(row['commandId'], 'outcome_unknown', result)
        for key in ('initialCapability', 'capability'):
            before[key].update(active=True, sequenceLocked=True, recordCount=ordinal)
        before.update(terminalRecord=record, initialStatus=_status(BOOT, cursor+27, 6000),
                      outputStatus=_status(BOOT, cursor+27, 6100))
        log = before['outputs']['entries']
        for i, pwm in enumerate([*range(-10, -201, -10), -204]):
            log.append(dict(sequence=len(log)+1, actionOrdinal=ordinal, motor=5, reason='driver_write', pwm=pwm,
                            atMs=4010+50*i))
        for i, motor in enumerate((5, 1, 2, 3, 4, 5)):
            log.append(dict(sequence=len(log)+1, actionOrdinal=ordinal, motor=motor, reason='forced_off', pwm=0,
                            atMs=5321 if i == 0 else 5323))
        return before

    def manual(self, cursor=5, count=0, *, change=None, disarm_only=False, boot=BOOT):
        data = evidence(boot)
        for key in ('initialCapability', 'capability'):
            data[key].update(recordCount=count)
        entries = [] if disarm_only else [dict(sequence=cursor+1, actionOrdinal=0, motor=2,
                                               pwm=40, reason='driver_write', atMs=1500)]
        start = cursor+len(entries)
        entries.extend(dict(sequence=start+m, actionOrdinal=0, motor=m, pwm=0, reason='forced_off', atMs=1600)
                       for m in range(1, 6))
        data['outputs'].update(dropped=cursor, entries=entries)
        data.update(initialStatus=_status(boot, start+5, 1700), outputStatus=_status(boot, start+5, 1800))
        for entry in entries:
            entry['atMs'] += (cursor-5)*100
        for key in ('initialStatus', 'outputStatus'):
            data[key]['uptimeMs'] += (cursor-5)*100
        if change:
            change(data)
        self.reader.capability.side_effect = [data['initialCapability'], data['capability']]
        self.reader.output_status.side_effect = [data['initialStatus'], data['outputStatus']]
        self.reader.outputs.return_value = data['outputs']
        with patch('learning.m3_maintenance.time') as clock:
            clock.monotonic.side_effect = [30., 30.3]
            return append_manual_checkpoint(self.db, self.reader)

    def test_manual_checkpoint_is_explicit_and_preserves_ordinal_across_sessions(self):
        self.maintain()
        with self.assertRaisesRegex(ValueError, 'output_changed'):
            check_entry(self.db, BOOT, 11)
        first = self.manual()
        self.assertFalse(first['executionAuthorized'])
        self.assertEqual(self.db.records(), self.rows)
        with self.assertRaises(ValueError):
            self.manual()
        check_entry(self.db, BOOT, 11)
        row, error = self.reserve(self.db, proposal())
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (11, 1))
        result = stopped(row['request']['action'])
        for item in result['action']['outputLog']['entries']:
            item['sequence'] += 6
        result['action']['outputSequenceBounds'].update(first=12, last=17)
        self.db.save(row['commandId'], 'known_terminal', result)
        with self.assertRaisesRegex(ValueError, 'manual_time_reversed'):
            check_entry(self.db, BOOT, 17)
        for item in result['action']['outputLog']['entries']:
            item['atMs'] += 1000
        result['action']['record'].update(startedAtMs=2000, endedAtMs=2080)
        self.db.save(row['commandId'], 'known_terminal', result)
        check_entry(self.db, BOOT, 17)
        self.manual(17, 1)
        self.manual(23, 1)
        check_entry(self.db, BOOT, 29)
        row, error = self.reserve(self.db, proposal(2))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (29, 2))
        self.db.save(row['commandId'], 'not_sent', BoundedActionExecutor._result(row['commandId'], 'not_sent', 'held'))
        self.maintain(evidence('8'*32))
        check_entry(self.db, '8'*32, 5)
        with self.assertRaisesRegex(sqlite3.IntegrityError, 'append_only'), self.db.connection:
            self.db.connection.execute('DELETE FROM v2_manual_checkpoints')

    def test_manual_rejects_gaps_lock_active_and_non_manual_actions(self):
        self.maintain()
        for mutate in (lambda d: d['initialCapability'].update(sequenceLocked=True),
                       lambda d: d['capability'].update(recordCount=1),
                       lambda d: d['initialStatus'].update(state='ARMED'),
                       lambda d: d['outputStatus']['outputProof'].update(sequenceAfter=12),
                       lambda d: d['outputs']['entries'][0].update(actionOrdinal=1),
                       lambda d: d['outputs']['entries'][0].update(pwm=0),
                       lambda d: d['outputs']['entries'][-1].update(motor=4),
                       lambda d: d['outputs']['entries'][-1].update(reason='driver_write')):
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                self.manual(change=mutate)
        with self.assertRaises(ValueError):
            self.manual(6)
        self.assertEqual(self.db.connection.execute('SELECT COUNT(*) FROM v2_manual_checkpoints').fetchone(), (0,))
        check_entry(self.db, BOOT, 5)

    def test_manual_release_before_ramp_requires_explicit_five_forced_off(self):
        self.maintain()
        with self.assertRaisesRegex(ValueError, 'output_changed'):
            check_entry(self.db, BOOT, 10)
        for mutate in (lambda d: d['outputs']['entries'][0].update(actionOrdinal=1),
                       lambda d: d['outputs']['entries'][0].update(pwm=1),
                       lambda d: d['outputs']['entries'][-1].update(reason='driver_write'),
                       lambda d: d['outputs']['entries'].pop()):
            with self.assertRaises(ValueError):
                self.manual(disarm_only=True, change=mutate)
        first = self.manual(disarm_only=True)
        self.assertEqual((first['cursor'], first['ordinal']), (10, 1))
        second = self.manual(10, change=lambda d: d['outputs']['entries'][0].update(reason='forced_off', pwm=0))
        self.assertEqual((second['cursor'], second['ordinal']), (16, 1))
        check_entry(self.db, BOOT, 16)
        self.assert_read_only_cli()

    def test_manual_previous_get_must_match_and_time_cannot_reverse(self):
        self.maintain()
        self.manual()
        prior = deepcopy(self.reader.outputs.return_value['entries'])
        def overlap(data):
            data['outputs']['dropped'] = 5
            data['outputs']['entries'][:0] = deepcopy(prior)
        def changed(data):
            overlap(data)
            data['outputs']['entries'][0]['atMs'] += 1
        with self.assertRaisesRegex(ValueError, 'output_history_changed'):
            self.manual(11, change=changed)
        with self.assertRaisesRegex(ValueError, 'manual_output_invalid'):
            self.manual(11, change=lambda d: d['outputs']['entries'][0].update(atMs=1500))
        self.manual(11, change=overlap)
        check_entry(self.db, BOOT, 17)

    def test_manual_millis_rollover_is_forward(self):
        data = evidence()
        data['initialStatus']['uptimeMs'] = 2**32-400
        data['outputStatus']['uptimeMs'] = 2**32-300
        self.maintain(data)
        def rollover(d):
            for e in d['outputs']['entries']:
                e['atMs'] = 2**32-200
            d['initialStatus']['uptimeMs'] = 2**32-100
            d['outputStatus']['uptimeMs'] = 5
        self.manual(change=rollover)
        check_entry(self.db, BOOT, 11)

    def test_locked_m5_restart_only_and_preserved_across_future_boot(self):
        before = self.locked_m5()
        rows = self.db.records()
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 32)
        new = '8'*32
        with self.assertRaises(ValueError):
            self.maintain(evidence(new))
        with self.assertRaises(ValueError):
            self.maintain(evidence(new), disconnected=False, locked_before=before)
        with self.assertRaises(ValueError):
            self.maintain(locked_before=before)
        self.assertFalse(self.maintain(evidence(new), locked_before=before)['executionAuthorized'])
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 32)
        check_entry(self.db, new, 5)
        self.assertEqual(self.db.reserve(rows[-1]['commandId'])[1], 'proposal_already_consumed')
        self.assertFalse(self.db.readiness()['ready'])
        self.assertEqual(self.db.records(), rows)
        self.assertEqual(self.db.connection.execute('SELECT count(*) FROM action_resolutions').fetchone(), (0,))
        newer = '7'*32
        self.maintain(evidence(newer))
        check_entry(self.db, newer, 5)
        row, error = self.reserve(self.db, proposal(3, bootId=newer))
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))
        self.assertEqual(self.db.records()[:-1], rows)

    def test_locked_m5_rejects_changed_record_or_off_sequence_before_any_new_get(self):
        before = self.locked_m5()
        self.reader.reset_mock()
        for mutate in (lambda d: d['capability'].update(sequenceLocked=False),
                       lambda d: d['terminalRecord'].update(reason='duration_elapsed'),
                       lambda d: d['terminalRecord'].update(ordinal=2),
                       lambda d: d['initialStatus'].update(state='ARMED'),
                       lambda d: d['outputs']['entries'][-7].update(atMs=5320),
                       lambda d: d['outputs']['entries'][-6].update(atMs=5322),
                       lambda d: d['outputs']['entries'][-1].update(motor=3),
                       lambda d: d['outputs']['entries'][8].update(pwm=10)):
            bad = deepcopy(before)
            mutate(bad)
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                self.maintain(evidence('8'*32), locked_before=bad)
        self.assertFalse(self.reader.mock_calls)
        self.assertEqual(self.db.connection.execute('SELECT count(*) FROM m3_sequence_maintenance').fetchone(), (1,))

    def test_locked_m5_requires_matching_previous_terminal_writes(self):
        self.assert_locked_history('completed')

    def test_locked_m5_requires_matching_previous_resolution_writes(self):
        self.assert_locked_history('resolved')

    def assert_locked_history(self, previous):
        before = self.locked_m5(previous=previous)
        bad = deepcopy(before)
        bad['outputs']['entries'][5]['atMs'] += 1
        with self.assertRaisesRegex(ValueError, 'output_history_changed'):
            self.maintain(evidence('8'*32), locked_before=bad)
        self.maintain(evidence('8'*32), locked_before=before)
        check_entry(self.db, '8'*32, 5)

    def test_read_only_cli_revalidates_persisted_lock_after_restart(self):
        self.maintain(evidence('8'*32), locked_before=self.locked_m5())
        self.assert_read_only_cli()

    def assert_read_only_cli(self):
        from tools import maintain_m3_v2

        path = Path(self.db.connection.execute('PRAGMA database_list').fetchone()[2])
        self.db.close()
        original = path.read_bytes()
        with patch.object(maintain_m3_v2, 'private_existing', side_effect=lambda p: p), \
                patch.object(maintain_m3_v2, 'load_prior', return_value=self.prior), \
                patch('builtins.print') as report:
            maintain_m3_v2.main(['--journal', str(path), '--prior', str(self.root), '--post-sha256', '0'*64])
        result = json.loads(report.call_args.args[0])
        self.assertTrue(result['priorVerified'])
        self.assertFalse(result['executionAuthorized'])
        self.assertEqual(path.read_bytes(), original)

    def test_bind_archived_post_and_events_before_get(self):
        raw = json.dumps(self.prior['events']).encode()
        post = dict(self.prior, eventsSha256=sha256(raw).hexdigest(), executionAuthorized=False)
        del post['events']
        encoded = json.dumps(post).encode()
        expected = sha256(encoded).hexdigest()
        (self.root / 'post-rise-idle.json').write_bytes(encoded)
        (self.root / 'events.json').write_bytes(raw)
        self.assertEqual(load_prior(self.root, expected)['events'], self.prior['events'])
        (self.root / 'events.json').write_bytes(raw+b' ')
        with self.assertRaisesRegex(ValueError, 'file_changed'):
            load_prior(self.root, expected)
        with self.assertRaisesRegex(ValueError, 'file_changed'):
            load_prior(self.root, '0'*64)
        for flag in (dict(disconnected=False), dict(connected=1)):
            with self.assertRaisesRegex(ValueError, 'current_setup'):
                self.maintain(**flag)
        self.prior['events']['disarmed'] = False
        with self.assertRaises(ValueError):
            self.maintain()
        self.assertFalse(self.reader.mock_calls)

    def test_require_fresh_empty_boot_unlocked_profile_and_five_off(self):
        data = evidence()
        for cap in (dict(profile='dual_view_sequence_v1'), dict(sequenceLocked=True), dict(recordCount=1),
                    dict(recordCount=False), dict(stopOverrun=True), dict(stopReserveMs=99),
                    dict(shoulderSpeedBinding=1), dict(shoulderDownCutoffMs=651), dict(recordCapacity=1),
                    dict(active=True)):
            bad = deepcopy(data)
            for key in ('initialCapability', 'capability'):
                bad[key].update(cap)
            with self.subTest(cap=cap), self.assertRaises(ValueError):
                self.maintain(bad)
        for mutate in (lambda d: d['outputs']['entries'][0].update(pwm=1),
                       lambda d: d['initialStatus'].update(state='ARMED'),
                       lambda d: d['outputStatus']['sensor'].update(faultLatched=True),
                       lambda d: d['capability'].update(bootId=OLD)):
            bad = deepcopy(data)
            mutate(bad)
            with self.assertRaises(ValueError):
                self.maintain(bad)
        with self.assertRaisesRegex(ValueError, 'already_seen'):
            self.maintain(evidence(OLD))
        self.assertEqual(self.db.connection.execute('SELECT count(*) FROM m3_sequence_maintenance').fetchone(), (0,))
        self.assertEqual(self.db.records(), self.rows)

    def test_only_new_proposals_on_verified_boot_and_immutable_proof(self):
        db = self.db
        with self.assertRaisesRegex(ValueError, 'maintenance_required'):
            check_entry(db, BOOT, 5)
        initial = db.readiness()
        self.assertFalse(self.maintain()['executionAuthorized'])
        self.assertEqual(len(self.reader.mock_calls), 5)
        self.assertFalse(initial['ready'])
        self.assertEqual(db.readiness(), initial)
        self.assertEqual(self.rows, db.records())
        for sql in ('DELETE FROM m3_sequence_maintenance', "UPDATE m3_sequence_maintenance SET sha256='x'"):
            with self.assertRaisesRegex(sqlite3.IntegrityError, 'append_only'), db.connection:
                db.connection.execute(sql)
        check_entry(db, BOOT, 5)
        for boot, cursor in ((OLD, 5), (BOOT, 6)):
            with self.assertRaises(ValueError):
                check_entry(db, boot, cursor)
        self.assertEqual(db.reserve(self.rows[0]['commandId'])[1], 'proposal_already_consumed')
        for value in (dict(proposal(), sequenceProfile='dual_view_sequence_v1'), proposal(bootId=OLD),
                      proposal(commandId='legacy'), proposal(motor=1), proposal(durationMs=550),
                      proposal(pwm=95), proposal(motor=4, kind='shoulder', pwm=0, percent=75,
                                                commandId='auto-m4-203-'+'b'*32, targetDegrees=200)):
            alternate = self.journal()
            self.maintain(db=alternate)
            with self.subTest(value=value):
                self.assertEqual(self.reserve(alternate, value)[1], 'unresolved_outcome_unknown')

    def test_withdrawn_setup_blocks_entry_and_reservation_but_preserves_history(self):
        from learning.m3_sequence_maintenance import withdraw_setup
        for db in (self.db, self.journal()):
            saved = self.maintain(db=db)['maintenanceSha256']
            with self.assertRaisesRegex(ValueError, 'reference_changed'):
                withdraw_setup(db, BOOT, '0'*64)
            check_entry(db, BOOT, 5)
            for _ in range(2):
                withdraw_setup(db, BOOT, saved)
            with self.assertRaisesRegex(ValueError, 'setup_withdrawn'):
                check_entry(db, BOOT, 5)
            self.assertEqual(db.records(), self.rows)
            with self.assertRaisesRegex(sqlite3.IntegrityError, 'append_only'), db.connection:
                db.connection.execute('DELETE FROM withdrawn_v2_setup')
        self.assertEqual(self.reserve(db, proposal())[1], 'unresolved_outcome_unknown')
        self.maintain(evidence('8'*32))
        check_entry(self.db, '8'*32, 5)
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 5)

    def test_empty_replacement_journal_never_authorizes_entry_or_reservation(self):
        db = BoundedActionJournal(self.root / 'replacement.db', 32)
        self.addCleanup(db.close)
        self.assertTrue(db.readiness()['ready'])
        with self.assertRaisesRegex(ValueError, 'maintenance_required'):
            check_entry(db, BOOT, 5)
        self.assertEqual(self.reserve(db, proposal())[1], 'unresolved_outcome_unknown')
        self.assertEqual(db.records()[0]['phase'], 'pending')
        no_profile = proposal(2)
        del no_profile['sequenceProfile']
        self.assertEqual(self.reserve(db, no_profile)[1], 'unresolved_outcome_unknown')

    def test_planned_stop_advances_only_verified_ordinal_and_cursor(self):
        self.maintain()
        row, error = self.reserve(self.db, proposal())
        self.assertIsNone(error)
        self.assertEqual((row['sequenceCursor'], row['sequenceOrdinal']), (5, 1))
        result = stopped(row['request']['action'])
        self.db.save(row['commandId'], 'known_terminal', result)
        check_entry(self.db, BOOT, 11)
        with self.assertRaisesRegex(ValueError, 'output_changed'):
            check_entry(self.db, BOOT, 5)
        value = proposal(2, motor=4, kind='shoulder', pwm=0, percent=75,
                         commandId='auto-m4-204-'+'b'*32, targetDegrees=200)
        second, error = self.reserve(self.db, value)
        self.assertIsNone(error)
        self.assertEqual((second['sequenceCursor'], second['sequenceOrdinal']), (11, 2))
        self.assertEqual(self.db.records()[:len(self.rows)], self.rows)

    def gripper(self, i, boot=BOOT, *, pwm=-153, ms=1500, timer=False, send=True, blocked=False, short=False,
                prefix=V2_CLOSE_PREFIX, timer_first=False):
        cid = prefix + f'{i:024x}' if pwm < 0 else f'seq-v2-{i:032x}'
        value = proposal(commandId=cid, motor=1, pwm=pwm, durationMs=ms, bootId=boot)
        row, error = self.reserve(self.db, value)
        self.assertEqual(error, 'unresolved_outcome_unknown' if blocked else None)
        if blocked or not send:
            self.db.save(cid, 'not_sent', BoundedActionExecutor._result(cid, 'not_sent', error or 'blocked'))
            return
        ordinal = row['sequenceOrdinal']
        result = stopped(value['action'])
        action = result['action']
        log, rec = action['outputLog'], action['record']
        log['bootId'] = boot
        start = 2000*ordinal
        elapsed = ms-100 if timer else 80
        rec.update(ordinal=ordinal, startedAtMs=start, endedAtMs=start+elapsed, elapsedMs=elapsed)
        if timer:
            rec['reason'] = 'duration_elapsed'
            del result['plannedStopAttempted'], result['plannedStopConfirmed']
        writes = log['entries'] = []
        steps = (abs(pwm)+9)//10 - int(short) if timer else 1
        for step in range(1, steps+1):
            writes.append(dict(motor=1, actionOrdinal=ordinal, atMs=start+50*step, reason='driver_write',
                               pwm=(1 if pwm > 0 else -1)*min(abs(pwm), step*10)))
        for motor in ([1] if timer else [])+[1, 2, 3, 4, 5]:
            writes.append(dict(motor=motor, actionOrdinal=ordinal, atMs=start+elapsed, reason='forced_off', pwm=0))
        for seq, entry in enumerate(writes, row['sequenceCursor']+1):
            entry['sequence'] = seq
        action['outputSequenceBounds'].update(first=writes[0]['sequence'], last=writes[-1]['sequence'])
        action['outputOffHostBounds']['latest'] = action['startHostBounds']['latest']+elapsed/1000
        if timer_first:
            meta = dict(earliest=30.95, evidenceRef='host-journal:causal-http')
            action['startHostBounds'].update(meta, method='submit_round_trip')
            action['outputOffHostBounds'].update(meta, method='terminal_round_trip')
            result.update(plannedStopAttempted=True, plannedStopConfirmed=False, plannedStopApplied=False,
                          lookupOutstandingAtStop=False,
                          stopHostBounds=dict(action['outputOffHostBounds'], earliest=32.25, method='stop_round_trip'))
        self.db.save(cid, 'known_terminal', result)

    def test_general_gripper_and_low_pwm_are_replayed_after_reboot(self):
        from learning.action_execution import V2_PWM_CLOSE_PREFIX
        fresh = evidence()
        for key in ('initialCapability', 'capability'):
            fresh[key].update(fullScalePwm=255, graspPwm='c105e0ff')
        self.maintain(fresh)
        self.gripper(1, prefix=V2_PWM_CLOSE_PREFIX, pwm=-255, timer=True)
        self.gripper(2, prefix=V2_PWM_CLOSE_PREFIX, pwm=-255, blocked=True)
        self.gripper(3, pwm=1, timer=True)
        self.gripper(4, prefix=V2_PWM_CLOSE_PREFIX, pwm=-1, blocked=True)
        self.maintain(evidence('8'*32))
        check_entry(self.db, '8'*32, 5)
        self.gripper(5, '8'*32, pwm=1, blocked=True)
        self.gripper(6, '8'*32, prefix=V2_PWM_CLOSE_PREFIX, pwm=-255, blocked=True)

    def test_full_open_timer_before_unapplied_brake(self):
        from learning.action_execution import V2_RAMP_PREFIX, verified_release_output
        self.maintain()
        self.gripper(1)
        self.gripper(2, pwm=153, timer=True, short=True, timer_first=True)
        self.gripper(3, blocked=True)
        self.gripper(4, pwm=153, timer=True, timer_first=True)
        result = self.db.records()[-1]['result']
        self.assertTrue(verified_release_output(result))
        for change in (dict(plannedStopApplied=True), dict(cancelAttempted=True),
                       dict(plannedStopConfirmed=True), dict(stopHostBounds={})):
            self.assertFalse(verified_release_output(dict(result, **change)))
        self.gripper(5, prefix=V2_RAMP_PREFIX)
        self.gripper(6, blocked=True)

    def test_close_requires_full_open_even_across_maintenance_and_new_boot(self):
        self.maintain()
        self.gripper(1, send=False)
        self.gripper(2)
        self.gripper(3, blocked=True)
        self.gripper(4, pwm=153, send=False)
        self.gripper(5, blocked=True)
        self.maintain(evidence('8'*32))
        self.gripper(6, '8'*32, blocked=True)
        self.gripper(7, '8'*32, pwm=153, timer=True)
        self.maintain(evidence('7'*32))
        self.gripper(8, '7'*32, timer=True)
        self.gripper(9, '7'*32, blocked=True)

    def test_ramp_and_original_share_the_same_lock(self):
        from learning.action_execution import V2_RAMP_PREFIX
        self.maintain()
        self.gripper(1, timer=True)
        self.maintain(evidence('8'*32))
        self.gripper(2, '8'*32, prefix=V2_RAMP_PREFIX, blocked=True)
        self.gripper(3, '8'*32, pwm=153, timer=True)
        self.gripper(4, '8'*32, prefix=V2_RAMP_PREFIX)
        self.gripper(5, '8'*32, blocked=True)

    def test_partial_open_wrong_pulse_and_manual_checkpoint_never_reset_close(self):
        self.maintain()
        self.gripper(1, timer=True)
        self.manual(cursor=27, count=1, change=lambda d: d['outputs']['entries'][0].update(motor=1, pwm=153))
        self.gripper(2, pwm=153)
        self.gripper(3, pwm=178, timer=True)
        self.gripper(4, pwm=153, ms=1200, timer=True)
        self.gripper(5, blocked=True)
        self.gripper(10, pwm=153, timer=True, short=True)
        self.gripper(11, blocked=True)
        boot = '8'*32
        self.maintain(evidence(boot))
        self.gripper(6, boot, blocked=True)
        self.gripper(7, boot, pwm=153, timer=True)
        self.gripper(8, boot)

    def test_cancel_failed_confirmation_history_change_or_second_unknown_block_new_id(self):
        for condition in ('cancelled', 'unconfirmed', 'changed', 'unknown', 'interrupted', 'bad_stop'):
            db = self.journal()
            self.maintain(db=db)
            row, error = self.reserve(db, proposal())
            self.assertIsNone(error)
            result = stopped(row['request']['action'], cancelled=condition == 'cancelled')
            if condition == 'unconfirmed':
                result.update(plannedStopConfirmed=False)
            if condition == 'bad_stop':
                result['action']['outputLog']['entries'][-1]['motor'] = 1
            if condition == 'changed':
                db.save(self.rows[-1]['commandId'], 'known_terminal', {})
            if condition != 'interrupted':
                db.save(row['commandId'], 'outcome_unknown' if condition == 'unknown' else 'known_terminal', result)
            with self.subTest(condition=condition):
                self.assertEqual(self.reserve(db, proposal(2))[1], 'unresolved_outcome_unknown')

    def powered_reader(self, boot):
        reader = Mock(spec=['capability','output_status','outputs','idle_owners'])
        data = evidence(boot)
        reader.capability.return_value = data['capability']
        reader.outputs.return_value = data['outputs']
        reader.output_status.side_effect = [_status(boot,5,t) for t in (600,700,800,900)]
        reader.idle_owners.return_value = dict(
            leases=dict(schemaVersion='motionbrain.manual_control_leases.v1',bootId=boot,
                        motors=[dict(motor=m,active=False)for m in range(1,6)]),
            sequence=dict(messageType='sequence_status',state='IDLE',faultLatched=False,
                          sensorBlocked=False,baseAngleActive=False,
                          sequence=dict(state='IDLE',totalCount=0,remainingMs=0)))
        return reader

    def powered(self, reader, **changes):
        args = dict(motor_disconnected=False, devices_connected=True, attended=True, powered_idle_boot='8'*32)
        args.update(changes)
        with patch('learning.m3_sequence_maintenance.time.monotonic',
                   side_effect=[10.,10.01,10.21,10.3,10.5,10.6]):
            return append_maintenance(self.db, self.prior, reader, **args)

    def test_powered_idle_after_unsent_preserves_full_history(self):
        self.maintain()
        for i in (1, 2, 3):
            row, error = self.reserve(self.db, proposal(i))
            self.assertIsNone(error)
            cid = row['commandId']
            if i == 1:
                self.db.save(cid, 'known_terminal', stopped(row['request']['action']))
            else:
                self.db.save(cid, 'not_sent', BoundedActionExecutor._result(cid, 'not_sent', 'ValueError'))
        original = self.db.records()
        for bad in (dict(dispatchAttempted=True), dict(automaticRetry=True), dict(action={})):
            self.db.save(cid, 'not_sent', dict(original[-1]['result'], **bad))
            reader = self.powered_reader('8'*32)
            with self.assertRaisesRegex(ValueError, 'v2_unsent_unverified'):
                self.powered(reader)
            self.assertFalse(reader.mock_calls)
        self.db.save(cid, 'not_sent', original[-1]['result'])
        result = self.powered(self.powered_reader('8'*32))
        self.assertFalse(result['executionAuthorized'])
        self.assertEqual(result['commandCount'], len(original))
        self.assertEqual(self.db.records(), original)
        check_entry(self.db, '8'*32, 5)

    def test_powered_idle_unsent_does_not_replace_a_completed_stop(self):
        self.maintain()
        row, error = self.reserve(self.db, proposal())
        self.assertIsNone(error)
        cid = row['commandId']
        self.db.save(cid, 'not_sent', BoundedActionExecutor._result(cid, 'not_sent', 'held'))
        reader = self.powered_reader('8'*32)
        with self.assertRaisesRegex(ValueError, 'powered_idle_prior_stop_required'):
            self.powered(reader)
        self.assertFalse(reader.mock_calls)

    def test_powered_idle_requires_new_boot_even_after_withdrawal(self):
        from learning.m3_sequence_maintenance import withdraw_setup, verify_setup
        from learning.table_depth import restart
        from learning.action_journal import digest
        saved = self.maintain()
        row,err = self.reserve(self.db, proposal())
        self.assertIsNone(err)
        self.db.save(row['commandId'],'known_terminal',stopped(row['request']['action']))
        withdraw_setup(self.db, BOOT, saved['maintenanceSha256'])
        before = self.db.records()
        for change in (dict(powered_idle_boot=BOOT),dict(attended=False),dict(devices_connected=False),
                       dict(motor_disconnected=True),dict(cancelled_before={})):
            reader = self.powered_reader('8'*32)
            with self.assertRaises(ValueError):
                self.powered(reader,**change)
            self.assertFalse(reader.mock_calls)
        new = '8'*32
        result = self.powered(self.powered_reader(new))
        self.assertFalse(result['executionAuthorized'])
        self.assertEqual(self.db.records(),before)
        check_entry(self.db,new,5)
        with self.assertRaises(ValueError):
            check_entry(self.db,BOOT,5)
        record = self.db.connection.execute('SELECT * FROM m3_sequence_maintenance WHERE boot_id=?',(new,)).fetchone()
        proof = json.loads(record[2])
        self.assertIs(proof['motorDisconnected'],False)
        route = dict(maintenanceSha256=record[1],releaseBoot='old',releaseCursor=35)
        self.assertEqual(restart(route,before,[record],new,5),('old',35))
        for bad in (dict(attended=False),dict(motorDisconnected=True),dict(inspectionSeconds=5),
                    dict(expectedBoot=BOOT),dict(after=proof['initialIdle'])):
            with self.assertRaises(ValueError):
                verify_setup(dict(proof,**bad),new)
        tampered = deepcopy(proof)
        tampered['owners']['leases']['motors'][1]['active'] = True
        with self.assertRaises(ValueError):
            restart(dict(route,maintenanceSha256=digest(tampered)),before,
                    [(new,digest(tampered),json.dumps(tampered))],new,5)
        self.assertIsNone(self.reserve(self.db,proposal(2,bootId=new))[1])

    def test_powered_idle_rejects_busy_changed_and_stale_observations(self):
        self.maintain()
        row,err = self.reserve(self.db,proposal())
        self.assertIsNone(err)
        self.db.save(row['commandId'],'known_terminal',stopped(row['request']['action']))
        for case in ('boot','lease','queue','angle','output','stale','lock','sensor','missing'):
            with self.subTest(case=case):
                new = '8'*32
                reader = self.powered_reader(new)
                owners = reader.idle_owners.return_value
                states = list(reader.output_status.side_effect)
                if case=='boot': reader.capability.return_value['bootId']=BOOT
                if case=='lease': owners['leases']['motors'][4]['active']=True
                if case=='queue': owners['sequence']['sequence']['totalCount']=1
                if case=='angle': states[-1]['shoulderAngle']['angleDeg']+=.5
                if case=='output': states[-1]['motors']['M4']['speed']=1
                if case=='stale': states[-2]['uptimeMs']=700
                if case=='lock': reader.capability.return_value['sequenceLocked']=True
                if case=='sensor': states[-1]['sensor']['blocked']=True
                if case=='missing': owners['leases']['motors'].pop()
                reader.output_status.side_effect = states
                with self.assertRaises(ValueError):
                    self.powered(reader)
                self.assertEqual(self.db.connection.execute('SELECT count(*) FROM m3_sequence_maintenance').fetchone(),(1,))

    def test_reboot_requires_fresh_maintenance_and_rechecks_the_intervening_sequence(self):
        self.maintain()
        row, error = self.reserve(self.db, proposal())
        self.assertIsNone(error)
        self.db.save(row['commandId'], 'known_terminal', stopped(row['request']['action']))
        new = '8'*32
        with self.assertRaises(ValueError):
            check_entry(self.db, new, 5)
        self.maintain(evidence(new))
        with self.assertRaises(ValueError):
            check_entry(self.db, BOOT, 11)
        check_entry(self.db, new, 5)
        self.db.save(row['commandId'], 'known_terminal', stopped(row['request']['action'], cancelled=True))
        with self.assertRaises(ValueError):
            check_entry(self.db, new, 5)
        self.reader.reset_mock()
        with self.assertRaises(ValueError):
            self.maintain(evidence('7'*32))
        self.assertFalse(self.reader.mock_calls)

    def resolve_timer(self, *, locked_fresh=False):
        self.maintain()
        row, error = self.reserve(self.db, proposal())
        self.assertIsNone(error)
        cid = row['commandId']
        result = BoundedActionExecutor._result(
            cid, 'outcome_unknown', 'ValueError', True, plannedStopAttempted=True,
            plannedStopConfirmed=False, lookupOutstandingAtStop=False,
            outputBaseline=dict(verifiedOffSequence=5, dropped=0),
            stopHostBounds=dict(earliest=31.35, latest=31.4, clockId='host', method='stop_round_trip',
                                evidenceRef='host-journal:causal-http'))
        self.db.save(cid, 'outcome_unknown', result)
        original = self.db.get(cid)
        with self.assertRaisesRegex(ValueError, 'resolution_required'):
            check_entry(self.db, BOOT, 12)
        action = stopped(row['request']['action'])['action']
        record = dict(action['record'], reason='duration_elapsed', endedAtMs=2105, elapsedMs=1105)
        log = evidence()['outputs']
        log['entries'].append(action['outputLog']['entries'][0])
        for i, motor in enumerate((3, 1, 2, 3, 4, 5)):
            log['entries'].append(dict(sequence=7+i, motor=motor, actionOrdinal=1, pwm=0,
                                       atMs=2100 if i == 0 else 2105, reason='forced_off'))
        reader = Mock(spec=['capability', 'lookup', 'status', 'outputs', 'output_status'])
        reader.capability.return_value = dict(evidence()['capability'], recordCount=1)
        reader.lookup.return_value = record
        reader.outputs.return_value = log
        reader.status.side_effect = [_status(BOOT, 12, t) for t in (3100, 4100)]
        reader.output_status.side_effect = [_status(BOOT, 12, t) for t in (3200, 4200)]
        clock = Mock()
        clock.monotonic.side_effect = [32., 32.3, 33., 33.3]
        prepared = observe_resolution(original, reader, clock=clock)
        if locked_fresh:
            # 일반 resolution 검사는 통과하는 응답도 V2 잠금이 있으면 INSERT 전에 거부한다.
            reader.capability.return_value = dict(reader.capability.return_value, sequenceLocked=True)
            snapshot = self.db.readiness()
            with self.assertRaises(ValueError):
                self.db.resolve(prepared, digest(prepared), reader, clock=clock)
            self.assertEqual(self.db.readiness(), snapshot)
            self.assertEqual(self.db.get(cid), original)
            self.assertEqual(self.db.connection.execute('SELECT COUNT(*) FROM action_resolutions').fetchone(), (0,))
            return
        resolution = self.db.resolve(prepared, digest(prepared), reader, clock=clock)
        self.assertTrue(resolution_valid(original, resolution))
        self.assertEqual(self.db.get(cid), original)
        return original, resolution

    def test_locked_fresh_resolution_never_consumes_append_only_slot(self):
        self.resolve_timer(locked_fresh=True)

    def test_resolution_preserves_both_unknown_rows_and_advances_only_new_ids(self):
        row, resolution = self.resolve_timer()
        cid = row['commandId']
        check_entry(self.db, BOOT, 12)
        self.assertFalse(self.db.readiness()['ready'])
        self.assertEqual(verify_prior(self.db.records(), {cid:resolution}, self.prior), self.rows[0])
        with self.assertRaises(ValueError):
            verify_prior(self.db.records(), {cid:resolution, 'orphan':resolution}, self.prior)
        self.assertEqual(self.db.reserve(cid)[1], 'proposal_already_consumed')
        next_row, error = self.reserve(self.db, proposal(2, motor=2))
        self.assertIsNone(error)
        self.assertEqual((next_row['sequenceCursor'], next_row['sequenceOrdinal']), (12, 2))
        self.assertEqual(self.db.records()[:-1], self.rows+[row])

    def test_reject_resolution_without_matching_unlocked_evidence_and_exact_prior_stop(self):
        row, resolution = self.resolve_timer()
        cid = row['commandId']
        for mutate in (lambda e: e['outputs']['entries'][5].update(atMs=1041),
                       lambda e: e['outputs']['entries'][-1].update(pwm=1),
                       lambda e: e['initialCapability'].update(sequenceLocked=True),
                       lambda e: e['outputStatus'].update(uptimeMs=3200),
                       lambda e: e['outputStatus']['outputProof'].update(sequenceAfter=11),
                       lambda e: e['terminalRecord'].update(ordinal=2),
                       lambda e: e['capability'].update(bootId=OLD)):
            invalid = deepcopy(resolution)
            mutate(invalid['freshEvidence'])
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                _progress([row], BOOT, {cid:invalid})
        for mutate in (lambda r: r.update(plannedStopConfirmed=True), lambda r: r.update(cancelAttempted=True),
                       lambda r: r['stopHostBounds'].update(latest=30.),
                       lambda r: r['stopHostBounds'].update(method='cancel_round_trip')):
            changed = deepcopy(row)
            mutate(changed['result'])
            invalid = deepcopy(resolution)
            for item in (invalid, invalid['preparedEvidence'], invalid['freshEvidence']):
                item['originalRowSha256'] = digest(changed)
            invalid['confirmedSha256'] = digest(invalid['preparedEvidence'])
            self.assertTrue(resolution_valid(changed, invalid))
            with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                _progress([changed], BOOT, {cid:invalid})

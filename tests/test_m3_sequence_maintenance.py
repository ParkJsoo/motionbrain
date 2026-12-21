"""실제 장치나 운영 원장에 접근하지 않는 V2 부팅 정비·예약 회귀 검사."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import SCHEMA, BoundedActionExecutor, _action_evidence
from learning.action_journal import BoundedActionJournal
from learning.m3_sequence_maintenance import PROFILE, append_maintenance, check_entry, load_prior
from tests.test_m3_maintenance import OLD, after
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
        db.insert(cid, fingerprint, value, 50., {})
        return db.reserve(cid)

    def maintain(self, data=None, *, db=None, disconnected=True, connected=True):
        data = data or evidence()
        self.reader.capability.side_effect = [data['initialCapability'], data['capability']]
        self.reader.output_status.side_effect = [data['initialStatus'], data['outputStatus']]
        self.reader.outputs.return_value = data['outputs']
        with patch('learning.m3_maintenance.time') as clock:
            clock.monotonic.side_effect = [30., 30.3]
            return append_maintenance(db or self.db, self.prior, self.reader,
                                      motor_disconnected=disconnected, devices_connected=connected)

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

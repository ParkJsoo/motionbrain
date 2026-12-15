"""모터 전원 분리용 M3, 단발 접근과 일반 펄스 계약을 가상 시계로 비교한다."""
from copy import deepcopy
import unittest
from unittest.mock import Mock

from learning.action_execution import (M3_APPROACH_PROFILE, M3_WINDOW_PROFILE, checked_record,
                                       selected_output_window, selected_outputs)
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from tests.test_action_port import status
from tests.test_bounded_service_native import NativeServiceFixture


def request(rec):
    return dict(bootId=rec['bootId'], commandId=rec['commandId'], kind='pulse', motor=3,
                pwm=95, durationMs=550, targetDegrees=0, percent=0)


class M3WindowTest(NativeServiceFixture, unittest.TestCase):
    variants = ('dual', 'm3_window', 'm3_approach')

    def sample(self, case='normal', variant='m3_window'):
        cap, raw, ring = self.run_case('m3-' + case, variant)
        self.assertEqual(cap['profile'], {'dual': 'dual_view_timer_v1', 'm3_window': M3_WINDOW_PROFILE,
                                          'm3_approach': M3_APPROACH_PROFILE}[variant])
        rec = checked_record(raw, request(raw))
        return cap, rec, ring

    def test_replay_and_waveform_change(self):
        for variant, terminal, end, cutoff, area in (
                ('dual', 'timed_out', 552, 551, 26395),
                ('m3_window', 'completed', 542, 541, 25445)):
            cap, rec, ring = self.sample(variant=variant)
            self.assertFalse(cap['active'])
            self.assertEqual((rec['state'], rec['elapsedMs']), (terminal, end))
            e = selected_output_window(ring, rec, 5, 0)['entries']
            self.assertEqual(len(e), 16)
            self.assertEqual(e[10]['atMs'] - rec['startedAtMs'], cutoff)
            self.assertEqual(sum(a['pwm']*(b['atMs']-a['atMs']) for a,b in zip(e,e[1:])), area)

    def test_deadline_includes_stop_latency_and_wrap(self):
        for case, end in [('cost-9', 550), ('cost-10', 551), ('blocked', 553), ('late', 552), ('wrap', 542)]:
            with self.subTest(case=case):
                _, rec, ring = self.sample(case)
                self.assertEqual(rec['elapsedMs'], end)
                self.assertEqual(rec['state'], 'completed' if end <= 550 else 'timed_out')
                self.assertEqual(rec['overrunMs'], max(0, end-550))
                selected_output_window(ring, rec, 5, 0)

    def test_service_first_at_cutoff_preserves_deadline_and_manual_override(self):
        for case, end, state, reason in (
                ('service', 550, 'completed', 'm3_stop_window'),
                ('service-late', 551, 'timed_out', 'deadline_exceeded'),
                ('service-manual', 551, 'cancelled', 'operator_override')):
            with self.subTest(case=case):
                _, rec, ring = self.sample(case)
                self.assertEqual((rec['state'], rec['reason'], rec['elapsedMs']), (state, reason, end))
                entries = selected_output_window(ring, rec, 5, 0)['entries']
                first_off = next(e for e in entries if not e['pwm'])
                self.assertEqual((first_off['motor'], first_off['atMs'] - rec['startedAtMs']), (3, 540))

    def test_ordinary_pulse_cannot_complete_through_stop_or_safety_change(self):
        for case, end, state, reason in (
                ('normal', 550, 'completed', 'duration_elapsed'),
                ('light', 550, 'completed', 'duration_elapsed'),
                ('cost', 551, 'timed_out', 'deadline_exceeded'),
                ('stop', 550, 'cancelled', 'operator_override'),
                ('late-stop', 551, 'cancelled', 'operator_override'),
                ('manual', 550, 'cancelled', 'operator_override'),
                ('fault', 550, 'cancelled', 'state_changed')):
            with self.subTest(case=case):
                _, rec, ring = self.sample('edge-' + case, 'dual')
                self.assertEqual((rec['state'], rec['reason'], rec['elapsedMs']), (state, reason, end))
                entries = selected_output_window(ring, rec, 5, 0)['entries']
                stops = [e for e in entries if not e['pwm']]
                self.assertEqual([e['motor'] for e in stops], [3, 1, 2, 3, 4, 5])
                self.assertEqual(stops[0]['atMs'] - rec['startedAtMs'], 550)
                self.assertEqual(entries[-6:], stops)

    def test_no_success_after_intervention_or_lost_stop(self):
        for case in ('cancel','pending','manual','deadman','fault','stall','unknown'):
            with self.subTest(case=case):
                cap, rec, ring = self.sample(case)
                if case != 'unknown':
                    selected_output_window(ring, rec, 5, 0)
                self.assertEqual(cap['active'], case == 'unknown')
                self.assertEqual(rec['state'], {'fault':'failed', 'unknown':'outcome_unknown'}.get(case,'cancelled'))

    def test_timeout_still_requires_complete_direction_and_stop_evidence(self):
        _, rec, ring = self.sample('late')
        self.assertEqual(rec['state'], 'timed_out')
        selected_output_window(ring, rec, 5, 0)
        for n in (1, 5):
            with self.assertRaises(ValueError):
                selected_output_window(dict(ring, entries=ring['entries'][:-n]), rec, 5, 0)
        ring['entries'][5]['pwm'] = -255
        with self.assertRaises(ValueError):
            selected_output_window(ring, rec, 5, 0)

    def test_host_rejects_foreign_or_late_receipts(self):
        _, rec, ring = self.sample()
        for edits in (dict(commandId='ordinary'), dict(reason='duration_elapsed'), dict(ordinal=2),
                      dict(outputOff=False), dict(elapsedMs=539,endedAtMs=1539),
                      dict(elapsedMs=551,endedAtMs=1551,overrunMs=1)):
            changed = dict(rec, **edits)
            with self.assertRaises(ValueError):
                checked_record(changed, request(changed))
        for idx, edits in [(5,dict(pwm=-10)),(15,dict(atMs=1539)),(17,dict(motor=3)),
                           (19,dict(reason='driver_write')),(20,dict(sequence=22))]:
            changed = deepcopy(ring)
            changed['entries'][idx].update(edits)
            with self.assertRaises(ValueError):
                selected_output_window(changed, rec, 5, 0)

    def test_approach_cutoff_and_full_stop_include_all_writes(self):
        for case, first_zero, terminal in (('normal', 541, 542), ('wrap', 541, 542), ('service', 540, 550),
                                           ('cost-9', 541, 550), ('cost-10', 541, 551), ('service-late', 540, 551),
                                           ('blocked', 541, 553), ('late', 551, 552)):
            with self.subTest(case=case):
                cap, rec, ring = self.sample(case, 'm3_approach')
                self.assertEqual((cap['recordCount'], cap['recordCapacity']), (1, 1))
                self.assertEqual(rec['commandId'], 'm3-approach-' + rec['bootId'])
                self.assertEqual(rec['elapsedMs'], terminal)
                self.assertEqual((rec['state'], rec['reason']), ('completed', 'm3_approach_window')
                                 if terminal <= 550 else ('timed_out', 'deadline_exceeded'))
                writes = selected_output_window(ring, rec, 5, 0)['entries']
                self.assertEqual([w['pwm'] for w in writes], list(range(10, 100, 10)) + [95] + [0]*6)
                self.assertEqual((writes[10]['atMs']-rec['startedAtMs']) % 2**32, first_zero)

    def test_approach_blocks_intervention_incomplete_ramp_and_reuse(self):
        self.assertEqual(self.run_case('m3-used', 'm3_approach'), [])
        for case, expected in (('cancel', 'cancelled'), ('stall', 'cancelled'), ('edge-stop', 'cancelled'),
                               ('edge-late-stop', 'cancelled'), ('service-manual', 'cancelled'),
                               ('deadman', 'cancelled'), ('fault', 'failed'), ('unknown', 'outcome_unknown'),
                               ('short-ramp', 'outcome_unknown')):
            with self.subTest(case=case):
                cap, rec, ring = self.sample(case, 'm3_approach')
                self.assertEqual(rec['state'], expected)
                self.assertEqual(cap['active'], expected == 'outcome_unknown')
                if expected != 'outcome_unknown':
                    selected_output_window(ring, rec, 5, 0)
                if case == 'cancel':
                    self.assertEqual(rec['elapsedMs'], 539)
                if case == 'service-manual':
                    self.assertEqual((rec['reason'], rec['overrunMs']), ('operator_override', 1))

    def test_approach_rejects_wrong_epoch_reason_and_partial_or_late_trace(self):
        _, rec, ring = self.sample(variant='m3_approach')
        for edits in (dict(commandId='ordinary'), dict(commandId='m3-window-' + rec['bootId']),
                      dict(commandId='m3-approach-' + 'b'*32), dict(reason='m3_stop_window'), dict(ordinal=2)):
            changed = dict(rec, **edits)
            with self.assertRaises(ValueError):
                checked_record(changed, request(changed))
        for fault in ('short', 'after', 'late', 'missing', 'reversed'):
            entries = deepcopy(ring['entries'])
            if fault == 'short':
                del entries[14]
                for e in entries[14:]:
                    e['sequence'] -= 1
            elif fault == 'after':
                entries.append(dict(entries[-1], sequence=22, actionOrdinal=0))
            elif fault == 'late':
                entries[14]['atMs'] = rec['startedAtMs']+540
            elif fault == 'missing':
                entries.pop()
            else:
                entries[7]['pwm'] = -30
            with self.subTest(fault=fault), self.assertRaises(ValueError):
                selected_output_window(dict(ring, entries=entries), rec, 5, 0)

    def test_explicit_profile_and_fresh_boot_required(self):
        for variant in ('m3_window', 'm3_approach'):
            with self.subTest(variant=variant):
                self.check_profile(variant)

    def test_approach_full_log_must_retain_exact_initial_off(self):
        _, rec, ring = self.sample(variant='m3_approach')
        before = dict(ring, entries=ring['entries'][:5], verifiedOffSequence=5)
        self.assertEqual(len(selected_outputs(ring, rec, before, allow_rolled_history=True)['entries']), 16)
        for edit in (dict(pwm=90), dict(motor=5), dict(actionOrdinal=99), dict(reason='driver_write'),
                     dict(atMs=None), dict(pwm=False)):
            changed = deepcopy(ring)
            changed['entries'][0].update(edit)
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                selected_output_window(changed, rec, 5, 0)
        changed = deepcopy(ring)
        changed['entries'][0]['atMs'] += 1
        with self.assertRaises(ValueError):
            selected_outputs(changed, rec, before, allow_rolled_history=True)

    def check_profile(self, variant):
        cap, rec, ring = self.sample(variant=variant)
        r = request(rec)
        p = BoundedActionHTTP('http://offline.invalid', writes_enabled=True,
                              token_provider=lambda:'fixture', allow_rolled_history=True)
        p.reader = Mock()
        p.reader.capability.return_value = dict(cap, recordCount=0)
        p.reader.outputs.return_value = dict(ring, entries=ring['entries'][:5])
        p.reader.status.return_value = status()
        st = dict(schemaVersion='collection.v1', state='ARMED', motorEnabled=False, motors=status()['motors'],
                  outputProof=dict(schemaVersion='driver_cursor.v1',bootId=r['bootId'],stable=True,
                                   sequenceBefore=5,sequenceAfter=5))
        p.transport.get = Mock(return_value=({'status':200,'json':st},None))
        with self.assertRaises(DeviceReadError):
            p.preflight(r)
        p.required_profile = cap['profile']
        self.assertEqual(p.preflight(r)['verifiedOffSequence'], 5)
        saved = p.reader.outputs.return_value
        for edit in (dict(bootId='f'*32 if r['bootId'] != 'f'*32 else 'a'*32),
                     dict(entries=[dict(saved['entries'][0], pwm=1), *saved['entries'][1:]])):
            p.reader.outputs.return_value = dict(saved, **edit)
            with self.assertRaises(DeviceReadError):
                p.preflight(r)
            self.assertIsNone(p._prepared)
        p.reader.outputs.return_value = saved
        with self.assertRaises(DeviceReadError):
            p.preflight(dict(r,commandId='ordinary'))
        other = 'm3-window-' if variant == 'm3_approach' else 'm3-approach-'
        with self.assertRaises(DeviceReadError):
            p.preflight(dict(r,commandId=other+r['bootId']))
        p.reader.capability.return_value = cap
        with self.assertRaises(DeviceReadError):
            p.preflight(r)
        p.required_profile = 'dual_view_timer_v1'
        p.reader.capability.return_value = dict(cap,recordCount=0,profile='dual_view_timer_v1')
        with self.assertRaises(DeviceReadError):
            p.preflight(r)

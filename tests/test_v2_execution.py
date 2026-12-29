"""실제 정비·호스트 원장과 모의 V2 전송 경로를 함께 검증한다."""
from contextlib import closing
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning.action_execution import (BoundedActionExecutor, SEQUENCE_V2, V2_CLOSE_PREFIX, canonical_request,
                                       check_v2_shoulder, selected_output_window)
from learning.action_port import BoundedActionHTTP
from learning.device_adapter import DeviceReadError
from learning.m3_sequence_maintenance import append_maintenance, check_entry, _progress
from learning.dual_view_policy import _stop_reason
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from tests.test_autonomous_output import profile
from tests.test_m3_sequence_maintenance import BOOT, evidence, recovered
from tools.run_dual_view_policy import live_catalog


PLAN = dict(controllerProfile=SEQUENCE_V2, poseAwareCandidates=True, useDevicePoseLimits=True,
            ackAlignedGripperCapture=True, asyncActionLookup=True, responsePolicy={},
            minDispatchVisualReserve=.4, maxAge=.69, maxSkew=.69)


class SequencePort(FakePort):
    required_profile = SEQUENCE_V2
    allow_rolled_history = True
    count = 0

    def __init__(self, clock):
        super().__init__(clock)
        self.logbook = evidence()['outputs']
        self.stops = 0

    def preflight(self, request):
        self.sequence_count = self.count
        return dict(deepcopy(self.logbook), verifiedOffSequence=len(self.logbook['entries']))

    def submit(self, request):
        result = super().submit(request)
        self.count += 1
        self.last_record['ordinal'] = result['record']['ordinal'] = self.count
        return result

    def planned_stop(self, request):
        self.stops += 1
        if self.failure == 'lost':
            raise TimeoutError()
        self.last_record.update(state='completed', reason='planned_stop', endedAtMs=100100, elapsedMs=100,
                                outputOff=True, cancelApplied=self.failure != 'race')
        return self.last_record

    def outputs(self):
        rec = self.last_record
        rows = self.logbook['entries']
        for i, motor in enumerate([rec['motor'], 1, 2, 3, 4, 5]):
            rows.append(dict(sequence=len(rows)+1, actionOrdinal=rec['ordinal'], motor=motor,
                             pwm=0 if i else -10, reason='forced_off' if i else 'driver_write',
                             atMs=100050 if not i else rec['endedAtMs']))
        return deepcopy(self.logbook)


class SequenceTest(unittest.TestCase):
    def setUp(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        clock = FakeClock()
        self.port = SequencePort(clock)
        self.menu = live_catalog(PLAN, {'elbow/up': profile('elbow/up', 178, 1200)})
        self.core = self.enterContext(closing(BoundedActionExecutor(root/'actions.db', self.port, self.menu, clock=clock)))
        rows, prior = recovered()
        db = self.core.journal
        for row in rows:
            db.insert(row['commandId'], row['fingerprint'], row['request'], row['expiresAt'], {})
            db.save(row['commandId'], row['phase'], row['result'])
        data = evidence()
        data['initialCapability']['fullScalePwm'] = data['capability']['fullScalePwm'] = 255
        reader = Mock()
        reader.capability.side_effect = [data['initialCapability'], data['capability']]
        reader.output_status.side_effect = [data['initialStatus'], data['outputStatus']]
        reader.outputs.return_value = data['outputs']
        with patch('learning.m3_maintenance.time') as t:
            t.monotonic.side_effect = [10., 10.3]
            append_maintenance(db, prior, reader, motor_disconnected=True, devices_connected=True)

    def step(self, n, decision='planned_stop', **options):
        cid = self.menu.command_id('elbow/up', f'{n:032x}')
        request = self.menu.request('elbow/up', 220, BOOT, cid)
        self.core.propose(request)
        args = dict(dispatch_guard=lambda _: None, lookup_worker=LookupWorkerFixture(None),
                    motion_feedback=lambda *_: decision, feedback_deadline=lambda: 101.)
        return self.core.confirm(cid, confirmed_request=request, **dict(args, **options))

    def test_wrong_shoulder_scale_consumes_only_the_unsent_id(self):
        label = 'shoulder/down'
        menu = live_catalog(PLAN, {label: profile(label, 204, 1500)})
        self.core.limits = menu
        cid = menu.command_id(label, 'e'*32)
        req = menu.request(label, 200., BOOT, cid)
        self.core.propose(req)
        result = self.core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                                   lookup_worker=LookupWorkerFixture(None), motion_feedback=lambda *_: 'planned_stop',
                                   feedback_deadline=lambda: 101.)
        self.assertEqual((result['executionState'], result['dispatchAttempted']), ('not_sent', False))
        self.assertFalse(self.port.posts)
        check_entry(self.core.journal, BOOT, 5)
        self.core.limits = self.menu
        self.assertTrue(self.step(1)['plannedStopConfirmed'])

    def test_full_scale_shoulder_stop_replays_with_its_own_multiplier(self):
        label = 'shoulder/down'
        menu = live_catalog(PLAN, {label: profile(label, 255, 1500)})
        self.core.limits = menu
        cid = menu.command_id(label, 'f'*32)
        req = menu.request(label, 200., BOOT, cid)
        self.assertEqual((cid, req['percent']), ('auto-m4-255-' + 'f'*32, 100))
        self.port.m4_preflight_evidence = dict(
            request=req, verified=True, schemaVersion='motionbrain.m4_preflight.v1',
            fullStatusReceipt=dict(status=200, json=dict(shoulderAngle=dict(motorDefaultSpeed=255, angleDeg=200.))))
        original = self.port.outputs

        def outputs():
            log = original()
            rows = log['entries']
            rows.insert(-5, dict(rows[-5], motor=4))
            for index, row in enumerate(rows, 1):
                row['sequence'] = index
            return log

        self.core.propose(req)
        with patch.object(self.port, 'outputs', outputs):
            result = self.core.confirm(cid, confirmed_request=req, dispatch_guard=lambda _: None,
                                       lookup_worker=LookupWorkerFixture(None), motion_feedback=lambda *_: 'planned_stop',
                                       feedback_deadline=lambda: 101.)
        self.assertEqual(self.port.posts, [req])
        self.assertTrue(result['plannedStopConfirmed'])
        check_entry(self.core.journal, BOOT, 12)
        row = self.core.journal.records()[-1]
        _progress([row], BOOT)  # 정상 종료 뒤 다른 부팅의 정비에서 같은 원행을 검증할 수 있다.
        with self.assertRaisesRegex(ValueError, 'v2_pwm_contract_changed'):
            _progress([row], BOOT, initial=evidence())  # 과거 204 전용 부팅과 섞지 않는다.
        row['result']['m4PreflightEvidence']['fullStatusReceipt']['json']['shoulderAngle']['motorDefaultSpeed'] = 204
        with self.assertRaisesRegex(ValueError, 'v2_speed_changed'):
            _progress([row], BOOT)

    def test_two_new_ids_and_late_five_off(self):
        first = self.step(1)
        self.assertTrue(first['plannedStopConfirmed'], first)
        self.assertNotIn('cancelAttempted', first)
        self.assertEqual(self.step(2)['action']['record']['ordinal'], 2)
        self.assertEqual((self.port.stops, len(self.port.posts)), (2, 2))
        record = first['action']['record']
        log = first['action']['outputLog']
        log['entries'][-1]['atMs'] += 1000
        record.update(elapsedMs=1100, endedAtMs=101100)
        with self.assertRaisesRegex(ValueError, 'sequence_stop'):
            selected_output_window(dict(log, dropped=5), record, 5, 5)

    def test_lost_stop_does_not_send_cancel_or_replacement(self):
        self.port.failure = 'lost'
        result = self.step(1)
        self.assertEqual(result['executionState'], 'outcome_unknown')
        self.assertFalse(result['plannedStopConfirmed'])
        self.core.cancel(result['commandId'])
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((self.port.stops, len(self.port.posts), self.port.cancels), (1, 1, []))

    def test_stop_race_does_not_continue(self):
        self.port.failure = 'race'
        self.assertFalse(self.step(1)['plannedStopConfirmed'])
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def test_cancelled_is_not_planned(self):
        result = self.step(1, 'cancel')
        self.assertTrue(result['cancelAttempted'])
        self.assertNotIn('plannedStopConfirmed', result)
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def timer_race(self, applied=False, *, planned=False):
        def feedback(*_):
            self.port.clock.sleep(1.078 if planned else 1.231)
            return 'planned_stop' if planned else 'cancel'

        def cancel(request):
            if planned:
                self.port.stops += 1
            else:
                self.port.cancels.append(request)
            self.port.clock.sleep(.055)
            self.port.last_record.update(state='completed', reason='duration_elapsed', outputOff=True,
                                         elapsedMs=1101, endedAtMs=101101, cancelApplied=applied)
            if applied is None:
                del self.port.last_record['cancelApplied']
            return self.port.last_record

        def outputs():
            log = original()
            entries = log['entries']
            entries.insert(-5, dict(entries[-5], motor=3, atMs=101100))
            for index, entry in enumerate(entries, 1):
                entry['sequence'] = index
            return log

        original = self.port.outputs
        with patch.object(self.port, 'planned_stop' if planned else 'cancel', cancel), patch.object(self.port, 'outputs', outputs):
            return self.step(1, motion_feedback=feedback)

    def test_timer_off_window_never_extends_the_drive_budget(self):
        action = self.timer_race(planned=True)['action']
        log, rec = dict(action['outputLog'], dropped=5), action['record']
        for offset in (1097, 1098, 1099, 1100, 1096, 1101):
            log['entries'][-6]['atMs'] = rec['startedAtMs'] + offset
            if 1097 <= offset <= 1100:
                selected_output_window(log, rec, 5, 0)
            else:
                with self.assertRaisesRegex(ValueError, 'sequence_stop'):
                    selected_output_window(log, rec, 5, 0)
        log['entries'][-7]['atMs'] = log['entries'][-6]['atMs'] = rec['startedAtMs'] + 1097
        with self.assertRaisesRegex(ValueError, 'sequence_drive'):
            selected_output_window(log, rec, 5, 0)

    def test_timer_during_planned_stop_preserves_off_proof_and_checks_for_next_action(self):
        result = self.timer_race(planned=True)
        self.assertEqual(result['executionState'], 'known_terminal')
        self.assertEqual(result['action']['record']['reason'], 'duration_elapsed')
        self.assertTrue(result['plannedStopAttempted'])
        self.assertIs(result['plannedStopConfirmed'], False)
        self.assertIs(result['plannedStopApplied'], False)
        self.assertEqual((len(self.port.posts), self.port.stops, self.port.cancels), (1, 1, []))
        step = Mock(sequence_v2=True, timing={}, label='elbow/up', close_id=None,
                    trace=[dict(postAckPair=True, decision='planned_stop')])
        def outcome():
            return _stop_reason(step, result, closing=False, intentional=False,
                                finish_after=None, more_actions=True)
        self.assertIsNone(outcome())
        step.timing['observationExpiredAt'] = 101.1
        self.assertEqual(outcome(), 'observation_expired_at_terminal')
        step.timing.clear()
        step.trace[-1]['decision'] = 'continue'
        self.assertEqual(outcome(), 'visual_termination_unverified')
        check_entry(self.core.journal, BOOT, 12)
        row = self.core.journal.records()[-1]
        for mutate in (lambda r: r.update(plannedStopApplied=True),
                       lambda r: r.update(plannedStopConfirmed=True),
                       lambda r: r.pop('stopHostBounds'),
                       lambda r: r['stopHostBounds'].update(clockId='other'),
                       lambda r: r['action']['outputLog']['entries'][-1].update(pwm=1)):
            bad = deepcopy(row)
            mutate(bad['result'])
            with self.assertRaises(ValueError):
                _progress([bad], BOOT)

    def test_timer_without_explicit_stop_disposition_is_not_confirmed(self):
        self.assertEqual(self.timer_race(applied=None, planned=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((self.port.stops, len(self.port.posts)), (1, 1))

    def test_timer_cannot_also_claim_a_planned_stop(self):
        self.assertEqual(self.timer_race(applied=True, planned=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])

    def test_timer_before_cancel_still_ends_episode_but_preserves_next_cursor(self):
        result = self.timer_race()
        self.assertIs(result['cancelApplied'], False)
        step = Mock(sequence_v2=True, timing={})
        self.assertEqual(_stop_reason(step, result, closing=False, intentional=False,
                                      finish_after=None, more_actions=True), 'timer_completed_before_cancel')
        check_entry(self.core.journal, BOOT, 12)
        self.assertTrue(self.core.stop_requested.is_set())
        row = self.core.journal.records()[-1]
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual((len(self.port.posts), len(self.port.cancels)), (1, 1))
        # 이전 호스트는 응답의 적용 여부를 별도로 보존하지 않았다.
        del row['result']['cancelApplied']
        self.assertEqual(_progress([row], BOOT), (12, 2))
        for mutate in (lambda r: r.update(cancelConfirmed=True),
                       lambda r: r.update(cancelApplied=True),
                       lambda r: r.update(plannedStopConfirmed=True),
                       lambda r: r['cancelHostBounds'].update(earliest=100.2),
                       lambda r: r['cancelHostBounds'].update(clockId='other'),
                       lambda r: r['cancelHostBounds'].update(latest=float('nan')),
                       lambda r: r['action']['outputOffHostBounds'].update(latest=104.),
                       lambda r: r['action']['outputLog']['entries'][-1].update(pwm=1)):
            bad = deepcopy(row)
            mutate(bad['result'])
            with self.assertRaises(ValueError):
                _progress([bad], BOOT)

    def test_timer_with_contradictory_cancel_response_stays_locked(self):
        self.assertEqual(self.timer_race(applied=True)['executionState'], 'outcome_unknown')
        self.assertFalse(self.step(2)['dispatchAttempted'])
        self.assertEqual(len(self.port.cancels), 1)

    def test_monitor_and_ordinal_required_before_submit(self):
        for i, change in enumerate((dict(lookup_worker=None), dict(motion_feedback=None),
                                    dict(feedback_deadline=None), dict(recover_cancel_reads=True))):
            self.assertFalse(self.step(i, **change)['dispatchAttempted'])
        self.port.count = 1
        self.assertFalse(self.step(5)['dispatchAttempted'])
        self.assertFalse(self.port.posts)


class PlanTest(unittest.TestCase):
    def test_close_id_and_exact_pulse_are_exclusive(self):
        cid = 'seq-v2-c105e001' + 'a'*24
        self.assertEqual(cid, V2_CLOSE_PREFIX + 'a'*24)
        req = dict(profile('gripper/close', 153, 1500)['command'], commandId=cid, bootId=BOOT)
        self.assertEqual(canonical_request(req), req)
        ramp = dict(req, commandId='seq-v2-c105e002'+'a'*24)
        self.assertEqual(canonical_request(ramp), ramp)
        for change in [dict(pwm=-154), dict(pwm=153), dict(motor=2), dict(durationMs=1499)]:
            with self.assertRaises(ValueError):
                canonical_request(dict(ramp, **change))
        for changes in (dict(commandId='seq-v2-'+'a'*32), dict(commandId=cid[:-1]),
                        dict(commandId=cid+'a'), dict(commandId=cid[:-1]+'A'),
                        dict(motor=2), dict(pwm=153), dict(pwm=-154), dict(durationMs=1499),
                        dict(motor=4, kind='shoulder', pwm=0, percent=75, targetDegrees=215.)):
            with self.subTest(changes=changes), self.assertRaisesRegex(ValueError, 'invalid_sequence_v2_request'):
                canonical_request(dict(req, **changes))
        opened = dict(req, commandId='seq-v2-'+'a'*32, pwm=153)
        self.assertEqual(canonical_request(opened), opened)

    def test_contract(self):
        profiles = {'shoulder/down': profile('shoulder/down', 204, 1500)}
        menu = live_catalog(PLAN, profiles)
        self.assertFalse(menu.eligible_at(196.2))
        self.assertEqual(menu.eligible_at(197), ['shoulder/down'])
        for changes in (dict(asyncActionLookup=False), dict(useDevicePoseLimits=False), dict(maxAge=.70),
                        dict(minDispatchVisualReserve=.39), dict(recoverCancelledReads=True)):
            with self.assertRaises(ValueError):
                live_catalog(dict(PLAN, **changes), profiles)
        with self.assertRaises(ValueError):
            live_catalog(PLAN, {'gripper/close': profile('gripper/close')})

    def test_lowering_duration_and_settlement_are_independent(self):
        rec = dict(motor=4, state='completed', targetReached=True, startedAtMs=1000, elapsedMs=1250)
        off = [dict(motor=m, pwm=0, reason='forced_off', atMs=1650) for m in (4,1,2,3,4,5)]
        drive = dict(motor=4, pwm=-20)
        check_v2_shoulder(rec, [drive, *off])
        for bad in ([drive, dict(off[0], atMs=1651), *off[1:]], [drive, off[0], drive, *off]):
            with self.assertRaises(ValueError):
                check_v2_shoulder(rec, bad)
        with self.assertRaises(ValueError):
            check_v2_shoulder(dict(rec, elapsedMs=1249), [drive, *off])

    def test_locked_or_wrong_profile_no_http_submit(self):
        req = dict(profile('elbow/down')['command'], commandId='seq-v2-'+'c'*32, bootId=BOOT)
        port = BoundedActionHTTP('http://localhost', required_profile=SEQUENCE_V2, writes_enabled=True,
                                 token_provider=lambda: 'test', allow_rolled_history=True)
        port.reader = Mock()
        for changes in (dict(sequenceLocked=True), dict(stopOverrun=True), dict(shoulderDownCutoffMs=651),
                        dict(profile='dual_view_sequence_v1')):
            port.reader.capability.return_value = dict(evidence()['capability'], **changes)
            with self.assertRaises(DeviceReadError):
                port.preflight(req)
            with self.assertRaises(DeviceReadError):
                port.planned_stop(req)
        for changes in (dict(pwm=0), dict(durationMs=1510), dict(motor=1, pwm=-178)):
            with self.assertRaises(ValueError):
                canonical_request(dict(req, **changes))

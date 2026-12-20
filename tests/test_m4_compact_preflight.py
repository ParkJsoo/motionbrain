"""기존 네 번의 GET 안에서 M4의 최종 스냅샷과 원장 증거를 검증한다."""
import copy
from pathlib import Path
import unittest
from unittest.mock import Mock

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.action_journal import digest
from learning.device_adapter import DeviceReadError
from tests.test_action_execution import request
from tests import test_action_port as http_fixture


class M4CompactPreflightTest(unittest.TestCase):
    port = http_fixture.ActionHTTPTest.port

    def setUp(self):
        http_fixture.ActionHTTPTest.setUp(self)
        self.state['shoulderAngle']['ageMs'] = 26
        self.collection['shoulderAngle'] = dict(self.state['shoulderAngle'], ageMs=20, angleDeg=234.5)
        self.req = dict(request(), kind='shoulder', motor=4, pwm=0, targetDegrees=234.25, percent=75)

    def make_executor(self, port, name='m4.sqlite'):
        limits = ActionLimits(motor=4, max_duration_ms=100, max_pwm=0, max_percent=75,
                              min_degrees=230, max_degrees=245)
        core = BoundedActionExecutor(Path(self.temp.name)/name, port, limits, clock=self.clock)
        self.addCleanup(core.close)
        core.propose(self.req)
        return core

    def test_autonomous_speed_requires_firmware_admission_support(self):
        port = self.port(allow_rolled_history=True)
        cap = port.reader.capability()
        cap.update(profile='dual_view_timer_v1')
        port.reader.capability = Mock(return_value=cap)
        req = dict(self.req, commandId='auto-m4-204-'+'b'*32, durationMs=1000)
        self.state['shoulderAngle']['motorDefaultSpeed'] = 204
        for value in (None, False, 1, True):
            if value is not None:
                cap['shoulderSpeedBinding'] = value
            if value is True:
                port.preflight(req)
                self.assertTrue(port.m4_preflight_evidence['verified'])
            else:
                with self.assertRaisesRegex(DeviceReadError, 'shoulder_speed_binding_unavailable'):
                    port.preflight(req)
        self.assertFalse(any(m == 'POST' for m, _, _ in self.requests))

    def test_later_compact_snapshot_keeps_20ms_bound_without_more_gets(self):
        port = self.port(allow_rolled_history=True)
        port.preflight(self.req)
        self.assertEqual([(m, p) for m, p, _ in self.requests], [
            ('GET', '/actions'), ('GET', '/status'), ('GET', '/action_outputs'), ('GET', '/collection_status')])
        evidence = port.m4_preflight_evidence
        self.assertTrue(evidence['verified'])
        full, compact = (evidence[k] for k in ('fullStatusReceipt', 'collectionStatusReceipt'))
        self.assertEqual(full['json']['shoulderAngle']['ageMs'], 26)
        self.assertEqual(compact['json']['shoulderAngle']['ageMs'], 20)
        self.assertEqual(compact['json']['shoulderAngle']['angleDeg'], 234.5)
        self.assertLessEqual(full['receivedMonotonic'], compact['requestStartedMonotonic'])
        self.assertEqual(full['hostClockId'], compact['hostClockId'])
        self.assertTrue(full['sha256'] and compact['sha256'])
        self.assertNotIn(http_fixture.TOKEN, str(evidence))

    def test_compact_missing_stale_flags_range_and_off_proof_refuse_submission(self):
        port = self.port(allow_rolled_history=True)
        original = copy.deepcopy(self.collection)
        mutations = [lambda x:x.pop('shoulderAngle'), lambda x:x.update(shoulderAngle=[])]
        mutations += [lambda x, k=k, v=v:x['shoulderAngle'].update({k:v}) for k, v in (
            ('ageMs',21), ('ageMs',-1), ('ageMs',True), ('ageMs',None),
            ('available',False), ('sensorConnected',False), ('sensorFresh',False),
            ('sensorReady',False), ('active',True), ('active',None),
            ('angleDeg',229.9), ('angleDeg',245.1), ('angleDeg',None))]
        mutations += [lambda x, k=k, v=v:x['outputProof'].update({k:v}) for k, v in (
            ('bootId','b'*32), ('sequenceAfter',1), ('stable',False))]
        mutations += [lambda x:x.update(state='IDLE'), lambda x:x['motors']['M1'].update(speed=1)]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                self.collection = copy.deepcopy(original)
                port.preflight(self.req)  # A failed second preflight must revoke this preparation.
                mutate(self.collection)
                self.requests.clear()
                with self.assertRaises(DeviceReadError):port.preflight(self.req)
                with self.assertRaisesRegex(DeviceReadError, 'matching_preflight_required'):port.submit(self.req)
                self.assertFalse(port.m4_preflight_evidence['verified'])
                self.assertEqual(len(self.requests), 4)
                self.assertTrue(all(m == 'GET' for m, _, _ in self.requests))

    def test_full_status_safety_configuration_and_nonrolled_age_checks_remain(self):
        with self.assertRaisesRegex(DeviceReadError, 'm4_state_unverified'):
            self.port().preflight(self.req)
        original = copy.deepcopy(self.state)
        mutations = [lambda x:x['sensor'].update(blocked=True), lambda x:x['teleop'].update(deadman=True),
                     lambda x:x['motors']['M1'].update(enabled=True), lambda x:x.update(state='IDLE')]
        mutations += [lambda x, k=k, v=v:x['shoulderAngle'].update({k:v}) for k, v in (
            ('ageMs',-1), ('ageMs',True), ('active',True), ('sensorFresh',False),
            ('sensorReady',False), ('available',False), ('angleDeg',229),
            ('softMaxDeg',233), ('softMinDeg',None))]
        for mutate in mutations:
            self.state = copy.deepcopy(original); mutate(self.state); self.requests.clear()
            with self.assertRaises(DeviceReadError):self.port(allow_rolled_history=True).preflight(self.req)
            self.assertEqual([p for _, p, _ in self.requests], ['/actions', '/status'])

    def test_not_sent_preserves_original_compact_rejection_receipt(self):
        self.state['shoulderAngle']['ageMs'] = 20
        self.collection['shoulderAngle']['ageMs'] = 21
        port = self.port(allow_rolled_history=True); core = self.make_executor(port)
        guard = Mock()
        result = core.confirm('first', confirmed_request=self.req, dispatch_guard=guard)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertFalse(result['dispatchAttempted']); guard.assert_not_called()
        evidence = result['m4PreflightEvidence']
        self.assertFalse(evidence['verified'])
        self.assertEqual(evidence['collectionStatusReceipt']['json']['shoulderAngle']['ageMs'], 21)
        self.assertEqual(core.journal.get('first')['result'], result)
        self.assertTrue(all(m == 'GET' for m, _, _ in self.requests))

    def test_final_guard_rejection_keeps_successful_preflight_without_post(self):
        port = self.port(allow_rolled_history=True); core = self.make_executor(port)
        guard = Mock(side_effect=ValueError('synthetic expired observation'))
        result = core.confirm('first', confirmed_request=self.req, dispatch_guard=guard)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertFalse(result['dispatchAttempted'])
        self.assertTrue(result['m4PreflightEvidence']['verified'])
        self.assertEqual(core.journal.get('first')['result'], result)
        self.assertTrue(all(m == 'GET' for m, _, _ in self.requests))

    def test_interrupted_recovery_preserves_only_the_original_matching_receipts(self):
        for automatic in (False, True):
            for matching in (False, True):
                with self.subTest(automatic=automatic, matching=matching):
                    port = self.port(allow_rolled_history=True)
                    name = f'recovery-{automatic}-{matching}.sqlite'
                    core = self.make_executor(port, name)
                    port.preflight(self.req)
                    evidence = copy.deepcopy(port.m4_preflight_evidence)
                    if not matching:
                        evidence['request']['commandId'] = 'different-command'
                    core.journal.save('first', 'dispatching', BoundedActionExecutor._result(
                        'first', 'outcome_unknown', 'dispatch_reserved', True,
                        outputBaseline=dict(verifiedOffSequence=0, dropped=0), m4PreflightEvidence=evidence))
                    if automatic:
                        limits = core.limits
                        core.close()
                        core = BoundedActionExecutor(Path(self.temp.name)/name, port, limits, clock=self.clock)
                        self.addCleanup(core.close)
                    else:
                        core.journal.recover_interrupted(digest(core.journal.records()))
                    result = core.journal.get('first')['result']
                    self.assertEqual(result['executionState'], 'outcome_unknown')
                    self.assertFalse(core.journal.readiness()['ready'])
                    if matching:
                        self.assertEqual(result['m4PreflightEvidence'], evidence)
                    else:
                        self.assertNotIn('m4PreflightEvidence', result)
        self.assertTrue(all(m == 'GET' for m, _, _ in self.requests))

    def test_known_terminal_retains_both_preflight_receipts(self):
        port = self.port(allow_rolled_history=True); core = self.make_executor(port)
        lookup = self.fake.lookup
        def reached(req):
            record = lookup(req)
            record.update(reason='target_reached', targetReached=True)
            return record
        self.fake.lookup = reached
        result = core.confirm('first', confirmed_request=self.req, dispatch_guard=lambda _:None)
        self.assertEqual(result['executionState'], 'known_terminal', result)
        self.assertTrue(result['m4PreflightEvidence']['verified'])
        self.assertEqual(core.journal.get('first')['result'], result)
        self.assertEqual(len([m for m, _, _ in self.requests if m == 'POST']), 1)

    def test_unknown_keeps_verified_receipts_without_automatic_resubmit(self):
        port = self.port(allow_rolled_history=True); core = self.make_executor(port)
        port.submit = Mock(side_effect=TimeoutError('synthetic lost acknowledgement'))
        port.cancel = Mock(side_effect=TimeoutError('synthetic lost cancellation'))
        result = core.confirm('first', confirmed_request=self.req, dispatch_guard=lambda _:None)
        self.assertEqual(result['executionState'], 'outcome_unknown')
        self.assertTrue(result['m4PreflightEvidence']['verified'])
        port.submit.assert_called_once(); port.cancel.assert_called_once()

    def test_old_request_receipts_are_not_attached_to_another_id(self):
        port = self.port(allow_rolled_history=True); port.preflight(self.req)
        self.req = dict(self.req, commandId='new-unsubmitted')
        core = self.make_executor(port)
        port.preflight = Mock(side_effect=DeviceReadError('synthetic early failure'))
        result = core.confirm(self.req['commandId'], confirmed_request=self.req, dispatch_guard=lambda _:None)
        self.assertEqual(result['executionState'], 'not_sent')
        self.assertNotIn('m4PreflightEvidence', result)


if __name__ == '__main__':unittest.main()

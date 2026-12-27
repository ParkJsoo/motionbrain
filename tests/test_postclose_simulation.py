"""같은 제어 원장으로 다섯 단계의 제출·중단을 확인한다. 실물 통신 없음."""
from copy import deepcopy
from pathlib import Path
import math
import tempfile
import unittest
from unittest.mock import Mock

from learning.action_execution import BoundedActionExecutor
from learning.postclose_cycle import Catalog, LABELS, STAGES, _jaw_binding
from learning.postclose_simulation import CycleSimulationPort, cycle_blockers, simulate_postclose
from learning.gazebo_action_port import standard_motor_coefficients
from learning.gazebo_transport import GazeboWorld
from learning.m4_round_trip import sensor_degrees, table_targets
from learning.dual_view_policy import ACTIONS, VisualControl, run_actions
from tests.test_dual_view_policy import command, pair
from tests.test_gazebo_action_port import SteppedWorld
from tests.test_action_execution import FakeClock, FakePort
from tests.test_postclose_cycle import PROFILES, episode, off, set_jaws, slipped_object


class CycleFixture(CycleSimulationPort):
    def __init__(self):
        coefficients = standard_motor_coefficients()
        coefficients[4] = math.radians(20.01) / (.5 * 191)
        super().__init__(SteppedWorld(), radians_per_pwm_second=coefficients, shoulder_zero_degrees=200)
        self.start, self.steps = episode()
        self.start.update(clockId=self.host_clock_id, bootId=self.boot, cursor=0)
        for i, window in enumerate([self.start, *self.steps]):
            for key in ('off', 'endOff'):
                if key in window:
                    window[key]['state']['outputProof'].update(
                        bootId=self.boot, sequenceBefore=6*i, sequenceAfter=6*i)
            for row in window['pairs']:
                row['lastUnsafeHold'] = 0
        self.index = 0
        self.change_active = False
        self.failure = None
        self.advance()

    def advance(self):
        self.window = self.steps[self.index-1] if self.index else self.start
        self.world.now = round(self.window['pairs'][-1]['decidedAt'] + .05, 6)

    def capability(self):
        return dict(recordCount=self.submit_count, recordCapacity=5)

    def off(self):
        snapshot = off(self.monotonic(), len(self.entries), self.shoulder_angle())
        snapshot['state']['outputProof']['bootId'] = self.boot
        return snapshot

    def lookup(self, req):
        if self.failure == self.index:
            raise TimeoutError()
        return super().lookup(req)

    def latest(self):
        row = self.window['pairs'][-1]
        if not self.active:
            return row
        cid = self.active['commandId']
        ack = self.records[cid]['startedAtMs']/1000
        if self.monotonic()-ack < .23:
            return row
        stamp = dict(sourceEarliest=ack+.2, sourceLatest=ack+.21, availableAt=ack+.22)
        side, near = f'side:{round(ack*100)+20}', f'cam:{round(ack*100)+20}'
        return dict(row, decidedAt=ack+.23, frameId=side, nearFrameId=near, extClock=stamp, nearClock=stamp,
                    activeCommandId='other' if self.change_active else cid, activeAcknowledgedAt=ack)

    def settle(self, stage, result):
        assert stage == STAGES[self.index]
        step = self.steps[self.index]
        for row in step['pairs']:
            row.update(previousCommandId=result['commandId'],
                       closeCommandId=result['commandId'] if stage == 'close' else None)
        assert self.active is None
        self.index += 1
        self.advance()
        return step


class SimulatedCycleTest(unittest.TestCase):
    def setUp(self):
        self.port = CycleFixture()
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.executor = BoundedActionExecutor(Path(directory.name)/'journal.db', self.port,
                                              Catalog(PROFILES), clock=self.port)
        self.addCleanup(self.executor.close)

    def cycle(self, profiles=PROFILES):
        return simulate_postclose(profiles, self.port.start, self.executor, self.port)

    def approach(self):
        port = self.port
        port.world.now = .05
        label = 'elbow/down'
        catalog = Catalog({label: dict(command=command(*ACTIONS[label]))})
        self.executor.limits = Catalog({**PROFILES, label: dict(command=command(*ACTIONS[label]))})
        records = []

        def latest():
            now = port.monotonic()
            index = round(now * 100)
            return dict(pair(label, now, index), previousPair=pair(label, now-.01, index-1))

        control = VisualControl(latest, .69, .69, clock=port.monotonic)
        reason = run_actions(control, catalog, self.executor, port.boot,
                             lambda: (port.shoulder_angle(), port.monotonic()), 1, records.append, sleep=port.sleep)
        self.assertEqual(reason, 'action_budget')
        self.assertEqual(port.submit_count, 1)
        cursor = len(port.entries)
        port.start['cursor'] = cursor
        for window in [port.start, *port.steps]:
            for key in ('off', 'endOff'):
                if key in window:
                    proof = window[key]['state']['outputProof']
                    proof['sequenceBefore'] += cursor
                    proof['sequenceAfter'] += cursor
        port.capability = lambda: dict(recordCount=port.submit_count, recordCapacity=6)
        port.advance()
        return records[0]

    def test_one_epoch_from_approach_to_retreat(self):
        approach = self.approach()
        result = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=approach)
        self.assertTrue(result['complete'], result['reason'])
        self.assertEqual(self.port.submit_count, 6)
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_approach_receipt_required_before_close(self):
        self.approach()
        self.assertEqual(self.cycle()['reason'], 'approach_receipt_required')
        self.assertEqual(self.port.submit_count, 1)

    def test_approach_error_cannot_be_replaced_with_a_fresh_close(self):
        approach = self.approach()
        approach['executionState'] = 'outcome_unknown'
        result = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=approach)
        self.assertEqual(result['reason'], 'approach_not_completed')
        self.assertEqual(self.port.submit_count, 1)

    def test_approach_count_alone_cannot_enable_close(self):
        approach = self.approach()
        for reason in ('approach_feedback_invalid', 'approach_feedback_missing'):
            if reason == 'approach_feedback_invalid':
                approach['motionFeedback'][1]['modelAction'] = 'hold'
            else:
                approach['motionFeedback'] = []
            result = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=approach)
            self.assertEqual(result['reason'], reason)
            self.assertEqual(self.port.submit_count, 1)

    def test_extra_prior_command_prevents_close(self):
        approach = self.approach()
        self.port.records['earlier'] = dict(state='cancelled')
        result = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=approach)
        self.assertEqual(result['reason'], 'unexpected_approach_history')
        self.assertEqual(self.port.submit_count, 1)

    def test_engine_clock_rejected_before_any_output(self):
        with self.assertRaisesRegex(ValueError, 'instantaneous_simulation_required'):
            CycleSimulationPort(Mock(spec=GazeboWorld), radians_per_pwm_second=standard_motor_coefficients())

    def test_close_lift_lower_open_retreat(self):
        out = self.cycle()
        self.assertTrue(out['complete'], (out['stage'], out['reason'], self.port.submit_count))
        self.assertFalse(out['controlEligible'])
        self.assertEqual([r['actionLabel'] for r in out['actions']], list(LABELS))
        self.assertEqual(self.port.submit_count, 5)
        self.assertFalse(self.port.cancel_count)
        self.assertEqual(len(out['verdict']['checks']), 5)

    def test_projected_table_round_trip_with_synthetic_hold_and_ideal_stops(self):
        # 현재 정지각 하나를 닫기 직전이라고 가정한다. 물체 이동·투표와 즉시 정지는 합성이다.
        initial = round(sensor_degrees(2771), 2)
        up, table = table_targets(2771)
        profiles = deepcopy(PROFILES)
        profiles['shoulder/up']['command'].update(targetDegrees=up, percent=100, durationMs=1150)
        profiles['shoulder/down']['command'].update(targetDegrees=table, percent=75, durationMs=650)
        profiles['gripper/open']['command'].update(pwm=80, durationMs=550)
        profiles['gripper/close']['command'].update(pwm=-80, durationMs=550)
        self.executor.limits = catalog = Catalog(profiles)
        port = self.port
        port.shoulder_zero = initial
        port.coefficients[4] = math.radians(4) / (.5 * 191)
        self.assertNotEqual(catalog.eligible_at(initial), catalog.eligible_at(table))
        for window, angle in zip([port.start, *port.steps], (initial, initial, up, table, table, up)):
            for key in ('off', 'endOff'):
                if key in window:
                    window[key]['state']['shoulderAngle']['angleDeg'] = angle
            for row in window['pairs']:
                obj = row['external']['object']
                y = 643 - (830 - obj['bottom'])
                obj.update(bbox=[762, y, 57, 184], center=[790.5, y+92], bottom=y+184)
                row.update(referenceHeight=184, eligibleActions=catalog.eligible_at(angle))
                row['jawBinding'] = _jaw_binding(row)
        result = self.cycle(profiles)
        self.assertTrue(result['complete'], result['reason'])
        self.assertFalse(result['controlEligible'])
        self.assertEqual(port.submit_count, 5)

    def test_virtual_shoulder_uses_the_same_integer_limit_as_the_guard(self):
        profiles = deepcopy(PROFILES)
        for label in ('shoulder/up', 'shoulder/down'):
            profiles[label]['command']['percent'] = 76
        self.executor.limits = Catalog(profiles)
        self.assertTrue(self.cycle(profiles)['complete'])
        self.assertEqual([e['pwm'] for e in self.port.entries if e['motor'] == 4 and e['pwm']],
                         [193, -193, 193])

    def test_no_close_with_missing_return(self):
        result = self.cycle({k:v for k,v in PROFILES.items() if k != 'shoulder/down'})
        self.assertIn('lower_profile_missing', result['blockers'])
        self.assertFalse(self.port.submit_count)

    def test_failed_lift_query_cancels_once_and_never_opens(self):
        self.port.failure = 1
        result = self.cycle()
        self.assertFalse(result['complete'])
        self.assertEqual(self.port.submit_count, 2)
        self.assertEqual(self.port.cancel_count, 1)

    def test_wrong_active_context_cancels_close(self):
        self.port.change_active = True
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 1)
        self.assertEqual(self.port.cancel_count, 1)

    def test_no_release_if_lower_did_not_return_object_to_table(self):
        for row in self.port.steps[2]['pairs']:
            row['external'] = deepcopy(self.port.steps[1]['pairs'][0]['external'])
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 3)

    def test_one_sided_close_does_not_submit_lift(self):
        set_jaws(self.port.steps[0]['pairs'][1], 60, (8, 5))
        result = self.cycle()
        self.assertEqual((result['reason'], self.port.submit_count), ('one_sided_close', 1))
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_no_release_if_object_slips_during_lowering(self):
        moved = slipped_object()
        self.port.steps[2]['pairs'][3].update(near=moved, nearSha256=moved['imageSha256'])
        result = self.cycle()
        self.assertEqual(result['reason'], 'object_slipped')
        self.assertEqual(self.port.submit_count, 3)
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_missing_lift_vote_stops_after_close(self):
        self.port.steps[0]['pairs'][-1]['proposal'] = 'advance'
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 1)

    def test_exhausted_elbow_firmware_and_incompatible_table_pose(self):
        profiles = deepcopy(PROFILES)
        profiles['shoulder/up']['command']['targetDegrees'] = 217
        profiles['shoulder/down']['command']['targetDegrees'] = 213
        capability = dict(recordCapacity=1, recordCount=1, profile='m3_approach_v1')
        self.assertEqual(cycle_blockers(profiles, off(1., 5, 218.4)['state'], capability),
                         ['lift_pose_unsupported', 'lower_target_not_at_table_pose',
                          'insufficient_action_capacity', 'elbow_only_firmware'])

    def test_capacity_changed_before_dispatch(self):
        self.port.capability = Mock(side_effect=[dict(recordCapacity=5, recordCount=i) for i in (0, 1)])
        self.assertFalse(self.cycle()['complete'])
        self.assertFalse(self.port.submit_count)

    def test_no_close_with_missing_executor_return_limit(self):
        self.executor.limits = Catalog({k:v for k,v in PROFILES.items() if k != 'shoulder/down'})
        self.assertFalse(self.cycle()['complete'])
        self.assertFalse(self.port.submit_count)

    def test_no_close_without_safe_admission(self):
        del self.port.start['pairs'][-1]['lastUnsafeHold']
        self.assertFalse(self.cycle()['complete'])
        self.assertFalse(self.port.submit_count)

    def test_stale_active_decision_cancels(self):
        original = self.port.latest

        def stale():
            row = original()
            return dict(row, decidedAt=1.) if row.get('activeCommandId') else row

        self.port.latest = stale
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual((self.port.submit_count, self.port.cancel_count), (1, 1))

    def test_virtual_pose_must_return_even_when_observer_reports_target(self):
        self.port.start['off']['state']['shoulderAngle']['angleDeg'] = 199.625
        settle = self.port.settle

        def shifted(stage, result):
            window = settle(stage, result)
            if stage == 'lower':
                self.port.shoulder_zero += .375
            return window

        self.port.settle = shifted
        self.assertEqual(self.cycle()['reason'], 'table_pose_lost')
        self.assertEqual(self.port.submit_count, 3)

    def test_release_rechecks_table_pose(self):
        original = self.port.off

        def shifted():
            if self.port.index == 3:
                self.port.shoulder_zero -= 10
            return original()

        self.port.off = shifted
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 3)

    def test_future_retreat_evidence_cannot_complete_cycle(self):
        self.port.steps[-1]['endOff']['at'] += 10
        self.assertEqual(self.cycle()['reason'], 'future_stop_observation')
        self.assertEqual(self.port.submit_count, 5)

    def test_changed_output_cursor_after_lift_stops_before_lower(self):
        self.port.steps[1]['endOff']['state']['outputProof']['sequenceAfter'] += 1
        result = self.cycle()
        self.assertFalse(result['complete'])
        self.assertEqual((result['stage'], result['reason']), ('lift', 'DeviceReadError'))
        self.assertEqual((len(result['history']), len(result['actions'])), (1, 2))
        self.assertEqual(self.port.submit_count, 2)
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_changed_boot_at_final_off_prevents_completion(self):
        self.port.steps[-1]['endOff']['state']['outputProof']['bootId'] = 'other'
        result = self.cycle()
        self.assertFalse(result['complete'])
        self.assertEqual((result['stage'], result['reason']), ('retreat', 'DeviceReadError'))
        self.assertEqual((len(result['history']), self.port.submit_count), (4, 5))

    def test_stale_vote_blocks_close(self):
        self.port.sleep(1)
        self.assertFalse(self.cycle()['complete'])
        self.assertFalse(self.port.submit_count)

    def delay_near_capture_delivery(self, seconds):
        for row in self.port.start['pairs']:
            row['nearClock']['sourceEarliest'] -= seconds
            row['nearClock']['sourceLatest'] -= seconds

    def test_fresh_votes_without_dispatch_reserve_block_close(self):
        # Latest pair is 291 ms old. Both votes are valid, but only 399 ms remain.
        self.delay_near_capture_delivery(.181)
        result = self.cycle()
        self.assertFalse(result['complete'])
        self.assertEqual(self.port.submit_count, 0)
        self.assertEqual(result['actions'][0]['reason'], 'DispatchObservationExpired')

    def test_dispatch_reserve_uses_latest_pair_only(self):
        self.delay_near_capture_delivery(.179)
        result = self.cycle()
        self.assertTrue(result['complete'], result['reason'])
        self.assertAlmostEqual(result['actions'][0]['dispatchVisualRemainingMs'], 401.)
        self.assertTrue(all(a['dispatchVisualRemainingMs'] >= 400 for a in result['actions']))

    def test_slow_pose_read_after_lift_prevents_lower_submission(self):
        original = self.port.off

        def slow_off():
            if self.port.index == 2:
                self.port.sleep(.2)
            return original()

        self.port.off = slow_off
        result = self.cycle()
        self.assertFalse(result['complete'])
        self.assertEqual((result['stage'], self.port.submit_count), ('lower', 2))
        self.assertEqual(result['actions'][-1]['executionState'], 'not_sent')
        self.assertEqual(result['actions'][-1]['reason'], 'DispatchObservationExpired')
        self.assertEqual(self.port.cancel_count, 0)

    def test_replaying_a_complete_cycle_does_not_resubmit_close(self):
        self.assertTrue(self.cycle()['complete'])
        self.port.index = 0
        self.port.advance()
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 5)

    def test_non_simulation_port_rejected_before_confirmation(self):
        self.executor.port = FakePort(FakeClock())
        with self.assertRaisesRegex(ValueError, 'simulation_port_required'):
            self.cycle()
        self.assertFalse(self.port.submit_count)

"""같은 제어 원장으로 다섯 단계의 제출·중단을 확인한다. 실물 통신 없음."""
from copy import deepcopy
from pathlib import Path
import math
import tempfile
import unittest
from unittest.mock import Mock

from learning.action_execution import BoundedActionExecutor, V2_PREFIX, V2_PWM_CLOSE_PREFIX
from learning.postclose_cycle import AGE, Catalog, LABELS, STAGES, _jaw_binding, replay_postclose
from learning.postclose_simulation import CycleSimulationPort, cycle_blockers, simulate_postclose
from learning.gazebo_action_port import standard_motor_coefficients
from learning.gazebo_transport import GazeboWorld
from learning.m4_round_trip import sensor_degrees, table_targets
from learning.dual_view_policy import ACTIONS, VisualControl, run_actions
from tests.test_dual_view_policy import command
from tests.test_gazebo_action_port import SteppedWorld
from tests.test_action_execution import FakeClock, FakePort
from tests.test_postclose_cycle import PROFILES, episode, off, set_jaws, slipped_object


class CycleFixture(CycleSimulationPort):
    def __init__(self, *, offset=0):
        coefficients = standard_motor_coefficients()
        coefficients[4] = math.radians(20.01) / (.5 * 191)
        super().__init__(SteppedWorld(), radians_per_pwm_second=coefficients, shoulder_zero_degrees=200,
                         virtual_table=True)
        self.start, self.steps = episode(simulation=True, offset=offset)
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
        if stage == 'lower':
            last = step['pairs'][-1]
            step['virtualSupport'] = dict(bootId=self.boot, commandId=result['commandId'], cursor=len(self.entries),
                                          at=step['endOff']['at'], frames=[last['frameId'], last['nearFrameId']],
                                          supported=True)
        assert self.active is None
        self.index += 1
        self.advance()
        return step


class SimulatedCycleTest(unittest.TestCase):
    def setUp(self):
        self.new_cycle()

    def new_cycle(self):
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
        profile = dict(command=dict(command(*ACTIONS[label]), durationMs=300))
        catalog = Catalog({label: profile})
        self.executor.limits = Catalog({**PROFILES, label: profile})
        records = []
        frames = {}
        initial = deepcopy(port.start['pairs'][0])
        set_jaws(initial, 116, top=80, depth=65)

        def frame(index):
            stamp = index/100
            clock = dict(sourceEarliest=stamp, sourceLatest=stamp, availableAt=stamp)
            row = dict(initial, action=label, policyAction=label, modelAction=label, eligibleActions=[label],
                       frameId=f'side:{index}', nearFrameId=f'cam:{index}', extClock=clock, nearClock=clock.copy(),
                       decidedAt=stamp, candidateVerifiedOffAt=.05, stage='approach')
            if port.active:
                cid = port.active['commandId']
                row.update(activeCommandId=cid, activeAcknowledgedAt=port.records[cid]['startedAtMs']/1000)
            row['jawBinding'] = _jaw_binding(row)
            frames.setdefault(row['frameId'], row)
            return row

        def latest():
            now = port.monotonic()
            index = round(now * 100)
            return dict(frame(index), previousPair=frame(index-1))

        control = VisualControl(latest, .69, .69, clock=port.monotonic)
        reason = run_actions(control, catalog, self.executor, port.boot,
                             lambda: (port.shoulder_angle(), port.monotonic()), 1, records.append, sleep=port.sleep)
        self.assertEqual(reason, 'action_budget')
        self.assertEqual(port.submit_count, 1)
        cursor = len(port.entries)
        port.start['cursor'] = cursor
        records[0]['startPairs'] = [frames[key] for key, _ in records[0]['admissionPairs']]
        for row in port.start['pairs']:
            row['previousCommandId'] = records[0]['commandId']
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
        self.assertTrue(result['approachBound'] and result['sameEpisodeSimulationComplete'])
        candidate = result['verdict']['checks'][0]['preLift']
        self.assertEqual(candidate['state'], 'lift_candidate')
        self.assertFalse(candidate['controlEligible'])
        self.assertTrue(result['visualReturnObserved'] and result['virtualSupportAssumed'])
        self.assertFalse(result['loadTransferVerified'] or result['controlEligible'])
        self.assertEqual(self.port.submit_count, 6)
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_no_close_on_spliced_approach_or_missing_progress_in_either_view(self):
        approach = self.approach()
        for case, reason in (('admission', 'approach_pair_mismatch'), ('changed_parent', 'approach_pair_mismatch'),
                             ('repeated', 'approach_feedback_disconnected'), ('session', 'approach_feedback_disconnected'),
                             ('near', 'no_approach_progress'), ('side', 'no_approach_progress'),
                             ('regressed', 'no_approach_progress'), ('unsteady', 'approach_scene_unstable'),
                             ('hold', 'approach_admission_unverified')):
            with self.subTest(case=case):
                current, start = deepcopy((approach, self.port.start))
                if case == 'admission':
                    current['admissionPairs'][0][1] = 'cam:8'
                elif case == 'changed_parent':
                    start['pairs'][0]['previousCommandId'] = 'other'
                elif case in ('repeated', 'session'):
                    current['motionFeedback'][1]['frames'][1] = 'cam:7' if case == 'repeated' else 'new:12'
                elif case == 'hold':
                    current['startPairs'][-1]['lastUnsafeHold'] = .07
                elif case == 'unsteady':
                    set_jaws(start['pairs'][0], 116, top=82, depth=74)
                else:
                    for row in current['startPairs']:
                        set_jaws(row, 116, top=85 if case == 'near' else 80,
                                 depth={'near': 65, 'side': 74, 'regressed': 80}[case])
                result = simulate_postclose(PROFILES, start, self.executor, self.port, approach=current)
                self.assertEqual(result['reason'], reason)
                self.assertFalse(result['sameEpisodeSimulationComplete'])
                self.assertEqual(self.port.submit_count, 1)

    def test_approach_cannot_end_with_off_center_or_variable_clearance(self):
        approach = self.approach()
        for case, reason in (('offset', 'preclose_alignment_unverified'), ('margin', 'preclose_alignment_unverified'),
                             ('overlap', 'approach_scene_unstable'), ('contours', 'approach_scene_unstable')):
            with self.subTest(case=case):
                current, start = deepcopy((approach, self.port.start))
                if case in ('offset', 'margin'):
                    gap, dx = (100, 17) if case == 'offset' else (76, 0)
                    for row in current['startPairs']:
                        set_jaws(row, gap, top=80, depth=65, dx=dx)
                    for row in start['pairs']:
                        set_jaws(row, gap, top=85, depth=74, dx=dx)
                else:
                    row = start['pairs'][0]
                    if case == 'overlap':
                        row['jawEvidence']['sideOverlapDepthPx'] = [50]*3
                    else:
                        set_jaws(row, 116, (5, 5), top=85, depth=74)
                    row['jawBinding'] = _jaw_binding(row)
                report = simulate_postclose(PROFILES, start, self.executor, self.port, approach=current)
                self.assertEqual((report['reason'], self.port.submit_count), (reason, 1))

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

    def test_approach_expiry_or_visual_veto_prevents_close(self):
        approach = self.approach()
        for change in (dict(observationExpiredAt=.2), dict(failedReadStage='action_lookup'),
                       dict(recoveredAfterReadError=True), dict(cancelConfirmed=True),
                       dict(motionDecision='cancel'), dict(visualDeadline=.1)):
            with self.subTest(change=change):
                current = deepcopy(approach)
                target = current['motionFeedback'][-1] if change.keys() & {'motionDecision', 'visualDeadline'} else current
                target.update(change)
                report = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=current)
                self.assertFalse(report['complete'])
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
        self.assertFalse(out['sameEpisodeSimulationComplete'] or out['approachBound'])
        self.assertEqual([r['actionLabel'] for r in out['actions']], list(LABELS))
        self.assertEqual(self.port.submit_count, 5)
        self.assertFalse(self.port.cancel_count)
        self.assertEqual(len(out['verdict']['checks']), 5)

    def test_virtual_table_must_be_explicit_before_close(self):
        self.port.virtual_table = False
        self.assertEqual(self.cycle()['reason'], 'virtual_table_unavailable')
        self.assertEqual(self.port.submit_count, 0)

    def test_table_return_alone_does_not_authorize_open(self):
        settle = self.port.settle

        def no_support(stage, result):
            step = settle(stage, result)
            step.pop('virtualSupport', None)
            return step

        self.port.settle = no_support
        report = self.cycle()
        self.assertTrue(report['visualReturnObserved'])
        self.assertFalse(report['virtualSupportAssumed'] or report['loadTransferVerified'])
        self.assertEqual((report['reason'], self.port.submit_count), ('virtual_support_unconfirmed', 3))
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_virtual_support_must_match_final_lower_observation(self):
        settle = self.port.settle

        def other_frame(stage, result):
            step = settle(stage, result)
            if stage == 'lower':
                step['virtualSupport']['frames'][1] = step['pairs'][-2]['nearFrameId']
            return step

        self.port.settle = other_frame
        report = self.cycle()
        self.assertEqual((report['reason'], self.port.submit_count), ('virtual_support_unconfirmed', 3))

    def test_drift_during_lower_stops_before_open(self):
        self.port.steps[2]['off']['state']['shoulderAngle']['angleDeg'] += .2
        report = self.cycle()
        self.assertEqual((report['reason'], self.port.submit_count), ('post_stop_drift', 3))

    def test_insufficient_wait_after_close_prevents_lift(self):
        self.port.steps[0]['pairs'][0]['nearClock']['sourceEarliest'] -= .16
        report = self.cycle()
        self.assertEqual((report['reason'], self.port.submit_count), ('settling_interval_missing', 1))

    def test_insufficient_wait_after_lift_prevents_lower(self):
        self.port.steps[1]['pairs'][0]['extClock']['sourceEarliest'] -= .16
        report = self.cycle()
        self.assertEqual((report['reason'], self.port.submit_count), ('settling_interval_missing', 2))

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

    def test_motion_veto_overrides_unchanged_action_through_retreat(self):
        for index, change in enumerate((dict(motionDecision='cancel'), dict(unsafeMotionCommandId='prior'),
                                        dict(supervisedMotor=4), dict(motionDecision='planned_stop'),
                                        dict(observationExpiredAt=1.))):
            with self.subTest(stage=STAGES[index], change=change):
                if index:
                    self.new_cycle()
                latest = self.port.latest

                def veto():
                    row = latest()
                    if self.port.index == index and row.get('activeCommandId'):
                        return dict(row, **change)
                    return row

                self.port.latest = veto
                result = self.cycle()
                self.assertFalse(result['complete'])
                self.assertEqual((self.port.submit_count, self.port.cancel_count), (index+1, 1))
                self.assertEqual(result['actions'][-1]['motionFeedback'][-1]['decision'], 'cancel')
                self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

    def test_first_admission_veto_cannot_be_overwritten_by_second_vote(self):
        self.port.start['pairs'][0]['motionDecision'] = 'cancel'
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 0)

    def test_an_earlier_cancel_cannot_be_sliced_off_the_preclose_window(self):
        rows = self.port.start['pairs']
        rows.insert(0, dict(rows[0], motionDecision='cancel'))
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 0)

    def test_stationary_unsafe_hold_including_final_window_blocks_completion(self):
        for i in (0, 4):
            start, steps = episode(simulation=True)
            row = steps[i]['pairs'][-1]
            row['lastUnsafeHold'] = row['decidedAt']-.08
            out = replay_postclose(PROFILES, start, steps[:i+1])
            self.assertEqual((out['action'], out['reason']), ('hold', 'unsafe_motion_before_off'))
            self.assertFalse(out['complete'])
        row = self.port.steps[-1]['pairs'][-1]
        row['lastUnsafeHold'] = row['decidedAt']-.08
        self.assertFalse(self.cycle()['complete'])

    def test_unowned_planned_pulse_stop_cannot_admit_the_next_stage(self):
        for i, cid in ((0, V2_PWM_CLOSE_PREFIX+'a'*24), (3, V2_PREFIX+'a'*32)):
            with self.subTest(stage=STAGES[i]):
                profiles = deepcopy(PROFILES)
                start, steps = episode(simulation=True)
                result = steps[i]['result']
                action = result['action']
                profiles[LABELS[i]]['command']['durationMs'] = 1000
                result['commandId'] = result['motionFeedback'][0]['activeCommandId'] = cid
                action['request'].update(commandId=cid, durationMs=1000)
                action['record'].update(commandId=cid, durationMs=1000, reason='planned_stop')
                action['outputSequenceBounds']['evidenceRef'] = 'host-journal:'+cid
                for row in steps[i]['pairs']:
                    row.update(previousCommandId=cid, closeCommandId=cid if i == 0 else None)
                out = replay_postclose(profiles, start, steps[:i+1])
                self.assertEqual((out['action'], out['reason']), ('hold', 'action_not_completed'))

    def test_terminal_reply_at_visual_deadline_cannot_start_lift(self):
        lookup = self.port.lookup

        def delayed(req):
            record = lookup(req)
            if record['state'] == 'completed':
                self.port.world.now = record['startedAtMs']/1000 + .2 + AGE
            return record

        self.port.lookup = delayed
        report = self.cycle()
        self.assertFalse(report['complete'])
        self.assertEqual((self.port.submit_count, self.port.index), (1, 0))
        receipt = report['actions'][0]
        self.assertEqual(receipt['observationExpiredAt'], receipt['motionFeedback'][-1]['visualDeadline'])

    def test_replay_rejects_unsafe_receipts_even_when_output_is_complete(self):
        start, steps = episode(simulation=True)
        result = steps[1]['result']
        poll = result['motionFeedback'][0]
        end = result['action']['outputOffHostBounds']['latest']
        poll.update(motionDecision='continue')
        self.assertEqual(replay_postclose(PROFILES, start, steps[:2])['action'], LABELS[2])
        for target, changes in (
            (result, (dict(observationExpiredAt=end), dict(recoveredAfterReadError=True),
                      dict(failedReadStage='action_lookup'))),
            (poll, (dict(motionDecision='cancel'), dict(modelDecision='planned_stop'),
                    dict(supervisedMotor=4), dict(unsafeMotionCommandId='old'), dict(visualDeadline=end),
                    dict(visualDeadline=float('nan')))),
        ):
            for change in changes:
                with self.subTest(change=change):
                    original = target.copy()
                    target.update(change)
                    self.assertEqual(replay_postclose(PROFILES, start, steps[:2])['action'], 'hold')
                    target.clear()
                    target.update(original)

    def test_repeated_running_pair_cannot_extend_its_deadline_or_revert_to_admission(self):
        start, steps = episode(simulation=True)
        trace = steps[0]['result']['motionFeedback']
        trace.append(dict(trace[0], at=trace[0]['at']+.05))
        self.assertEqual(replay_postclose(PROFILES, start, steps[:1])['action'], LABELS[1])
        for change in (dict(visualDeadline=trace[0]['visualDeadline']+.01), dict(postAckPair=False)):
            trace[-1] = dict(trace[0], at=trace[0]['at']+.05, **change)
            self.assertEqual(replay_postclose(PROFILES, start, steps[:1])['reason'], 'motion_feedback_unverified')
        trace[-1] = trace[0].copy()
        del trace[-1]['visualDeadline']
        self.assertEqual(replay_postclose(PROFILES, start, steps[:1])['reason'], 'motion_feedback_unverified')

    def test_no_release_if_lower_did_not_return_object_to_table(self):
        for row in self.port.steps[2]['pairs']:
            row['external'] = deepcopy(self.port.steps[1]['pairs'][0]['external'])
        self.assertFalse(self.cycle()['complete'])
        self.assertEqual(self.port.submit_count, 3)

    def test_slip_between_close_frames_blocks_lift_even_when_last_frame_matches(self):
        set_jaws(self.port.steps[0]['pairs'][0], 60, top=40)
        result = self.cycle()
        self.assertEqual((result['reason'], self.port.submit_count), ('object_slipped', 1))
        self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))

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

    def test_output_after_last_stop_invalidates_complete_episode(self):
        approach = self.approach()
        settle = self.port.settle

        def extra_write(stage, result):
            window = settle(stage, result)
            if stage == 'retreat':
                self.port._write(dict(result['action']['request'], motor=1), 100, 0, 'driver_write')
            return window

        self.port.settle = extra_write
        report = simulate_postclose(PROFILES, self.port.start, self.executor, self.port, approach=approach)
        self.assertEqual((report['stage'], report['reason']), ('retreat', 'unexpected_simulation_output'))
        self.assertFalse(report['complete'] or report['sameEpisodeSimulationComplete'])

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
            row['jawBinding'] = _jaw_binding(row)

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

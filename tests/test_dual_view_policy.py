import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

from PIL import Image

from learning.action_execution import BoundedActionExecutor
from learning.dual_view_policy import (ACTIONS, Catalog, DualViewPolicy, GripperDispatchGate, _VisualStep,
                                       PoseRejected, VisualControl, run_actions,
                                       thumbnail, transition_output, usable)
from tests.test_action_execution import FakeClock, FakePort, LookupWorkerFixture
from unittest.mock import Mock


def command(motor, sign):
    shoulder = motor == 4
    return dict(kind='shoulder' if shoulder else 'pulse', motor=motor, durationMs=500,
                pwm=0 if shoulder else 30*sign, percent=75 if shoulder else 0,
                targetDegrees=210 + 10*sign if shoulder else 0)


def pair(label, stamp, index):
    clock = dict(sourceEarliest=stamp, sourceLatest=stamp, availableAt=stamp)
    return dict(action=label, lastDissent={}, extClock=clock, nearClock=clock,
                frameId=f'side-{index}', nearFrameId=f'near-{index}')


def running_pair(port, ack, label, stamp, index):
    return dict(pair(label, stamp, index), activeCommandId=port.posts[-1]['commandId'], activeAcknowledgedAt=ack,
                lastUnsafeHold=0., modelAction=label, decidedAt=stamp)


class VisualPort(FakePort):
    def cancel(self, request):
        return dict(super().cancel(request), cancelApplied=True)


class DualViewTest(unittest.TestCase):
    def test_successive_running_votes_keep_v1_tracking_summary_and_v2_full_geometry(self):
        from learning.dual_view_capture import _previous_vote
        label = 'wrist/down'
        for v2 in (False, True):
            for altered in (False, True):
                with self.subTest(v2=v2, altered=altered):
                    start = pair(label, 99.95, 1)
                    now = 100.2
                    sample = dict(pair(label, 100.1, 2), activeCommandId='cmd', activeAcknowledgedAt=100.,
                                  closeCommandId=None, motionDecision='continue', modelAction=label,
                                  lastUnsafeHold=0., decidedAt=100.11,
                                  features=dict(sideTracking='paired_markers', nx=1.5, sy=-75.))
                    control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
                    poll = control.feedback(label, 99., admitted_pair=start, sequence_v2=v2, active_context=True)
                    self.assertEqual(poll(dict(commandId='cmd'), 100.), 'continue')
                    before = _previous_vote(sample, measure_m3=False, session=None, response=True,
                                            sequence_v2=v2, candidates=True, agreement=False)
                    if altered:
                        before['features'] = dict(before['features'], sideTracking='single_marker_wrist_contour')
                    sample.update(pair(label, 100.3, 3), decidedAt=100.32, previousPair=before)
                    now = 100.4
                    self.assertEqual(poll(dict(commandId='cmd'), 100.), 'cancel' if altered else 'continue')

    def test_explicit_v1_veto_cannot_be_reclassified_as_an_intentional_stop(self):
        from learning.dual_view_capture import effective_vote
        from learning.dual_view_policy import intentional_stop
        for label, after, reason, valid in (
                ('wrist/down', 'hold', 'learned_step_observed', {}),
                ('gripper/close', 'hold', 'close_stop_held_geometry_observed', dict(motionDecision='stop')),
                ('wrist/down', 'elbow/down', 'predicted_close_coordinate_gain', {})):
            for command in (valid, dict(motionDecision='cancel'), dict(modelDecision='cancel')):
                with self.subTest(label=label, after=after, command=command):
                    start = pair(label, 99.95, 1)
                    frame = dict(pair(after, 100.1, 2), activeCommandId='cmd', activeAcknowledgedAt=100.,
                                 reason=reason, decidedAt=100.11, **command)
                    effective_vote(frame, {}, .69, .69, stops={})
                    control = VisualControl(lambda: frame, .69, .69, clock=lambda: 100.2)
                    trace = []
                    poll = control.feedback(label, 99., trace, admitted_pair=start, active_context=True)
                    self.assertEqual(poll(dict(commandId='cmd'), 100.), 'cancel')
                    result = dict(commandId='cmd', action=dict(startHostBounds=dict(latest=100.)))
                    self.assertEqual(intentional_stop(result, label, trace[-1], active_context=True), command is valid)

    def test_response_feedback_needs_bound_agreeing_votes_and_fresh_images(self):
        label = 'wrist/down'
        for v2 in (False, True):
            for change in (dict(activeCommandId='other'), dict(activeAcknowledgedAt=99.99),
                           dict(modelAction='hold'), dict(motionDecision='cancel'),
                           dict(unsafeMotionCommandId='cmd'), dict(lastUnsafeHold=100.01),
                           dict(decidedAt=100.5), dict(decidedAt=100.09),
                           dict(frameId='side-1'), dict(nearFrameId='near-0')):
                with self.subTest(v2=v2, change=change):
                    start = dict(pair(label, 99.95, 1), previousPair=pair(label, 99.9, 0),
                                 activeCommandId=None, lastUnsafeHold=0.)
                    sample = dict(pair(label, 100.1, 2), activeCommandId='cmd', activeAcknowledgedAt=100.,
                                  motionDecision='continue', modelAction=label, lastUnsafeHold=0., decidedAt=100.11)
                    sample.update(change)
                    control = VisualControl(lambda: sample, .69, .69, clock=lambda: 100.2)
                    trace = []
                    poll = control.feedback(label, 99., trace, admitted_pair=start, sequence_v2=v2, active_context=True)
                    self.assertEqual(poll(dict(commandId='cmd'), 100.), 'cancel')
                    self.assertEqual(trace[-1]['visualDeadline'], 99.95+.69)

    def test_response_feedback_repeated_poll_cannot_renew_with_reused_frames(self):
        label = 'wrist/down'
        for v2 in (False, True):
            for case in ('fresh', 'rewritten', 'one_side', 'old_pair', 'stale', 'overlap'):
                with self.subTest(v2=v2, case=case):
                    start = dict(pair(label, 99.95, 1), activeCommandId=None, lastUnsafeHold=0.)
                    now, sample, trace = 100., start, []
                    control = VisualControl(lambda: sample, .69, .69, clock=lambda: now)
                    poll = control.feedback(label, 99., trace, admitted_pair=start, sequence_v2=v2, active_context=True)
                    def read():
                        return poll(dict(commandId='cmd'), 100.)
                    def active(t, index):
                        return dict(pair(label, t, index), activeCommandId='cmd', activeAcknowledgedAt=100.,
                                    motionDecision='continue', modelAction=label, lastUnsafeHold=0., decidedAt=t+.01)
                    self.assertEqual(read(), 'continue')
                    sample, now = active(100.1, 2), 100.12
                    self.assertEqual(read(), 'continue')
                    now = 100.19
                    self.assertEqual(read(), 'continue')
                    self.assertEqual(trace[-1]['visualDeadline'], 100.1+.69)
                    sample, now = active(100.2, 3), 100.24
                    self.assertEqual(read(), 'continue')
                    sample, now = dict(fresh=active(100.3, 4), rewritten=active(100.3, 3),
                        one_side=dict(active(100.3, 4), nearFrameId='near-3'), old_pair=active(100.3, 2),
                        stale=start, overlap=active(100.2, 4))[case], 100.34
                    self.assertEqual(read(), 'continue' if case == 'fresh' else 'cancel')
                    self.assertEqual(trace[-1]['visualDeadline'], (100.3 if case == 'fresh' else 100.2)+.69)
                    if case == 'fresh':
                        now = trace[-1]['visualDeadline']
                        self.assertEqual(read(), 'cancel')

    def test_no_transition_or_close_receipt_without_timely_ack_feedback(self):
        for label, late in (('wrist/down', False), ('gripper/close', False),
                            ('wrist/down', True), ('gripper/close', True)):
            with self.subTest(label=label, late=late), tempfile.TemporaryDirectory() as tmp:
                clock, log, ack = FakeClock(), [], []
                port = VisualPort(clock)
                catalog = Catalog({label: dict(command=command(*ACTIONS[label]))})
                def active(req, vote, at):
                    if req and late:
                        ack.append(at)
                        clock.sleep(.51)
                def latest():
                    stamp = clock.monotonic()
                    if ack:
                        return running_pair(port, ack[0], label, ack[0]+.51, 3)
                    return dict(pair(label, stamp, 2), previousPair=pair(label, stamp-.01, 1),
                                activeCommandId=None, lastUnsafeHold=0.)
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                try:
                    reason = run_actions(VisualControl(latest, .69, .69, clock=clock.monotonic), catalog, core,
                                         'a'*32, lambda: (210, clock.monotonic()), 2, log.append,
                                         sleep=clock.sleep, on_active=active)
                finally:
                    core.close()
                self.assertEqual(len(port.posts), 1)
                self.assertEqual(log[0]['observedRunningPairs'], int(late))
                self.assertTrue(log[0]['visualTerminationUnverified'])
                self.assertEqual(log[0]['executionState'], 'known_terminal')
                self.assertEqual(reason, 'visual_termination_unverified')
                self.assertIs(log[0].get('closeTransitionBlocked', False), label == 'gripper/close')

    def test_late_pose_requires_new_images_under_one_off_deadline(self):
        for case in ('fresh', 'dissent', 'early_hold', 'timeout', 'transport'):
            with self.subTest(case=case):
                clock = FakeClock()
                start = clock.monotonic()
                gate = GripperDispatchGate(threading.Event(), threading.Event(), refreshing=threading.Event())
                label = 'elbow/down'
                def latest():
                    n = int((clock.monotonic()-start)*5)
                    if n < 2:
                        return pair('hold',start-.1,0)
                    def frame(i):
                        return dict(pair(label,start+i*.2-.163,i),candidateVerifiedOffAt=start)
                    row = dict(frame(n),previousPair=frame(n-1))
                    if case == 'dissent' and n >= 3:
                        row['lastDissent'][label] = start+.41
                    if case == 'early_hold':
                        row['lastDissent'][label] = start+.01
                    return row
                control = VisualControl(latest,.69,.69,clock=clock.monotonic,dispatch_reserve=.4)
                step = _VisualStep(control,Mock(),Mock(),clock.sleep,Mock(),None,gate,None,
                                   False,True,True,False,None)
                step.admission = [pair(label,start-.2,0),pair(label,start-.1,1)]
                step.label = label
                step._verify_pose = Mock(return_value=(218.4,start))
                def check(req):
                    if case == 'transport':
                        raise TimeoutError()
                    gate.paused.set()
                    row = latest()
                    clock.sleep(.146 if not step.pose_checks or case == 'timeout' else .04)
                    step.pose_checks.append(dict(offConfirmedAt=clock.monotonic()))
                    control.require_dispatch_reserve(row,clock.monotonic())
                    return row['previousPair'], row
                step._check_admission = Mock(side_effect=check)
                if case == 'fresh':
                    step._refresh({})
                    self.assertEqual(step._check_admission.call_count,2)
                    self.assertGreater(step.admission[0]['extClock']['sourceEarliest'],
                                       step.pose_checks[0]['offConfirmedAt'])
                elif case == 'transport':
                    with self.assertRaises(TimeoutError):
                        step._refresh({})
                    self.assertEqual(step._check_admission.call_count,1)
                else:
                    with self.assertRaisesRegex(ValueError,'model_choice_changed' if case != 'timeout'
                                                else 'fresh_pair_timeout|insufficient_visual_time'):
                        step._refresh({})
                    self.assertIsNone(step.admission)
                self.assertFalse(gate.refreshing.is_set())
                self.assertLess(clock.monotonic()-start,3.16)

    def test_refresh_keeps_capture_open_for_reserve_without_losing_dissent(self):
        label = 'elbow/down'
        for case in ('fresh', 'dissent', 'changed', 'fault', 'timeout'):
            with self.subTest(case=case):
                clock = FakeClock()
                start = clock.monotonic()
                def latest():
                    if clock.monotonic() < start+.10 or case == 'timeout':
                        return dict(pair(label, start-.382, 17), previousPair=pair(label, start-.515, 16))
                    if case == 'fault':
                        return {'fault': True}
                    row = dict(pair(label, start+.01, 19), previousPair=pair(label, start-.12, 18))
                    if case == 'dissent':
                        row['lastDissent'][label] = start-.25
                    if case == 'changed':
                        row['action'] = 'hold'
                    return row
                control = VisualControl(latest, .69, .69, clock=clock.monotonic, dispatch_reserve=.4)
                def refresh():
                    return control.wait_for_fresh_admission(label, start-.6, sleep=clock.sleep)
                if case == 'fresh':
                    self.assertEqual(refresh()[1]['frameId'], 'side-19')
                else:
                    reason = {'fault':'camera_stopped', 'timeout':'fresh_pair_timeout'}.get(case, 'model_choice_changed')
                    with self.assertRaisesRegex(ValueError, reason):
                        refresh()
                self.assertLessEqual(clock.monotonic()-start, 3.021)

    def test_real_shoulder_requires_its_own_default_speed_before_submit_and_after_stop(self):
        for speed, pwm, expected in ((None, 75, 'not_sent'), (True, 75, 'not_sent'),
                                     (100, 76, 'action_output_unverified'), (101, 75, 'observe_after_lift'),
                                     (101, 76, 'action_output_unverified')):
            with self.subTest(speed=speed, pwm=pwm), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                class ShoulderPort(VisualPort):
                    def preflight(self, request):
                        status = dict(shoulderAngle=dict(motorDefaultSpeed=speed))
                        self.m4_preflight_evidence = dict(verified=True, request=request,
                            schemaVersion='motionbrain.m4_preflight.v1', fullStatusReceipt=dict(status=200, json=status))
                        return super().preflight(request)
                    def lookup(self, request):
                        return dict(super().lookup(request), reason='target_reached', targetReached=True)
                    def outputs(self):
                        log = super().outputs()
                        drive, off = log['entries']
                        log['entries'] = [dict(drive, pwm=pwm)] + [dict(off, sequence=i+1, motor=i) for i in range(1,6)]
                        return log

                port = ShoulderPort(clock)
                label = 'shoulder/up'
                catalog = Catalog({label:dict(command=command(*ACTIONS[label]))})
                pose = Mock(cursor=0, side_effect=lambda:(210, clock.monotonic()))
                def latest():
                    t = clock.monotonic()
                    return dict(pair(label, t, 2), previousPair=pair(label, t-.01, 1))
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                rows = []
                try:
                    outcome = run_actions(VisualControl(latest,.5,.4,clock=clock.monotonic), catalog, core,
                                          'a'*32, pose, 1, rows.append, sleep=clock.sleep, finish_after=label)
                finally:
                    core.close()
                self.assertEqual(outcome, expected)
                self.assertEqual(len(port.posts), int(expected != 'not_sent'))
                if port.posts:
                    self.assertEqual(0, rows[0]['transitionOffSequence'])

    def test_transition_checks_idle_cursor_five_stops_and_controller_continuity(self):
        req = dict(command(3, 1), commandId='next', bootId='a'*32)
        previous = dict(last=15, ordinal=2, clock='host', off=1.)
        for fault in (None, 'missing_stop', 'wrong_reason', 'cursor', 'ordinal', 'clock', 'deadline',
                      'restart', 'late_zero', 'late_end'):
            with self.subTest(fault=fault):
                entries = [dict(motor=3, sequence=16+i, pwm=pwm, atMs=1000+i, reason='driver_write')
                           for i, pwm in enumerate((10, 20, 30))]
                entries.extend(dict(motor=m, sequence=18+m, pwm=0, atMs=1500, reason='forced_off')
                               for m in range(1, 6))
                if fault == 'missing_stop':
                    entries[-1]['motor'] = 4
                if fault == 'wrong_reason':
                    entries[-1]['reason'] = 'driver_write'
                if fault == 'deadline':
                    entries[2]['atMs'] = 1500
                if fault == 'restart':
                    entries[1]['pwm'] = 0
                if fault == 'late_zero':
                    for e in entries[-3:]:
                        e['atMs'] += 1
                result = dict(commandId='next', action=dict(request=req, outputLog=dict(entries=entries),
                    record=dict(ordinal=4 if fault == 'ordinal' else 3, startedAtMs=1000,
                                state='cancelled', overrunMs=int(fault in ('late_end','late_zero'))),
                    startHostBounds=dict(clockId='host', latest=1.2),
                    outputOffHostBounds=dict(clockId='other' if fault == 'clock' else 'host', latest=1.8),
                    outputSequenceBounds=dict(first=16, last=23)))
                args = result, 'elbow/down', req, 16 if fault == 'cursor' else 15, previous
                if fault:
                    with self.assertRaises(ValueError):
                        transition_output(*args)
                else:
                    self.assertEqual(transition_output(*args), dict(last=23, ordinal=3, clock='host', off=1.8))

    def test_feedback_expires_while_waiting_for_new_pair(self):
        label = 'wrist/down'
        now = [1.5]
        admitted = pair(label, 1., 1)
        observed = pair(label, 1.6, 2)

        def latest():
            now[0] += .006
            return observed

        trace = []
        control = VisualControl(latest, .69, .69, clock=lambda: now[0])
        feedback = control.feedback(label, .9, trace, admitted_pair=admitted)
        now[0] = 1.688
        self.assertEqual(feedback({}, 1.55), 'cancel')
        self.assertEqual(trace[-1]['reason'], 'observation_expired_or_camera_stopped')
        self.assertAlmostEqual(trace[-1]['at'], 1.694)

    def test_profile_without_calibration_envelope_checks_actual_shoulder_direction(self):
        down = dict(command(4, -1), targetDegrees=213)
        catalog = Catalog({'shoulder/down': {'command': down},
                           'wrist/down': {'command': command(*ACTIONS['wrist/down'])}})
        boot = 'a'*32
        self.assertEqual(catalog.request('shoulder/down', 214.27, boot, 'move')['targetDegrees'], 213)
        self.assertEqual(catalog.eligible_at(212.95), ['wrist/down'])
        with self.assertRaisesRegex(PoseRejected, 'shoulder_target_direction_mismatch'):
            catalog.request('shoulder/down', 213, boot, 'move')
        with self.assertRaisesRegex(PoseRejected, 'invalid_measured_start_pose'):
            catalog.request('wrist/down', float('nan'), boot, 'move')

    def test_admission_rejects_mixed_open_start_landmarks(self):
        first = pair('wrist/down', 1.1, 1)
        live = dict(pair('wrist/down', 1.2, 2), previousPair=first)
        control = VisualControl(lambda: live, .69, .69, clock=lambda: 1.25)
        for key in ('nearObservationMode', 'sideObservationMode'):
            with self.subTest(key=key):
                live[key] = 'open_start'
                self.assertIsNone(control.admission(live, 1.))
                first[key] = 'open_start'
                self.assertIsNotNone(control.admission(live, 1.))
                del live[key]
                del first[key]

    def test_visual_dispatch_reserve_refuses_valid_but_old_pair_before_submit(self):
        clock = FakeClock()
        port = VisualPort(clock)
        label = 'wrist/down'
        catalog = Catalog({label:dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208,212])})
        first = pair(label, 100.005, 1)
        sample = dict(pair(label, 100.013, 2), previousPair=first)
        control = VisualControl(lambda: sample, .69, .69, clock=clock.monotonic, dispatch_reserve=.62)
        reads = 0

        def off_pose():
            nonlocal reads
            reads += 1
            if reads == 3:
                clock.sleep(.15)
            return 210, clock.monotonic()

        rows = []
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                outcome = run_actions(control, catalog, core, 'a'*32, off_pose, 1, rows.append, sleep=clock.sleep)
            finally:
                core.close()
        self.assertEqual(outcome, 'not_sent')
        self.assertTrue(usable(sample, 100, clock.monotonic(), .69, .69))
        self.assertEqual(rows[0]['finalAdmissionError'], 'insufficient_visual_time_before_submit')
        self.assertFalse(rows[0]['dispatchAttempted'])
        self.assertEqual(port.posts, [])

    def test_side_check_consuming_reserve_is_repeated_after_off_refresh(self):
        clock = FakeClock()
        port = VisualPort(clock)
        label = 'wrist/down'
        catalog = Catalog({label:dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208,212])})
        first_check_ended = []

        def latest():
            if first_check_ended and clock.monotonic() >= first_check_ended[0]+.06:
                stamp = first_check_ended[0]+.05
                return dict(pair(label, stamp, 4), previousPair=pair(label, stamp-.01, 3))
            return dict(pair(label, 100.013, 2), previousPair=pair(label, 100.005, 1))

        side_checks = []

        def check(_label, boundary, *, admission=False):
            if admission:
                side_checks.append(boundary)
                if len(side_checks) == 1:
                    clock.sleep(.34)
                    first_check_ended.append(clock.monotonic())
            return None

        side = Mock(check=Mock(side_effect=check), last_source=float('inf'))
        side.covers.return_value = True
        control = VisualControl(latest, .69, .69, clock=clock.monotonic, dispatch_reserve=.40)
        rows = []
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                outcome = run_actions(control, catalog, core, 'a'*32, lambda:(210,clock.monotonic()), 1,
                                      rows.append, sleep=clock.sleep, side_stop=side, refresh_expired_dispatch=True)
            finally:
                core.close()
        self.assertEqual(outcome, 'action_budget')
        self.assertEqual(len(port.posts), 1)
        self.assertEqual(len(side_checks), 2)
        self.assertGreater(side_checks[1], side_checks[0])
        self.assertEqual(rows[0]['admissionPairs'], [['side-3','near-3'], ['side-4','near-4']])
        self.assertGreaterEqual(rows[0]['dispatchVisualRemainingMs'], 400)

    def test_outside_start_pose_records_model_choice_without_submission(self):
        for angles, sync in (((210, 213), False), ((210, 210, 213), False), ((210, 210, 213), True)):
            with self.subTest(angles=angles, sync=sync), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                label = 'wrist/down'
                catalog = Catalog({label: dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])})
                port = VisualPort(clock)
                readings = iter(angles)
                def latest():
                    if sync and clock.monotonic() >= 100.05:
                        return dict(pair(label, 100.04, 3), previousPair=pair(label, 100.013, 2))
                    return dict(pair(label, 100.013, 2), previousPair=pair(label, 100.005, 1))
                control = VisualControl(latest, .69, .69, clock=clock.monotonic)
                logs = []
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                try:
                    outcome = run_actions(control, catalog, core, 'a'*32,
                                          lambda: (next(readings), clock.monotonic()),
                                          1, logs.append, sleep=clock.sleep, sync_dispatch=sync)
                finally:
                    core.close()
                initial_block = len(angles) == 2
                self.assertEqual(outcome, 'outside_demonstrated_start_pose' if initial_block else 'not_sent')
                self.assertEqual(port.posts, [])
                self.assertEqual(len(logs), 1)
                row = logs[0]
                self.assertEqual(row['executionState'], 'not_sent')
                self.assertFalse(row['dispatchAttempted'])
                self.assertEqual(row['reason' if initial_block else 'finalAdmissionError'],
                                 'outside_demonstrated_start_pose')
                self.assertEqual(row['actionLabel'], label)
                self.assertEqual(row['admissionPairs'], [['side-1', 'near-1'], ['side-2', 'near-2']])
                if sync:
                    self.assertEqual(row['alignedPoseAdmissions'], [[['side-2', 'near-2'], ['side-3', 'near-3']]])
                self.assertEqual(row['shoulderRangeDeg'], [208, 212])
                self.assertEqual([p['shoulderDeg'] for p in row['startPoseChecks']], list(angles[1:]))

    def test_expired_final_pair_refreshes_once_while_off(self):
        for case in ('same_choice', 'changed_choice', 'intervening_hold', 'camera_fault', 'disabled'):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                label = 'wrist/down'
                catalog = Catalog({label:dict(command=command(*ACTIONS[label]),shoulderRangeDeg=[208,212])})
                after_preflight = []
                class SlowPreflight(VisualPort):
                    def preflight(self, req):
                        baseline = super().preflight(req)
                        clock.sleep(.70)
                        after_preflight.append(clock.monotonic())
                        return baseline
                port = SlowPreflight(clock)
                refreshed = False
                def latest():
                    nonlocal refreshed
                    now = clock.monotonic()
                    if after_preflight and now >= after_preflight[0]+.06:
                        if case == 'camera_fault':
                            return {'fault':True}
                        choice = 'elbow/down' if case == 'changed_choice' else label
                        t = after_preflight[0]+.04
                        if case == 'intervening_hold' and refreshed:
                            return dict(pair(label,t+.015,7),previousPair=pair(label,t+.010,6),
                                        lastDissent={label:t+.005})
                        refreshed = True
                        return dict(pair(choice,t,4),previousPair=pair(choice,t-.01,3))
                    return dict(pair(label,100.013,2),previousPair=pair(label,100.005,1))
                control = VisualControl(latest,.69,.69,clock=clock.monotonic)
                logs = []
                core = BoundedActionExecutor(Path(tmp)/'commands.db',port,catalog,clock=clock)
                try:
                    outcome = run_actions(control,catalog,core,'a'*32,lambda:(210,clock.monotonic()),
                        1,logs.append,sleep=clock.sleep,refresh_expired_dispatch=case != 'disabled')
                finally:
                    core.close()
                self.assertEqual(len(port.posts),int(case == 'same_choice'))
                self.assertEqual(outcome,'action_budget' if case == 'same_choice' else 'not_sent')
                refresh = logs[0].get('dispatchRefresh')
                if case == 'same_choice':
                    self.assertEqual(refresh['offConfirmedAt'],after_preflight[0])
                    self.assertEqual(logs[0]['admissionPairs'],[['side-3','near-3'],['side-4','near-4']])
                elif case in ('changed_choice', 'intervening_hold'):
                    self.assertEqual(refresh['reason'],'model_choice_changed_during_admission_refresh')
                    self.assertEqual(logs[0]['admissionPairs'],[])
                elif case == 'camera_fault':
                    self.assertEqual(refresh['reason'],'camera_stopped_during_admission_refresh')
                    self.assertEqual(logs[0]['admissionPairs'],[])
                else:
                    self.assertIsNone(refresh)

    def test_dispatch_refresh_waits_for_votes_using_refreshed_pose_menu(self):
        for returns_new_votes in (False, True):
            with self.subTest(returns_new_votes=returns_new_votes), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                wrist, shoulder = 'wrist/down', 'shoulder/down'
                catalog = Catalog({
                    wrist: {'command': command(*ACTIONS[wrist])},
                    shoulder: {'command': dict(command(*ACTIONS[shoulder]), targetDegrees=213)},
                })
                menus = []
                reads = 0

                class SlowPreflight(VisualPort):
                    def preflight(self, request):
                        baseline = super().preflight(request)
                        clock.sleep(.70)
                        return baseline

                def off_pose():
                    nonlocal reads
                    reads += 1
                    return (212.95 if reads <= 3 else 214.27), clock.monotonic()

                def publish(labels, confirmed_at):
                    menus.append((labels, confirmed_at))

                def linked_pairs(label, first_stamp, epoch):
                    first = dict(pair(label, first_stamp, first_stamp), candidateVerifiedOffAt=epoch)
                    return dict(pair(label, first_stamp+.01, first_stamp+.01),
                                candidateVerifiedOffAt=epoch, previousPair=first)

                def latest():
                    if clock.monotonic() < 100.75:
                        return linked_pairs(wrist, 100.005, menus[0][1])
                    if returns_new_votes and len(menus) == 2 and clock.monotonic() > 100.85:
                        return linked_pairs(shoulder, 100.78, menus[-1][1])
                    return linked_pairs(wrist, clock.monotonic()-.02, menus[0][1])

                port = SlowPreflight(clock)
                control = VisualControl(latest, .69, .69, clock=clock.monotonic)
                records = []
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                try:
                    outcome = run_actions(control, catalog, core, 'a'*32, off_pose, 1, records.append,
                        sleep=clock.sleep, refresh_expired_dispatch=True, on_off_pose=publish)
                finally:
                    core.close()
                self.assertEqual(outcome, 'not_sent')
                self.assertEqual(port.posts, [])
                self.assertEqual([set(menu) for menu, _ in menus], [{wrist}, {shoulder, wrist}])
                self.assertGreater(menus[1][1], menus[0][1])
                expected = ('model_choice_changed_during_admission_refresh' if returns_new_votes else
                            'fresh_pair_timeout_during_admission_refresh')
                self.assertEqual(records[0]['dispatchRefresh']['reason'], expected)

    def test_final_pose_rejects_changed_menu_before_submit(self):
        clock = FakeClock()
        wrist, shoulder = 'wrist/down', 'shoulder/down'
        catalog = Catalog({
            wrist: {'command': command(*ACTIONS[wrist])},
            shoulder: {'command': dict(command(*ACTIONS[shoulder]), targetDegrees=213)},
        })
        port = VisualPort(clock)
        readings = iter((212.95, 212.95, 214.27))
        first = dict(pair(wrist, 100.005, 1), candidateVerifiedOffAt=clock.monotonic())
        sample = dict(pair(wrist, 100.013, 2),
                      candidateVerifiedOffAt=first['candidateVerifiedOffAt'], previousPair=first)
        control = VisualControl(lambda: sample, .69, .69, clock=clock.monotonic)
        records = []
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                outcome = run_actions(control, catalog, core, 'a'*32,
                    lambda: (next(readings), clock.monotonic()), 1, records.append,
                    sleep=clock.sleep, on_off_pose=Mock())
            finally:
                core.close()
        self.assertEqual(outcome, 'not_sent')
        self.assertEqual(port.posts, [])
        self.assertEqual(records[0]['finalAdmissionError'], 'pose_candidate_menu_changed')

    def test_model_hold_cancels_with_status_lookup_outstanding(self):
        clock = FakeClock()
        port = VisualPort(clock)
        label = 'wrist/down'
        catalog = Catalog({label:dict(command=command(*ACTIONS[label]),shoulderRangeDeg=[208,212])})
        active_at = []
        def active(req,vote,ack):
            if req is not None:
                active_at.append(ack)
        def latest():
            now = clock.monotonic()
            choice = 'hold' if active_at and now-active_at[0] >= .06 else label
            if active_at and now > active_at[0]:
                return running_pair(port, active_at[0], choice, now, now)
            return dict(pair(choice,now,now),previousPair=pair(label,now-.01,now-.01))
        never_ready = Mock()
        never_ready.done.return_value = False
        worker = LookupWorkerFixture(lambda _:never_ready)
        control = VisualControl(latest,.5,.4,clock=clock.monotonic)
        log = []
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db',port,catalog,clock=clock)
            try:
                outcome = run_actions(control,catalog,core,'a'*32,lambda:(210,clock.monotonic()),
                                      1,log.append,sleep=clock.sleep,on_active=active,lookup_worker=worker)
            finally:
                core.close()
        self.assertEqual(outcome,'action_budget')
        self.assertEqual(port.posts,port.cancels)
        self.assertEqual(len(port.posts),1)
        self.assertTrue(log[0]['cancelConfirmed'])
        self.assertTrue(log[0]['lookupOutstandingAtCancel'])
        self.assertEqual(log[0]['motionFeedback'][-1]['modelAction'],'hold')
        never_ready.result.assert_not_called()

    def test_camera_loss_cancels_once_during_pending_lookup(self):
        for lost in ('extClock', 'nearClock', 'fault'):
            with self.subTest(lost=lost), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                port = VisualPort(clock)
                label = 'wrist/down'
                catalog = Catalog({label: dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])})
                active_at = []

                def active(req, vote, ack):
                    if req is not None:
                        active_at.append(ack)

                def latest():
                    now = clock.monotonic()
                    row = dict(pair(label, now, now), previousPair=pair(label, now-.01, now-.01))
                    if active_at and now > active_at[0]:
                        row = running_pair(port, active_at[0], label, now, now)
                    if active_at and now >= active_at[0]+.06:
                        if lost == 'fault':
                            return dict(fault=True, action='hold')
                        # The other camera continues. Its clock cannot renew the missing view.
                        row[lost] = pair(label, active_at[0]+.05, 1)[lost]
                        row['frameId' if lost == 'extClock' else 'nearFrameId'] = 'last-good'
                    return row

                pending = Mock()
                pending.done.return_value = False
                control = VisualControl(latest, .25, .69, clock=clock.monotonic)
                log = []
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                try:
                    run_actions(control, catalog, core, 'a'*32, lambda: (210, clock.monotonic()),
                                1, log.append, sleep=clock.sleep, on_active=active,
                                lookup_worker=LookupWorkerFixture(lambda _: pending))
                finally:
                    core.close()
                self.assertEqual(len(port.posts), 1)
                self.assertEqual(port.posts, port.cancels)
                self.assertTrue(log[0]['lookupOutstandingAtCancel'])
                self.assertTrue(log[0]['cancelConfirmed'])
                trace = log[0]['motionFeedback']
                self.assertEqual(trace[-1]['reason'], 'observation_expired_or_camera_stopped'
                                 if lost == 'fault' else 'unsafe_or_unbound_motion')
                elapsed = trace[-1]['at'] - active_at[0]
                self.assertGreaterEqual(elapsed, .06-1e-8)
                self.assertLess(elapsed, .161)
                pending.result.assert_not_called()

    def test_gripper_request_waits_for_release_and_stops_if_session_ends(self):
        for interrupted in (False, True):
            with self.subTest(interrupted=interrupted):
                pause_time = SimpleNamespace(value=0.)
                gate = GripperDispatchGate(threading.Event(), threading.Event(), paused_at=pause_time)
                stop = threading.Event()
                gate.request_pause()
                may_capture = []
                child = threading.Thread(target=lambda:may_capture.append(
                    gate.before_capture(stop, time.monotonic()+2.,check=lambda:None)), daemon=True)
                child.start()
                try:
                    self.assertTrue(gate.paused.wait(1.))
                    self.assertGreater(pause_time.value,0.)
                    self.assertFalse(may_capture)
                    if interrupted:
                        stop.set()
                    else:
                        gate.resume()
                    child.join(1.)
                    self.assertEqual(may_capture, [not interrupted])
                    self.assertFalse(gate.paused.is_set())
                    self.assertEqual(pause_time.value,0.)
                finally:
                    stop.set()
                    gate.resume()
                    child.join(1.)

    def test_gripper_pause_detects_external_camera_failure(self):
        gate = GripperDispatchGate(threading.Event(), threading.Event())
        gate.request_pause()
        check = Mock(side_effect=[None, ValueError('external_camera_lost')])
        with self.assertRaisesRegex(ValueError,'external_camera_lost'):
            gate.before_capture(threading.Event(),time.monotonic()+1.,check=check)
        self.assertFalse(gate.paused.is_set())

    def test_off_refresh_allows_pause_before_next_get_and_clears_before_motion(self):
        for fault in (False, True):
            with self.subTest(fault=fault):
                refresh = threading.Event()
                requested = threading.Event()
                gate = GripperDispatchGate(requested, threading.Event(), refreshing=refresh)
                votes = [pair('elbow/down', 101., 7), pair('elbow/down', 101.1, 8)]
                step = Mock(gripper_gate=gate, timing={}, admission=votes, on_off_pose=None,
                            label='elbow/down', boundary=100.)
                step._verify_pose.return_value = (218., 100.)
                step._check_admission.return_value = votes
                def on_poll(timeout):
                    if timeout == .005:
                        return False
                    self.assertAlmostEqual(timeout, .002)
                    gate.request_pause()
                    return False
                stop = threading.Event()
                stop.wait = Mock(side_effect=on_poll)
                def read_votes(*args, **kwargs):
                    self.assertTrue(refresh.is_set())
                    if fault:
                        raise ValueError('camera_stopped')
                    def check():
                        if gate.paused.is_set():
                            gate.resume()
                    self.assertTrue(gate.before_capture(stop, 105., check=check, clock=lambda:101.2))
                    stop.wait.assert_any_call(.002)
                    return votes
                step.control.wait_for_fresh_admission.side_effect = read_votes
                if fault:
                    with self.assertRaisesRegex(ValueError, 'camera_stopped'):
                        _VisualStep._refresh(step, {})
                else:
                    _VisualStep._refresh(step, {})
                    self.assertEqual(step.admission, votes)
                self.assertFalse(refresh.is_set())
                stop.wait.reset_mock()
                self.assertTrue(gate.before_capture(stop, 105., check=lambda:None, clock=lambda:102.))
                stop.wait.assert_not_called()

    def test_off_refresh_without_pause_ends_at_budget_or_stop(self):
        for stop_at in (.01, 1.):
            clock = FakeClock()
            start = clock.monotonic()
            refresh = threading.Event()
            refresh.set()
            gate = GripperDispatchGate(threading.Event(), threading.Event(), refreshing=refresh)
            stop = Mock()
            stop.is_set.side_effect = lambda: round(clock.monotonic()-start, 9) >= stop_at
            stop.wait.side_effect = lambda delay: clock.sleep(delay) or stop.is_set()
            ok = gate.before_capture(stop, start+1, check=lambda:None, clock=clock.monotonic)
            self.assertEqual(ok, stop_at > .025)
            self.assertAlmostEqual(clock.monotonic()-start, min(stop_at,.025))

    def test_ack_alignment_holds_gripper_through_submit_and_releases_on_ack(self):
        for pause_available in (True, False):
            with self.subTest(pause_available=pause_available), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                port = VisualPort(clock)
                port.running_reads = 3
                gate = GripperDispatchGate(threading.Event(), threading.Event())
                label = 'wrist/down'
                catalog = Catalog({label:dict(command=command(*ACTIONS[label]),shoulderRangeDeg=[208,212])})
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                ack = []
                def before_submit():
                    self.assertTrue(gate.requested.is_set())
                    self.assertTrue(gate.paused.is_set())
                    self.assertFalse(ack)
                port.before_submit = before_submit
                def active(req, vote, at):
                    if req is not None:
                        self.assertTrue(gate.requested.is_set())
                        ack.append(at)
                def next_sample():
                    now = clock.monotonic()
                    if ack and not gate.requested.is_set() and now >= ack[0]+.02:
                        return running_pair(port, ack[0], label, ack[0]+.02, 3)
                    return dict(pair(label,100.01,2),previousPair=pair(label,100.005,1))
                def sleep(delta):
                    clock.sleep(delta)
                    if pause_available and gate.requested.is_set():
                        gate.paused.set()
                    else:
                        gate.paused.clear()
                control = VisualControl(next_sample,.5,.4,clock=clock.monotonic)
                log = []
                try:
                    outcome = run_actions(control,catalog,core,'a'*32,lambda:(210,100. if not port.posts else clock.monotonic()),
                                          1,log.append,sleep=sleep,gripper_gate=gate,on_active=active)
                finally:
                    core.close()
                self.assertFalse(gate.requested.is_set())
                self.assertEqual(len(port.posts), int(pause_available))
                if pause_available:
                    self.assertEqual(outcome,'action_budget')
                    self.assertGreaterEqual(log[0]['gripperReleaseAfterAckAt'],ack[0])
                    self.assertEqual(log[0]['observedRunningPairs'],1)
                    self.assertFalse(port.cancels)
                else:
                    self.assertEqual(outcome,'not_sent')
                    self.assertFalse(ack)

    def test_overlapping_final_get_admits_the_first_pair_after_a_254ms_ack(self):
        label = 'wrist/down'
        for overlap in (False, True):
            with self.subTest(overlap=overlap), tempfile.TemporaryDirectory() as tmp:
                pause_time = SimpleNamespace(value=0.)
                gate = GripperDispatchGate(threading.Event(), threading.Event(), paused_at=pause_time)
                pause_at = 100.43

                class Clock(FakeClock):
                    def sleep(self, seconds):
                        super().sleep(seconds)
                        if gate.requested.is_set() and self.now >= pause_at:
                            pause_time.value = pause_at
                            gate.paused.set()

                class Port(VisualPort):
                    def preflight(self, request):
                        self.clock.sleep(.26)
                        return super().preflight(request)

                    def submit(self, request):
                        self.clock.sleep(.254)
                        return super().submit(request)

                clock = Clock()
                port = Port(clock)
                port.running_reads = 5
                acknowledged = []

                def off_pose():
                    if gate.requested.is_set():
                        clock.sleep(.16)
                    return 210, clock.monotonic()

                def active(request, _, ack):
                    if request:
                        self.assertTrue(gate.paused.is_set())
                        acknowledged.append(ack)

                def latest():
                    now = clock.monotonic()
                    if acknowledged and not gate.requested.is_set() and now >= acknowledged[0]+.18:
                        return running_pair(port, acknowledged[0], label, acknowledged[0]+.01, 5)
                    if now >= pause_at:
                        return dict(pair(label, 100.25, 4), previousPair=pair(label, 100.095, 3))
                    if now >= 100.25:
                        return dict(pair(label, 100.095, 3), previousPair=pair(label, 100.015, 2))
                    return dict(pair(label, 100.015, 2), previousPair=pair(label, 100.005, 1))

                control = VisualControl(latest, .69, .69, clock=clock.monotonic, dispatch_reserve=.4)
                catalog = Catalog({label: {'command': command(*ACTIONS[label])}})
                rows = []
                core = BoundedActionExecutor(Path(tmp)/'actions.db', port, catalog, clock=clock)
                try:
                    outcome = run_actions(control, catalog, core, 'a'*32, off_pose, 1, rows.append,
                        sleep=clock.sleep, gripper_gate=gate, on_active=active, overlap_pose_with_capture=overlap)
                finally:
                    core.close()
                row, = rows
                self.assertFalse(gate.requested.is_set())
                self.assertFalse(port.cancels)
                if not overlap:
                    self.assertEqual(outcome, 'not_sent')
                    self.assertEqual(row['finalAdmissionError'], 'insufficient_visual_time_before_submit')
                    self.assertFalse(port.posts)
                    continue
                self.assertEqual(outcome, 'action_budget')
                self.assertEqual(len(port.posts), 1)
                self.assertEqual(row['admissionPairs'], [['side-3','near-3'], ['side-4','near-4']])
                self.assertEqual(row['alignedPoseAdmissions'], [row['admissionPairs']])
                last_get = row['startPoseChecks'][-1]
                self.assertLess(last_get['queryStartedAt'], row['gripperPausedAt'])
                self.assertLessEqual(row['gripperPausedAt'], last_get['offConfirmedAt'])
                self.assertAlmostEqual(acknowledged[0] - last_get['offConfirmedAt'], .254)
                self.assertGreaterEqual(row['dispatchVisualRemainingMs'], 400)
                fresh = next(check for check in row['motionFeedback'] if check['postAckPair'])
                self.assertEqual(fresh['frames'], ['side-5','near-5'])
                self.assertLess(fresh['at'], 100.25+.69)

    def test_overlap_rechecks_pose_after_wait_and_preserves_visual_rejection(self):
        label = 'wrist/down'
        for case in ('late_pause', 'pose_changed', 'stale_receipt', 'hidden_dissent', 'wrong_menu', 'active'):
            with self.subTest(case=case):
                clock = FakeClock()
                gate = GripperDispatchGate(threading.Event(), threading.Event(), paused_at=SimpleNamespace(value=0.))
                stamps = []

                def sleep(seconds):
                    clock.sleep(seconds)
                    if clock.monotonic() >= 100.04 and gate.requested.is_set():
                        gate.paused_at.value = 100.04
                        gate.paused.set()

                def pose():
                    stamps.append(clock.monotonic())
                    if len(stamps)==2 and case=='pose_changed':
                        raise ValueError('pose_candidate_menu_changed')
                    sleep(.01 if case in ('late_pause','pose_changed') else .09)
                    return 210, (99.9 if case=='stale_receipt' else clock.monotonic())

                def latest():
                    stopped = gate.paused.is_set()
                    menu = 99.1 if stopped and case=='wrong_menu' else 99.
                    sample = dict(pair(label, 100.01 if stopped else 99.97, int(stopped)+2),
                                  candidateVerifiedOffAt=menu)
                    sample['previousPair'] = dict(pair(label,99.95,1), candidateVerifiedOffAt=menu)
                    if stopped and case=='hidden_dissent':
                        sample['lastDissent'][label] = 100.
                    if stopped and case=='active':
                        sample['activeCommandId'] = 'foreign'
                    return sample

                control = VisualControl(latest,.69,.69,clock=clock.monotonic)
                kwargs = dict(gripper_gate=gate,sleep=sleep,candidate_boundary=99.,overlap_pose_with_capture=True)
                if case=='late_pause':
                    first,last=control.dispatch_admission(label,99.,pose,**kwargs)
                    self.assertEqual((first['frameId'],last['frameId']),('side-1','side-3'))
                    self.assertEqual(len(stamps),2)
                    self.assertGreaterEqual(stamps[1], gate.paused_at.value)
                else:
                    reason = {'pose_changed':'pose_candidate_menu_changed','stale_receipt':'final_pose_receipt_time_unverified',
                              'hidden_dissent':'visual_start_changed','wrong_menu':'final_admission_expired',
                              'active':'final_admission_expired'}[case]
                    with self.assertRaisesRegex(ValueError,reason):
                        control.dispatch_admission(label,99.,pose,**kwargs)

    def test_two_views_must_agree_on_demonstrated_action(self):
        images = [Image.new('RGB', (32, 24), (20*i, 50, 220-20*i)) for i in range(10)]
        examples = [(label, thumbnail(im), thumbnail(im)) for label, im in zip(ACTIONS, images)]
        policy = DualViewPolicy(examples, [.05, .05])
        for i, label in enumerate(ACTIONS):
            self.assertEqual(policy.predict(images[i], images[i])['action'], label)
            self.assertEqual(policy.predict(images[i-1], images[i])['action'], 'hold')

    def test_synchronized_guard_rechecks_pose_after_independent_new_vote(self):
        now = [2.15]
        def latest():
            seq = 1 if now[0] < 2.18 else 2
            stamp = 2.05 + .1*(seq-1)
            return dict(pair('wrist/down', stamp, seq),
                        previousPair=pair('wrist/down', stamp-.1, seq-1))
        control = VisualControl(latest, .5, .2, clock=lambda: now[0])
        checks = []
        def verify():
            checks.append(now[0])
            now[0] += .04
        def sleep(delta):
            now[0] += delta
        admitted = control.dispatch_admission('wrist/down', 1.8, verify, synchronize=True, sleep=sleep)
        self.assertEqual(len(checks), 1)
        self.assertGreaterEqual(checks[0], 2.18)
        self.assertEqual(admitted[1]['frameId'], 'side-2')

    def test_synchronized_guard_rejects_hidden_dissent_or_stalled_camera_before_submit(self):
        for failure in ('stalled', 'lost', 'hidden', 'during_pose'):
            with self.subTest(failure=failure):
                now = [2.15]
                def latest():
                    if now[0] < 2.18 or failure == 'stalled':
                        return dict(pair('wrist/down', 2.05, 1), previousPair=pair('wrist/down', 1.95, 0))
                    if failure == 'lost':
                        return {'fault':True}
                    s = dict(pair('wrist/down', 2.16, 2), previousPair=pair('wrist/down', 2.1, 3))
                    if failure == 'hidden' or (failure == 'during_pose' and now[0] >= 2.3):
                        s['lastDissent'] = {'wrist/down':2.11}
                    return s
                def sleep(delta):
                    now[0] += delta
                control = VisualControl(latest, .5, .2, clock=lambda:now[0])
                with self.assertRaisesRegex(ValueError,'visual_start_changed|final_admission_expired|dispatch_observation_expired'):
                    control.dispatch_admission('wrist/down', 1.8, lambda:sleep(.2), synchronize=True, sleep=sleep)

    def test_changes_cancel_all_ten_running_commands_with_driver_off_proof(self):
        self.assertEqual(len(ACTIONS), 10)
        cases = [(label, None) for label in ACTIONS]
        cases.extend((label, label) for label in ('shoulder/up', 'elbow/up'))
        for label, finish_after in cases:
            motor, sign = ACTIONS[label]
            with self.subTest(label=label, finish_after=finish_after), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                port = VisualPort(clock)
                port.running_reads = 4
                cmd = command(motor, sign)
                catalog = Catalog({label: dict(command=cmd, shoulderRangeDeg=[208, 212])})
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                def latest():
                    stamp = clock.monotonic()
                    current = 'hold' if port.reads else label
                    sample = pair(current, stamp, stamp)
                    sample['previousPair'] = pair(current, stamp-.01, stamp-.01)
                    return sample
                control = VisualControl(latest, .5, .4, clock=clock.monotonic)
                log = []
                try:
                    outcome = run_actions(control, catalog, core, 'a'*32,
                                          lambda: (210, clock.monotonic()), 2 if finish_after else 1,
                                          log.append, sleep=clock.sleep, finish_after=finish_after)
                finally:
                    core.close()
                self.assertEqual(outcome, 'lift_cancelled' if finish_after else 'action_budget', log)
                self.assertEqual(len(port.posts), 1)
                self.assertEqual([r['motor'] for r in port.cancels], [motor])
                self.assertTrue(log[0]['cancelConfirmed'])
                self.assertEqual(log[0]['motionFeedback'][-1]['reason'], 'visual_choice_changed')
                self.assertTrue(log[0]['action']['record']['outputOff'])

    def test_side_guard_rejects_uninspected_admission_and_late_hazard(self):
        for covered in (False, True):
            with self.subTest(covered=covered), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()
                port = VisualPort(clock)
                label = 'elbow/down'
                catalog = Catalog({label:dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])})
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                def latest():
                    stamp = clock.monotonic()
                    return dict(pair(label, stamp, stamp), previousPair=pair(label, stamp-.01, stamp-.01))
                guard = Mock()
                guard.covers.return_value = covered
                guard.check.side_effect = lambda *args, **kwargs: (
                    dict(reason='tip_missing') if port.reads and port.last_record['state']=='completed' else None)
                guard.last_source = 0.
                log = []
                try:
                    outcome = run_actions(VisualControl(latest,.5,.4,clock=clock.monotonic), catalog, core,
                                          'a'*32, lambda:(210,clock.monotonic()), 2, log.append,
                                          sleep=clock.sleep, side_stop=guard)
                finally:
                    core.close()
                self.assertEqual(len(port.cancels), 0)
                if covered:
                    self.assertEqual(outcome, 'side_stop')
                    self.assertTrue(log[0]['motionFeedback'][-1]['terminalAlreadyObserved'])
                else:
                    self.assertFalse(log[0]['dispatchAttempted'])

    def test_terminal_pick_requires_verified_close_and_never_repeats_timed_pulse(self):
        for after, binding, valid_trace, swapped, expected, commands in (
            ('shoulder/up', True, True, False, 'observe_after_lift', [1, 4]),
            ('shoulder/up', False, True, False, 'terminal_pick_context_mismatch', [1]),
            ('gripper/close', True, True, False, 'terminal_pick_context_mismatch', [1]),
            ('shoulder/up', True, False, False, 'terminal_pick_close_unverified', [1]),
            ('shoulder/up', True, True, True, 'not_sent', [1]),
        ):
            with self.subTest(after=after, binding=binding, valid_trace=valid_trace, swapped=swapped):
                clock = FakeClock()
                submitted, logged = [], []
                replace_binding = False
                labels = ('gripper/close', 'shoulder/up')
                catalog = Catalog({label: dict(command=command(*ACTIONS[label])) for label in labels})

                def latest():
                    closing = not logged
                    action = 'gripper/close' if closing else after
                    bound = logged[0]['commandId'] if not closing and binding else None
                    if replace_binding:
                        bound = 'different-close'
                    stamp = clock.monotonic()
                    first = dict(pair(action, stamp-.01, 1), closeCommandId=bound)
                    return dict(pair(action, stamp-.005, 2), closeCommandId=bound, previousPair=first)

                def confirm(cid, *, confirmed_request, dispatch_guard, **_):
                    nonlocal replace_binding
                    req = confirmed_request
                    closing = req['motor'] == 1
                    replace_binding = swapped and not closing
                    try:
                        dispatch_guard(req)
                    except ValueError as exc:
                        return dict(executionState='not_sent', commandId=cid, reason=str(exc))
                    submitted.append(req['motor'])
                    ordinal, first = (1, 1) if closing else (2, 3)
                    entries = [dict(actionOrdinal=ordinal, motor=req['motor'], pwm=-30 if closing else 95,
                                    atMs=1010, sequence=first),
                               dict(actionOrdinal=ordinal, motor=req['motor'], pwm=0, atMs=1500,
                                    sequence=first+1)] if valid_trace else []
                    output = dict(bootId=req['bootId'], evidence='driver_write', dropped=0, entries=entries)
                    rec = {k: v for k, v in req.items() if k != 'pwm'}
                    rec.update(requestedPwm=req['pwm'], ordinal=ordinal, outputOff=True, targetReached=not closing,
                               startedAtMs=1000, endedAtMs=1501 if closing else 1500,
                               elapsedMs=501 if closing else 500, overrunMs=int(closing),
                               state='timed_out' if closing else 'completed',
                               reason='deadline_exceeded' if closing else 'target_reached')
                    return dict(executionState='known_terminal', commandId=cid, action=dict(
                        request=req, outputLog=output, record=rec,
                        startHostBounds=dict(clockId='test', latest=clock.monotonic()),
                        outputOffHostBounds=dict(clockId='test', latest=clock.monotonic()),
                        outputSequenceBounds=dict(first=first, last=first+1)))

                executor = Mock(confirm=confirm)
                status = run_actions(VisualControl(latest,.69,.69,clock=clock.monotonic), catalog,
                                     executor, 'a'*32, lambda:(210,clock.monotonic()), 2, logged.append,
                                     sleep=clock.sleep, finish_after='shoulder/up', terminal_pick=True)
                self.assertEqual(status, expected)
                self.assertEqual(submitted, commands)
                if swapped:
                    self.assertEqual(logged[-1]['reason'], 'terminal_pick_context_changed')

    def test_recovered_defensive_cancel_cannot_advance_from_close(self):
        clock = FakeClock()
        port = VisualPort(clock)
        port.allow_rolled_history = True
        port.preflight = lambda r: dict(port.log(r['bootId'], []), verifiedOffSequence=0)
        port.verify_armed_off = Mock()
        port.lookup = Mock(side_effect=lambda _: dict(port.last_record))
        def fail_lookup(_):
            from concurrent.futures import Future
            failed = Future()
            failed.set_exception(OSError('lookup interrupted'))
            return failed

        labels = ('gripper/close', 'shoulder/up')
        catalog = Catalog({label: dict(command=command(*ACTIONS[label])) for label in labels})
        log = []
        def latest():
            label = labels[1] if log else labels[0]
            bound = log[0]['commandId'] if log else None
            stamp = clock.monotonic()
            first = dict(pair(label, stamp-.01, 1), closeCommandId=bound)
            return dict(pair(label, stamp-.005, 2), closeCommandId=bound, previousPair=first)

        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                status = run_actions(VisualControl(latest, .69, .69, clock=clock.monotonic), catalog, core,
                                     'a'*32, lambda: (210, clock.monotonic()), 2, log.append, sleep=clock.sleep,
                                     finish_after='shoulder/up', terminal_pick=True, recover_cancel_reads=True,
                                     lookup_worker=LookupWorkerFixture(fail_lookup))
            finally:
                core.close()
        self.assertTrue(log[0]['recoveredAfterReadError'] and log[0]['cancelConfirmed'])
        self.assertEqual(log[0]['failedReadStage'], 'action_lookup')
        self.assertEqual([r['decision'] for r in log[0]['motionFeedback']], ['continue'])
        self.assertEqual(status, 'terminal_pick_close_unverified')
        self.assertEqual([r['motor'] for r in port.posts], [1])
        self.assertEqual(len(port.cancels), 1)

    def test_finish_after_first_lift(self):
        clock = FakeClock()
        port = VisualPort(clock)
        label = 'elbow/up'
        catalog = Catalog({label:dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])})
        def latest():
            t = clock.monotonic()
            return dict(pair(label,t,t), previousPair=pair(label,t-.01,t-.01))
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                outcome = run_actions(VisualControl(latest,.5,.4,clock=clock.monotonic),catalog,core,
                                      'a'*32,lambda:(210,clock.monotonic()),3,lambda r:None,
                                      sleep=clock.sleep,finish_after=label)
            finally:
                core.close()
        self.assertEqual(outcome,'observe_after_lift')
        self.assertEqual(len(port.posts),1)

    def test_feedback_trace_distinguishes_raw_vote_from_effective_hold(self):
        admitted = pair('wrist/up', 1.1, 1)
        sample = dict(pair('hold', 1.4, 2), modelAction='wrist/up', reason='two_view_landmarks_unavailable')
        control = VisualControl(lambda: sample, .5, .2, clock=lambda: 1.5)
        trace = []
        check = control.feedback('wrist/up', 1., trace, admitted_pair=admitted)
        self.assertEqual(check({}, 1.2), 'cancel')
        self.assertEqual(trace[-1]['modelAction'], 'wrist/up')
        self.assertEqual(trace[-1]['effectiveAction'], 'hold')
        self.assertEqual(trace[-1]['modelReason'], 'two_view_landmarks_unavailable')

    def test_new_joint_needs_new_post_off_pairs_and_own_cancel_ack(self):
        first, second = 'elbow/down', 'gripper/close'
        catalog = Catalog({label: dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])
                           for label in (first, second)})
        for owned, expected in ((True, [3, 1]), (False, [3])):
            with self.subTest(owned=owned), tempfile.TemporaryDirectory() as tmp:
                clock = FakeClock()

                class SwitchingPort(VisualPort):
                    def preflight(self, request):
                        return self.outputs() if self.posts else super().preflight(request)

                    def submit(self, request):
                        self.running_reads = 2
                        self.reads = 0
                        ack = super().submit(request)
                        ack['record']['ordinal'] = self.last_record['ordinal'] = len(self.posts)
                        self.first_sequence = 2*len(self.posts)-1
                        return ack

                    def outputs(self):
                        output = super().outputs()
                        for e in output['entries']:
                            e['actionOrdinal'] = len(self.posts)
                        return output

                    def cancel(self, request):
                        return dict(super().cancel(request), cancelApplied=owned)

                port = SwitchingPort(clock)
                core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
                log = []

                def latest():
                    label = second if log or (port.posts and port.reads) else first
                    now = clock.monotonic()
                    sample = pair(label, now, now)
                    sample['previousPair'] = pair(label, now-.01, now-.01)
                    return sample

                control = VisualControl(latest, .5, .25, clock=clock.monotonic)
                try:
                    outcome = run_actions(control, catalog, core, 'a'*32, lambda: (210, clock.monotonic()),
                                          2, log.append, sleep=clock.sleep)
                finally:
                    core.close()
                self.assertEqual([r['motor'] for r in port.posts], expected)
                self.assertEqual(outcome, 'action_budget' if owned else 'unowned_or_late_cancel')
                self.assertEqual(len(port.cancels), 1)
                if owned:
                    self.assertTrue(log[1]['observedRunningPairs'])
                    self.assertGreater(log[1]['offConfirmedAt'], log[0]['offConfirmedAt'])

    def test_lookup_failure_clears_active_command_and_stops_before_next_vote(self):
        from learning.device_adapter import TransientDeviceReadError
        clock = FakeClock()
        port = VisualPort(clock)
        label = 'elbow/down'
        catalog = Catalog({label: dict(command=command(*ACTIONS[label]))})
        events = []
        rows = []

        def latest():
            now = clock.monotonic()
            return dict(pair(label, now, 2), previousPair=pair(label, now-.01, 1))

        def publish(req, sample, ack):
            events.append('active' if req is not None else 'cleared')

        def failed_read(*, timeout):
            events.append('lookup')
            raise TransientDeviceReadError('lookup_worker_transport_unavailable')

        def record(row):
            events.append('record')
            rows.append(row)

        worker = LookupWorkerFixture(lambda _: SimpleNamespace(done=lambda: True, result=failed_read))
        control = VisualControl(latest, .69, .69, clock=clock.monotonic)
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                outcome = run_actions(control, catalog, core, 'a'*32, lambda: (210, clock.monotonic()),
                                      2, record, sleep=clock.sleep, on_active=publish, lookup_worker=worker)
            finally:
                core.close()
        self.assertEqual(outcome, 'outcome_unknown')
        self.assertEqual(events, ['active', 'lookup', 'cleared', 'record'])
        self.assertEqual(len(port.posts), 1)
        self.assertEqual(port.cancels, port.posts)
        self.assertTrue(rows[0]['cancelConfirmed'])
        self.assertEqual(rows[0]['reason'], 'TransientDeviceReadError')
        self.assertEqual([v['decision'] for v in rows[0]['motionFeedback']], ['continue'])

    def test_lost_visual_cancel_is_never_retried(self):
        clock = FakeClock()
        class LostCancel(FakePort):
            def cancel(self, request):
                super().cancel(request)
                raise TimeoutError('lost cancel reply')

        port = LostCancel(clock)
        label = 'wrist/up'
        catalog = Catalog({label: dict(command=command(*ACTIONS[label]), shoulderRangeDeg=[208, 212])})
        with tempfile.TemporaryDirectory() as tmp:
            core = BoundedActionExecutor(Path(tmp)/'commands.db', port, catalog, clock=clock)
            try:
                req = catalog.request(label, 210, 'a'*32, 'uncertain')
                core.propose(req)
                result = core.confirm('uncertain', confirmed_request=req, dispatch_guard=lambda _: None,
                                      motion_feedback=lambda *_: 'cancel')
                self.assertEqual(result['executionState'], 'outcome_unknown')
                self.assertEqual(len(port.cancels), 1)
                self.assertFalse(result['cancelConfirmed'])
            finally:
                core.close()

    def test_dissent_survives_mailbox_overwrite_and_old_prior_expires(self):
        item = pair('base/right', 2., 0)
        now = [2.1]
        control = VisualControl(lambda: item, .5, .25, clock=lambda: now[0])
        item['previousPair'] = pair('base/right', 1.4, -1)
        self.assertIsNone(control.admission(item, 1.))
        check = control.feedback('base/right', 1.)
        item.update(pair('base/right', 2.2, 2), lastDissent={'base/right': 2.15})
        now[0] = 2.3
        self.assertEqual(check({}, 2.11), 'cancel')

    def test_mixed_pre_off_pair_and_expired_motion_evidence(self):
        item = pair('base/right', 2., 0)
        control = VisualControl(lambda: item, .5, .25, clock=lambda: now[0])
        now = [2.1]
        item['extClock'] = dict(item['extClock'], sourceEarliest=1.)
        self.assertEqual(control.decision(1.), 'hold')
        item.update(pair('base/right', 2., 0))
        check = control.feedback('base/right', 1.)
        self.assertEqual(check({}, 2.1), 'continue')
        now[0] = 2.51
        self.assertEqual(check({}, 2.1), 'cancel')

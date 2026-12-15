"""Two-view visual imitation and bounded, single-owner action switching."""
import time
import uuid

import numpy as np
from PIL import Image

from learning.action_execution import FIELDS, SCHEMA as ACTION_RESULT_SCHEMA, canonical_request, finite
from learning.supervised_transport import JOINTS
from learning.whole_arm_release import fresh_pair_after


ACTIONS = {f'{joint}/{direction}': (motor, sign)
           for joint, (motor, directions) in JOINTS.items() for direction, sign in directions.items()}


def thumbnail(image):
    return np.asarray(image.convert('RGB').resize((32, 24), Image.Resampling.BOX), dtype=np.float32) / 255


class DualViewPolicy:
    """Independent nearest-demonstration votes using the project's paired RGB features."""
    def __init__(self, examples, max_rmse):
        self.labels = [label for label, _, _ in examples]
        if not self.labels or any(label not in ACTIONS and label != 'hold' for label in self.labels):
            raise ValueError('unknown_or_empty_demonstration')
        if len(max_rmse) != 2 or not all(finite(v) and 0 < v < 1 for v in max_rmse):
            raise ValueError('invalid_view_error_limits')
        self.limits = max_rmse
        self.views = [np.stack([r[i] for r in examples]) for i in (1, 2)]
        if any(v.shape[1:] != (24, 32, 3) or not np.isfinite(v).all() for v in self.views):
            raise ValueError('invalid_demonstration_pixels')

    def predict(self, side, near):
        votes, errors = [], []
        for bank, image in zip(self.views, (side, near)):
            error = np.sqrt(np.mean((bank - thumbnail(image)) ** 2, axis=(1, 2, 3)))
            best = int(np.argmin(error))
            errors.append(float(error[best]))
            ties = {self.labels[i] for i in np.flatnonzero(error == error[best])}
            votes.append(self.labels[best] if len(ties) == 1 else 'hold')
        supported = all(e <= limit for e, limit in zip(errors, self.limits))
        return dict(action=votes[0] if supported and votes[0] == votes[1] else 'hold',
                    viewVotes=votes, viewRmse=errors)


class PoseRejected(ValueError):
    pass


class OutsideDemonstratedStartPose(PoseRejected):
    pass


class Catalog:
    """Bind semantic predictions to exact finite commands with optional calibration envelopes."""
    def __init__(self, profiles):
        self.profiles = {}
        for label, profile in profiles.items():
            motor, sign = ACTIONS[label]
            command = profile['command']
            if set(command) != FIELDS - {'bootId', 'commandId'}:
                raise ValueError('invalid_command_fields')
            r = canonical_request(dict(command, commandId='validate', bootId='0'*32))
            lo = hi = None
            if 'shoulderRangeDeg' in profile:
                lo, hi = profile['shoulderRangeDeg']
                if not (finite(lo) and finite(hi) and 0 <= lo <= hi < 360):
                    raise ValueError('invalid_start_envelope')
            if r['motor'] != motor:
                raise ValueError('action_motor_mismatch')
            if motor == 4:
                if lo is not None and sign * (r['targetDegrees'] - (hi if sign > 0 else lo)) <= 0:
                    raise ValueError('shoulder_target_direction_mismatch')
            elif sign * r['pwm'] <= 0:
                raise ValueError('motor_direction_mismatch')
            self.profiles[label] = (command.copy(), lo, hi)

    def validate(self, request):
        r = canonical_request(request)
        if not any(all(r[k] == v for k,v in cmd.items()) for cmd, _, _ in self.profiles.values()):
            raise ValueError('action_outside_catalog')
        return r

    def request(self, label, angle, boot, cid):
        command = self._command_at(label, angle)
        return self.validate(dict(command, bootId=boot, commandId=cid))

    def _command_at(self, label, angle):
        command, lo, hi = self.profiles[label]
        if not finite(angle) or not 0 <= angle < 360:
            raise PoseRejected('invalid_measured_start_pose')
        if lo is not None and not lo <= angle <= hi:
            raise OutsideDemonstratedStartPose('outside_demonstrated_start_pose')
        motor, sign = ACTIONS[label]
        if motor == 4 and sign * (command['targetDegrees'] - angle) <= 0:
            raise PoseRejected('shoulder_target_direction_mismatch')
        return command

    def eligible_at(self, angle):
        labels = []
        for label in self.profiles:
            try:
                self._command_at(label, angle)
            except PoseRejected:
                continue
            labels.append(label)
        return labels


class GripperDispatchGate:
    """Pause between GETs, then let the capture process request its next frame."""

    def __init__(self, requested, paused, *, paused_at=None):
        self.requested, self.paused = requested, paused
        self.paused_at = paused_at

    def request_pause(self):
        if self.requested.is_set() or self.paused.is_set():
            raise ValueError('gripper_pause_already_pending')
        self.requested.set()

    def resume(self):
        self.requested.clear()

    def before_capture(self, stopping, until, *, check, clock=time.monotonic):
        check()
        if self.requested.is_set():
            # Single capture writer. Publish the time between captures before the
            # event lets the dispatch owner read it.
            if self.paused_at is not None:
                self.paused_at.value = clock()
            self.paused.set()
            try:
                while self.requested.is_set():
                    if clock() >= until or stopping.wait(.005):
                        return False
                    check()
            finally:
                if self.paused_at is not None:
                    self.paused_at.value = 0.
                self.paused.clear()
            check()
        return not stopping.is_set() and clock() < until


def usable(sample, boundary, now, max_age, max_skew):
    if not fresh_pair_after(sample, boundary, now):
        return False
    a, b = sample['extClock'], sample['nearClock']
    earliest = min(a['sourceEarliest'], b['sourceEarliest'])
    skew = max(a['sourceLatest']-b['sourceEarliest'], b['sourceLatest']-a['sourceEarliest'])
    return now-earliest <= max_age and skew <= max_skew


class DispatchObservationExpired(ValueError):
    pass


class VisualControl:
    def __init__(self, latest, max_age, max_skew, *, clock=time.monotonic, dispatch_reserve=0.):
        if not all(finite(x) and 0 < x <= .69 for x in (max_age, max_skew)):
            raise ValueError('invalid_visual_time_budget')
        if not finite(dispatch_reserve) or not 0 <= dispatch_reserve < max_age:
            raise ValueError('invalid_dispatch_visual_reserve')
        self.latest, self.age, self.skew, self.clock = latest, max_age, max_skew, clock
        self.dispatch_reserve = dispatch_reserve

    def require_dispatch_reserve(self, sample, now):
        earliest = min(sample[key]['sourceEarliest'] for key in ('extClock', 'nearClock'))
        remaining = earliest + self.age - now
        if remaining < self.dispatch_reserve:
            raise DispatchObservationExpired('insufficient_visual_time_before_submit')
        return remaining

    def decision(self, after):
        sample = self.latest()
        if sample is None or not usable(sample, after, self.clock(), self.age, self.skew):
            return 'hold'
        return sample['action']

    def admission(self, sample, after, *, candidate_boundary=None):
        now = self.clock()
        if not usable(sample, after, now, self.age, self.skew):
            return None
        if candidate_boundary is not None and sample.get('candidateVerifiedOffAt') != candidate_boundary:
            return None
        first = sample.get('previousPair')
        if (not usable(first, after, now, self.age, self.skew)
                or first['action'] != sample['action'] or not self._independent(first, sample)):
            return None
        return first, sample

    @staticmethod
    def _independent(first, sample):
        return (not sample.get('activeCommandId') and not first.get('activeCommandId')
                and sample.get('closeCommandId') == first.get('closeCommandId')
                and sample.get('candidateVerifiedOffAt') == first.get('candidateVerifiedOffAt')
                and all(first.get(k) == sample.get(k) for k in ('nearObservationMode', 'sideObservationMode'))
                and all(first[k] != sample[k] for k in ('frameId','nearFrameId'))
                and all(first[k]['sourceEarliest'] < sample[k]['sourceEarliest']
                        for k in ('extClock','nearClock')))

    def _check_dispatch_vote(self, sample, label, boundary, now, *, oldest=None):
        if (not isinstance(sample, dict) or sample.get('fault')
                or sample.get('modelAction',sample.get('action')) != label
                or (oldest is not None and sample['lastDissent'].get(label,0) > oldest)):
            raise ValueError('visual_start_changed')
        if not usable(sample,boundary,now,self.age,self.skew):
            # Diagnose age on this same snapshot, never use the wider test to admit a vote.
            if usable(sample,boundary,now,3.,self.skew):
                raise DispatchObservationExpired('dispatch_observation_expired')
            raise ValueError('visual_start_changed')
        if sample['action'] != label:
            raise ValueError('visual_start_changed')

    def wait_for_fresh_admission(self, label, boundary, *, sleep, candidate_boundary=None):
        """A reserved request can proceed only if two new pairs still select it."""
        deadline = self.clock() + 3.
        while self.clock() < deadline:
            sample = self.latest()
            if sample and sample.get('fault'):
                raise ValueError('camera_stopped_during_admission_refresh')
            pairs = self.admission(sample, boundary, candidate_boundary=candidate_boundary)
            if pairs:
                if sample['action'] != label:
                    raise ValueError('model_choice_changed_during_admission_refresh')
                return pairs
            sleep(.02)
        raise ValueError('fresh_pair_timeout_during_admission_refresh')

    def dispatch_admission(self, label, boundary, verify_pose, *, synchronize=False,
                           gripper_gate=None, sleep=time.sleep, before_aligned_pose=None,
                           candidate_boundary=None, overlap_pose_with_capture=False):
        """Keep the last pose verification next to submit; optionally align it with a new vote."""
        if type(overlap_pose_with_capture) is not bool or (overlap_pose_with_capture and
                (gripper_gate is None or gripper_gate.paused_at is None)):
            raise ValueError('overlapping_pose_requires_timestamped_gripper_gate')

        def checked_pose_time():
            began = self.clock()
            _, received = verify_pose()
            if not finite(received) or not began <= received <= self.clock():
                raise ValueError('final_pose_receipt_time_unverified')
            return received

        clocks = ('extClock', 'nearClock')
        reuse_pose = False
        if synchronize or gripper_gate is not None:
            initial = self.latest()
            started = self.clock()
            self._check_dispatch_vote(initial,label,boundary,started)
            oldest = min(initial[k]['sourceEarliest'] for k in clocks)
            if gripper_gate is not None:
                gripper_gate.request_pause()
            if overlap_pose_with_capture:
                # Finish the in-flight camera capture and the final OFF GET concurrently.
                # If the capture is still running on return, verify OFF again once paused.
                received = checked_pose_time()
                reuse_pose = gripper_gate.paused.is_set() and before_aligned_pose is None
            # Wait with all outputs OFF, ahead of the final device read. Never extend an
            # active feedback deadline to compensate for device, camera or disk latency.
            while self.clock() < started + self.age:
                if overlap_pose_with_capture:
                    # Read the mailbox *after* the event. The capture writer has then
                    # published its last vote and cannot issue another GET until ACK.
                    paused = gripper_gate.paused.is_set()
                sample = self.latest()
                self._check_dispatch_vote(sample,label,boundary,self.clock(),oldest=oldest)
                if gripper_gate is None:
                    ready = (all(sample[k]['sourceEarliest'] > initial[k]['sourceEarliest'] for k in clocks)
                             and all(sample[k] != initial[k] for k in ('frameId', 'nearFrameId')))
                else:
                    ready = paused if overlap_pose_with_capture else gripper_gate.paused.is_set()
                pairs = self.admission(sample, boundary, candidate_boundary=candidate_boundary) if ready else None
                if pairs:
                    if overlap_pose_with_capture:
                        paused_at = gripper_gate.paused_at.value
                        if not finite(paused_at) or not started <= paused_at <= self.clock():
                            raise ValueError('gripper_pause_time_unverified')
                        reuse_pose = reuse_pose and paused_at <= received
                    if before_aligned_pose is not None:
                        before_aligned_pose(pairs)
                    break
                reuse_pose = False
                sleep(.01)
            else:
                raise ValueError('final_admission_expired')
        if not reuse_pose:
            if overlap_pose_with_capture:
                checked_pose_time()
            else:
                verify_pose()
        current = self.latest()
        now = self.clock()
        aligned = synchronize or gripper_gate is not None
        first = current.get('previousPair') if isinstance(current,dict) else None
        if (not usable(first,boundary,now,3.,self.skew) or not usable(current,boundary,now,3.,self.skew)
                or not self._independent(first,current)
                or (candidate_boundary is not None and current.get('candidateVerifiedOffAt') != candidate_boundary)
                or first['action'] != label or first.get('fault')
                or (gripper_gate is not None and not gripper_gate.paused.is_set())
                or (aligned and any(current[k]['sourceEarliest'] < sample[k]['sourceEarliest'] for k in clocks))):
            raise ValueError('visual_start_changed')
        self._check_dispatch_vote(current,label,boundary,now,oldest=oldest if aligned else None)
        self._check_dispatch_vote(first,label,boundary,now)
        if self.dispatch_reserve:
            self.require_dispatch_reserve(current, now)
        return first,current

    def feedback(self, label, boundary, trace=None, *, admitted_pair=None):
        # Only new evidence can sustain the current command. While the first
        # post-ack pair is in flight the last admitted OFF pair expires normally.
        last = self.latest() if admitted_pair is None else admitted_pair
        if not usable(last, boundary, self.clock(), self.age, self.skew) or last['action'] != label:
            raise ValueError('visual_start_changed')
        admitted = min(last[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
        deadline = admitted + self.age
        def check(request, acknowledged):
            nonlocal deadline
            sample = self.latest()
            now = self.clock()
            outcome, reason = 'continue', 'awaiting_post_ack_pair'
            if now >= deadline or sample is None or sample.get('fault'):
                outcome, reason = 'cancel', 'observation_expired_or_camera_stopped'
            elif sample['lastDissent'].get(label, 0) > admitted:
                outcome, reason = 'cancel', 'visual_dissent_latched'
            elif usable(sample, acknowledged, now, self.age, self.skew):
                if sample['action'] != label:
                    outcome, reason = 'cancel', 'visual_choice_changed'
                else:
                    reason = 'same_action'
                    deadline = min(sample[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + self.age
            elif all(sample[k]['sourceEarliest'] > acknowledged for k in ('extClock', 'nearClock')):
                outcome, reason = 'cancel', 'unusable_pair'
            if trace is not None:
                holds = {}
                if sample and 'lastUnsafeHold' in sample:
                    holds['unsafeHoldSinceAdmission'] = sample['lastUnsafeHold'] > admitted
                trace.append(dict(at=now, acknowledged=acknowledged, decision=outcome, reason=reason,
                                  **holds,
                                  postAckPair=usable(sample, acknowledged, now, self.age, self.skew),
                                  activeCommandId=(sample or {}).get('activeCommandId'),
                                  activeAcknowledgedAt=(sample or {}).get('activeAcknowledgedAt'),
                                  frames=[(sample or {}).get(k) for k in ('frameId', 'nearFrameId')],
                                  modelAction=(sample or {}).get('policyAction',
                                      (sample or {}).get('modelAction', (sample or {}).get('action'))),
                                  effectiveAction=(sample or {}).get('action'),
                                  modelReason=(sample or {}).get('reason')))
            return outcome
        return check


def intentional_stop(result, label, last, *, active_context):
    """A confirmed cancel alone says nothing about why the operator loop stopped."""
    if not last or result.get('failedReadStage') not in (None, 'terminal_outputs'):
        return False
    if (last.get('decision') != 'cancel' or not last.get('postAckPair')
            or last.get('reason') not in ('visual_choice_changed', 'visual_dissent_latched')
            or last.get('unsafeHoldSinceAdmission')):
        return False
    if active_context and (last.get('activeCommandId') != result['commandId']
            or last.get('activeAcknowledgedAt') != result['action']['startHostBounds']['latest']
            or last.get('unsafeHoldSinceAdmission') is not False):
        return False
    action = last['effectiveAction']
    if action != last['modelAction']:
        return False
    if label == 'gripper/close':
        return active_context and action == 'hold' and last['modelReason'] == 'close_stop_held_geometry_observed'
    return (action in ACTIONS and action != label
            or active_context and action == 'hold' and last['modelReason'] == 'learned_step_observed')


def shoulder_drive_limit(request, evidence):
    """Match MotorControl::percentToSpeed on the verified HTTP preflight."""
    if (not isinstance(evidence, dict) or evidence.get('verified') is not True
            or evidence.get('schemaVersion') != 'motionbrain.m4_preflight.v1'
            or evidence.get('request') != request):
        raise ValueError('shoulder_drive_limit_unverified')
    try:
        receipt = evidence['fullStatusReceipt']
        speed = receipt['json']['shoulderAngle']['motorDefaultSpeed']
        if (receipt['status'] == 200 and type(speed) is int and 1 <= speed <= 255
                and speed * request['percent'] >= 100):
            return speed * request['percent'] // 100
    except (KeyError, TypeError):
        pass
    raise ValueError('shoulder_drive_limit_unverified')


def transition_output(result, label, request, cursor, previous):
    """Check the executor's selected driver writes before consuming a visual action."""
    action = result['action']
    rec = action['record']
    writes = action['outputLog']['entries']
    start, end = action['startHostBounds'], action['outputOffHostBounds']
    bounds = action['outputSequenceBounds']
    if (result['commandId'] != request['commandId'] or action['request'] != request or result.get('replayed')
            or not start['clockId'] or start['clockId'] != end['clockId']
            or not start['latest'] <= end['latest'] or not finite(end['latest'])
            or bounds['first'] != writes[0]['sequence'] or bounds['last'] != writes[-1]['sequence']
            or previous and (previous['clock'] != start['clockId'] or previous['last']+1 != bounds['first']
                             or previous['ordinal']+1 != rec['ordinal'])):
        raise ValueError('discontinuous_action_output')
    motor, sign = ACTIONS[label]
    limit = abs(request['pwm'])
    if motor == 4:
        limit = (shoulder_drive_limit(request, result.get('m4PreflightEvidence')) if cursor is not None
                 else round(255 * request['percent'] / 100))
    driven = [e for e in writes if e['pwm']]
    if (not driven or any(e['motor'] != motor or not 0 < sign * e['pwm'] <= limit
                          or (e['atMs'] - rec['startedAtMs']) % 2**32 >= request['durationMs'] for e in driven)
            or request['kind'] == 'pulse' and writes[:len(driven)] != driven
            or writes[-1]['pwm'] != 0):
        raise ValueError('unverified_action_drive')
    # The HTTP IdlePose has a verified five-axis cursor. A simulation port
    # can attest only to the outputs actually emitted by that port.
    if cursor is not None and (bounds['first'] != cursor+1 or len(writes) < 6
            or [e['motor'] for e in writes[-5:]] != [1, 2, 3, 4, 5]
            or any(e['reason'] != 'forced_off' or e['pwm'] for e in writes[-5:])):
        raise ValueError('unverified_five_axis_stop')
    last_drive = max(i for i, e in enumerate(writes) if e['pwm'])
    first_zero = next((e for e in writes[last_drive+1:] if e['motor'] == motor), None)
    # Only the dedicated close contract considers a timed-out pulse. The
    # caller still checks the close receipt and forbids ordinary timeouts.
    close_timeout = label == 'gripper/close' and rec['state'] == 'timed_out'
    if (not first_zero or (first_zero['atMs'] - rec['startedAtMs']) % 2**32 >
            request['durationMs'] + int(close_timeout)):
        raise ValueError('action_cutoff_late')
    if rec['overrunMs'] and not close_timeout:
        raise ValueError('action_stop_late')
    return dict(clock=start['clockId'], last=bounds['last'], ordinal=rec['ordinal'], off=end['latest'])


def run_actions(control, catalog, executor, boot, off_pose, max_actions, record, *, sleep=time.sleep,
                on_active=None, sync_dispatch=False, gripper_gate=None, side_stop=None, finish_after=None,
                lookup_worker=None, refresh_expired_dispatch=False, on_off_pose=None, terminal_pick=False,
                recover_cancel_reads=False, overlap_pose_with_capture=False):
    """One owner at a time. Each dispatch needs two independent pairs after OFF."""
    close_id = None
    lift = 'elbow/up' if not terminal_pick and finish_after == 'elbow/up' else 'shoulder/up'
    cancelled = set()
    previous = None
    for index in range(max_actions):
        starting_angle, boundary = off_pose()
        if previous and (not finite(boundary) or boundary < previous['off']):
            return 'stale_off_confirmation'
        candidate_menu = None
        if on_off_pose is not None:
            candidate_menu = catalog.eligible_at(starting_angle)
            on_off_pose(candidate_menu, boundary)
        deadline = control.clock() + 3
        while control.clock() < deadline:
            sample = control.latest()
            if sample and sample.get('fault'):
                return 'camera_stopped'
            if (usable(sample, boundary, control.clock(), control.age, control.skew)
                    and (on_off_pose is None or sample.get('candidateVerifiedOffAt') == boundary)):
                label = sample['action']
                if label not in catalog.profiles:
                    return 'hold_or_uncommissioned'
                if label in cancelled:
                    return 'cancelled_action_reselected'
                if terminal_pick or close_id is not None:
                    expected = 'gripper/close' if close_id is None else lift
                    if label != expected or sample.get('closeCommandId') != close_id:
                        return 'terminal_pick_context_mismatch'
                admission = control.admission(sample, boundary)
                if admission:
                    break
            sleep(.02)
        else:
            return 'fresh_pair_timeout'
        _, lo, hi = catalog.profiles[label]
        pose_checks = []

        def read_start_pose():
            if overlap_pose_with_capture:
                query_started = control.clock()
            angle, proved_at = off_pose()
            pose_checks.append(dict(shoulderDeg=angle, offConfirmedAt=proved_at))
            if overlap_pose_with_capture:
                pose_checks[-1]['queryStartedAt'] = query_started
            return angle, proved_at

        def pair_ids(pairs):
            return [[x['frameId'], x['nearFrameId']] for x in (pairs or ())]

        angle, _ = read_start_pose()
        cid = getattr(catalog, 'measurement_id', None) or uuid.uuid4().hex
        try:
            request = catalog.request(label, angle, boot, cid)
        except PoseRejected as exc:
            record(dict(schemaVersion=ACTION_RESULT_SCHEMA, commandId=cid, executionState='not_sent',
                        reason=str(exc), dispatchAttempted=False,
                        automaticRetry=False, physicalArrivalVerified=False, trainingEligible=False,
                        observedRunningPairs=0, motionFeedback=[], actionLabel=label, offConfirmedAt=boundary,
                        admissionPairs=pair_ids(admission), shoulderRangeDeg=[lo, hi] if lo is not None else None,
                        candidateShoulderDeg=starting_angle, startPoseChecks=pose_checks))
            return str(exc)
        executor.propose(request)
        feedback = None
        trace = []
        gate_timing = {}
        final_boundary = boundary

        def guard(req):
            nonlocal feedback, admission, final_boundary, candidate_menu
            if req['kind'] == 'shoulder' and getattr(off_pose, 'cursor', None) is not None:
                shoulder_drive_limit(req, getattr(executor.port, 'm4_preflight_evidence', None))
            def verify_pose():
                angle, proved_at = read_start_pose()
                if catalog.request(label, angle, boot, cid) != req:
                    raise ValueError('pose_or_profile_changed')
                return angle, proved_at

            def verify_dispatch_pose():
                angle, proved_at = verify_pose()
                if candidate_menu is not None and candidate_menu != catalog.eligible_at(angle):
                    raise ValueError('pose_candidate_menu_changed')
                return angle, proved_at

            def check_admission():
                def remember_aligned_pose(pairs):
                    gate_timing.setdefault('alignedPoseAdmissions', []).append(pair_ids(pairs))

                candidate_boundary = final_boundary if on_off_pose is not None else None
                checked = control.dispatch_admission(label, final_boundary, verify_dispatch_pose,
                    synchronize=sync_dispatch, gripper_gate=gripper_gate, sleep=sleep,
                    before_aligned_pose=None if overlap_pose_with_capture else remember_aligned_pose,
                    candidate_boundary=candidate_boundary, overlap_pose_with_capture=overlap_pose_with_capture)
                if overlap_pose_with_capture:
                    gate_timing['gripperPausedAt'] = gripper_gate.paused_at.value
                    remember_aligned_pose(checked)
                if side_stop:
                    veto = side_stop.check(label, final_boundary, admission=True)
                    if veto:
                        trace.append(dict(sideStop=veto))
                        raise ValueError('side_stop_before_submit')
                    latest = control.latest()
                    if (not control.admission(latest, final_boundary, candidate_boundary=candidate_boundary)
                            or latest['action'] != label
                            or not side_stop.covers(latest['frameId'])
                            or latest['lastDissent'].get(label, 0) > min(
                                checked[1][key]['sourceEarliest'] for key in ('extClock', 'nearClock'))):
                        raise ValueError('side_check_outlasted_admission')
                    checked = latest['previousPair'], latest
                if (terminal_pick or close_id is not None) and any(
                        pair.get('closeCommandId') != close_id for pair in checked):
                    raise ValueError('terminal_pick_context_changed')
                if control.dispatch_reserve:
                    gate_timing['dispatchVisualRemainingMs'] = 1000 * control.require_dispatch_reserve(
                        checked[1], control.clock())
                return checked
            try:
                admission = check_admission()
            except ValueError as exc:
                if not refresh_expired_dispatch or not isinstance(exc,DispatchObservationExpired):
                    gate_timing['finalAdmissionError'] = str(exc)
                    raise
                if gripper_gate is not None:
                    gripper_gate.resume()
                refresh = gate_timing['dispatchRefresh'] = {
                    'expiredPairs': [[x[k] for k in ('frameId','nearFrameId')] for x in admission]}
                admission = None
                try:
                    angle, final_boundary = verify_pose()
                    if on_off_pose is not None:
                        candidate_menu = catalog.eligible_at(angle)
                        on_off_pose(candidate_menu, final_boundary)
                    refresh['offConfirmedAt'] = final_boundary
                    fresh = control.wait_for_fresh_admission(label, final_boundary, sleep=sleep,
                        candidate_boundary=final_boundary if on_off_pose is not None else None)
                    refresh['pairs'] = [[x[k] for k in ('frameId','nearFrameId')] for x in fresh]
                    admission = check_admission()
                except ValueError as retry_error:
                    refresh['reason'] = str(retry_error)
                    raise
            if gripper_gate is not None:
                gate_timing['gripperPauseConfirmedAt'] = control.clock()
            feedback = control.feedback(label, final_boundary, trace, admitted_pair=admission[1])

        published = False
        def during(req, ack):
            nonlocal published
            if on_active is not None and not published:
                on_active(req, admission[1], ack)
                published = True
            if gripper_gate is not None and 'gripperReleaseAfterAckAt' not in gate_timing:
                gate_timing['gripperReleaseAfterAckAt'] = control.clock()
                gripper_gate.resume()
            if side_stop:
                veto = side_stop.check(label, ack)
                if veto:
                    trace.append(dict(sideStop=veto, at=control.clock(), acknowledged=ack))
                    return 'cancel'
            return feedback(req, ack)
        try:
            result = executor.confirm(cid, confirmed_request=request, dispatch_guard=guard,
                                      motion_feedback=during, lookup_worker=lookup_worker,
                                      recover_cancel_reads=recover_cancel_reads)
        finally:
            if gripper_gate is not None:
                gripper_gate.resume()
            if published:
                on_active(None, None, None)
        if side_stop and result['executionState'] == 'known_terminal' and not any('sideStop' in r for r in trace):
            # Drain observations through OFF. A late veto stops the episode without another device write.
            ack = result['action']['startHostBounds']['latest']
            off = result['action']['outputOffHostBounds']['latest']
            until = control.clock() + control.age
            while control.clock() < until:
                veto = side_stop.check(label, ack)
                if veto:
                    trace.append(dict(sideStop=veto, terminalAlreadyObserved=True))
                    break
                if side_stop.last_source is not None and side_stop.last_source > off:
                    break
                sleep(.01)
            else:
                trace.append(dict(sideStop=dict(reason='side_frames_missing_at_off'), terminalAlreadyObserved=True))
        unique_pairs = {tuple(row['frames']) for row in trace if row.get('postAckPair')}
        closing = label == 'gripper/close' and (terminal_pick or on_active is not None)
        confirmed = result.get('cancelConfirmed') is True
        known = result['executionState'] == 'known_terminal'
        intentional = known and confirmed and intentional_stop(
            result, label, trace[-1] if trace else None, active_context=on_active is not None)
        if known and (result['action']['record']['state'] == 'completed' or intentional
                      or closing and terminal_pick and result['action']['record']['state'] == 'timed_out'):
            cursor = getattr(off_pose, 'cursor', None)
            if cursor is not None:
                gate_timing['transitionOffSequence'] = cursor
            try:
                previous = transition_output(result, label, request, cursor, previous)
            except (KeyError, IndexError, TypeError, ValueError) as exc:
                gate_timing['transitionOutputError'] = str(exc) if isinstance(exc, ValueError) else 'missing_evidence'
        if known and closing:
            from learning.relative_response_policy import closed_by_controller
            if (result.get('commandId') != cid or result['action'].get('request') != request
                    or not closed_by_controller(result) or confirmed and not intentional
                    or 'transitionOutputError' in gate_timing
                    or not terminal_pick and result['action']['record']['state'] == 'timed_out'
                    or any('sideStop' in row for row in trace)):
                gate_timing['closeTransitionBlocked'] = True
        record(dict(result, observedRunningPairs=len(unique_pairs), motionFeedback=trace, actionLabel=label, offConfirmedAt=final_boundary,
                    admissionPairs=pair_ids(admission), shoulderRangeDeg=[lo, hi] if lo is not None else None,
                    startPoseChecks=pose_checks,
                    **gate_timing))
        if result['executionState'] != 'known_terminal':
            return result['executionState']
        terminal = result['action']['record']
        if result.get('cancelAttempted') and not result.get('cancelConfirmed'):
            return 'unowned_or_late_cancel'
        if any('sideStop' in row for row in trace):
            return 'side_stop'
        if 'transitionOutputError' in gate_timing and not closing:
            return 'action_output_unverified'
        if closing:
            # The timer reaching the end of a pulse proves output, not grip.
            # The next vote must use this receipt and fresh images after OFF.
            if not terminal_pick and terminal['state'] == 'timed_out':
                return 'device_stopped'
            if gate_timing.get('closeTransitionBlocked'):
                return 'terminal_pick_close_unverified'
            close_id = result['commandId']
            continue
        if terminal['state'] != 'completed' and not result.get('cancelConfirmed'):
            return 'device_stopped'
        if label == finish_after or close_id is not None:
            return 'lift_cancelled' if result.get('cancelConfirmed') else 'observe_after_lift'
        if confirmed and index + 1 < max_actions:
            if not intentional:
                return 'action_cancelled'
            cancelled.add(label)
    return 'action_budget'

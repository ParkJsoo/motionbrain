"""Two-view visual imitation and bounded, single-owner action switching."""
import time
import uuid
from copy import deepcopy
from dataclasses import dataclass, field
from typing import Callable, Optional

import numpy as np
from PIL import Image

from learning.action_execution import (AUTO_M4_PREFIX, FIELDS, SCHEMA as ACTION_RESULT_SCHEMA,
                                       canonical_request, finite, simulated_m4_pwm)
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
    def __init__(self, profiles, *, excluded=()):
        self.excluded = frozenset(excluded)
        if not self.excluded.issubset(profiles):
            raise ValueError('unknown_excluded_direction')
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
        if any(all(r[k] == v for k, v in self.profiles[label][0].items()) for label in self.excluded):
            raise PoseRejected('interrupted_approach_direction')
        if not any(all(r[k] == v for k,v in cmd.items()) for cmd, _, _ in self.profiles.values()):
            raise ValueError('action_outside_catalog')
        return r

    def command_id(self, label, nonce):
        if label == 'elbow/down' and getattr(self, 'sequence_mode', False) is True:
            return 'seq-m3-' + nonce
        return nonce

    def request(self, label, angle, boot, cid):
        command = self._command_at(label, angle)
        return self.validate(dict(command, bootId=boot, commandId=cid))

    def _command_at(self, label, angle):
        if label in self.excluded:
            raise PoseRejected('interrupted_approach_direction')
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

    def __init__(self, requested, paused, *, paused_at=None, refreshing=None):
        self.requested, self.paused = requested, paused
        self.paused_at = paused_at
        self.refreshing = refreshing

    def request_pause(self):
        if self.requested.is_set() or self.paused.is_set():
            raise ValueError('gripper_pause_already_pending')
        self.requested.set()

    def resume(self):
        self.requested.clear()

    def before_capture(self, stopping, until, *, check, clock=time.monotonic):
        check()
        # During an OFF refresh the owner polls published votes every 20 ms.
        # Give it one poll before starting another blocking camera request.
        if self.refreshing is not None and self.refreshing.is_set() and not stopping.is_set():
            deadline = min(until, clock() + .025)
            while not self.requested.is_set():
                left = deadline - clock()
                if left <= 0 or stopping.wait(min(.002, left)):
                    break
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


def settled_after_off(off, motor):
    """이 시각 뒤의 새 관측으로 정착 여부를 확인한다. 대기만으로 정지를 판정하지 않는다."""
    if motor == 4:
        from learning.postclose_cycle import M4_SETTLE_SECONDS
        return off + M4_SETTLE_SECONDS
    return off + .6


def _separate_exposures(first, second):
    return all(first[k]['sourceLatest'] < second[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))


class _MotionPairs:
    """같은 쌍을 재조회할 수 있지만 한쪽 영상이나 시각을 바꿔 기한을 연장할 수 없다."""
    ids = ('frameId', 'nearFrameId')
    views = ('extClock', 'nearClock')
    fields = (*ids, *views, 'decidedAt', 'action', 'modelAction', 'policyAction', 'motionDecision',
              'modelDecision', 'reason', 'features', 'candidateVerifiedOffAt', 'activeCommandId',
              'activeAcknowledgedAt', 'unsafeMotionCommandId', 'supervisedMotor', 'lastUnsafeHold', 'fault')

    def __init__(self, admitted, sequence_v2):
        self.sequence_v2 = sequence_v2
        self.used = {(k, row.get(k)) for row in (admitted, admitted.get('previousPair') or {})
                     for k in self.ids}
        self.latest = tuple(admitted[k]['sourceLatest'] for k in self.views)
        self.previous = None

    def accepts(self, sample, now):
        ids = tuple(sample.get(k) for k in self.ids)
        if not all(isinstance(v, str) and v for v in ids):
            return False
        times = tuple((sample[k]['sourceEarliest'], sample[k]['sourceLatest'], sample[k]['availableAt'])
                      for k in self.views)
        decided = sample.get('decidedAt', max(t[2] for t in times))
        if not finite(decided) or not max(t[2] for t in times) <= decided <= now:
            return False
        # 이전 쌍은 M4 시동 재검토에 함께 사용한다. 그보다 앞선 이력이나 원본 영상은 복사하지 않는다.
        vote, before = ({k: row[k] for k in self.fields if k in row}
                        for row in (sample, sample.get('previousPair') or {}))
        current = vote, before
        if self.previous == current:
            return True
        if (any(key in self.used for key in zip(self.ids, ids))
                or any(t[0] <= last for t, last in zip(times, self.latest))):
            return False
        # 조회 사이에 여러 쌍이 도착할 수 있다. 이미 본 영상이 축약본에 다시 나오면 같은 판정이어야 한다.
        if self.previous and any((k, before.get(k)) in self.used for k in self.ids if k in before):
            previous = self.previous[0]
            # V1의 축약본은 이전 영상의 추적 방식만 보존한다.
            if not self.sequence_v2 and 'sideTracking' in (previous.get('features') or {}):
                mode = previous['features']['sideTracking']
                if (before.get('features') or {}).get('sideTracking') != mode:
                    return False
                if before['features'] == dict(sideTracking=mode):
                    previous = dict(previous, features=before['features'])
            if (any(before.get(k) != previous[k] for k in self.ids)
                    or any(previous.get(k) != value for k, value in before.items())):
                return False
        elif self.previous and before and self.sequence_v2 and vote['action'] == 'shoulder/down':
            # 첫 조회 이후 새로 쌓인 정지 쌍만 M4의 추가 검토 근거로 쓴다.
            if not fresh_pair_after(before, 0, now) or not _separate_exposures(self.previous[0], before):
                return False
        self.used.update(zip(self.ids, ids))
        self.latest = tuple(t[1] for t in times)
        self.previous = deepcopy(current)
        return True


class DispatchObservationExpired(ValueError):
    pass


SCENE_WAIT_SECONDS = 3.


class VisualControl:
    def __init__(self, latest, max_age, max_skew, *, clock=time.monotonic, dispatch_reserve=0.):
        if not all(finite(x) and 0 < x <= .69 for x in (max_age, max_skew)):
            raise ValueError('invalid_visual_time_budget')
        if not finite(dispatch_reserve) or not 0 <= dispatch_reserve < max_age:
            raise ValueError('invalid_dispatch_visual_reserve')
        self.latest, self.age, self.skew, self.clock = latest, max_age, max_skew, clock
        self.dispatch_reserve = dispatch_reserve
        self.capture_deadline = None

    def reserve_settled_capture(self, request):
        """촬영 기한 안에 명령 기한과 정착·관측 시간을 남긴다."""
        until = self.capture_deadline.value
        remaining = until - self.clock()
        required = settled_after_off(request['durationMs']/1000, request['motor']) + SCENE_WAIT_SECONDS
        if not finite(remaining) or remaining <= required:
            raise ValueError('insufficient_settled_capture_time')
        return until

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
                and (first.get('features') or {}).get('sideTracking') == (sample.get('features') or {}).get('sideTracking')
                and all(first[k] != sample[k] for k in ('frameId','nearFrameId'))
                and _separate_exposures(first, sample))

    def _check_dispatch_vote(self, sample, label, boundary, now, *, oldest=None):
        if (not isinstance(sample, dict) or sample.get('fault')
                or sample.get('modelAction',sample.get('action')) != label
                or (oldest is not None and sample['lastDissent'].get(label,0) > oldest)):
            # 두 영상이 유효한 상태에서 모델이 보류한 경우만 연결 종료 판단과 구분한다.
            # 명령 전송은 다른 시작 장면 불일치와 똑같이 차단한다.
            if (isinstance(sample, dict) and not sample.get('fault') and not sample.get('activeCommandId')
                    and sample.get('modelAction') == sample.get('action') == 'hold'
                    and sample.get('features') and usable(sample, boundary, now, self.age, self.skew)):
                raise ValueError('visual_start_changed_model_hold')
            raise ValueError('visual_start_changed')
        if not usable(sample,boundary,now,self.age,self.skew):
            # Diagnose age on this same snapshot, never use the wider test to admit a vote.
            if usable(sample,boundary,now,3.,self.skew):
                raise DispatchObservationExpired('dispatch_observation_expired')
            raise ValueError('visual_start_changed')
        if sample['action'] != label:
            raise ValueError('visual_start_changed')

    def wait_for_fresh_admission(self, label, boundary, *, sleep, candidate_boundary=None,
                                 deadline=None, waiting_since=None):
        """A reserved request can proceed only if two new pairs still select it."""
        if deadline is None:
            deadline = self.clock() + 3.
        while self.clock() < deadline:
            sample = self.latest()
            if sample and sample.get('fault'):
                raise ValueError('camera_stopped_during_admission_refresh')
            if waiting_since is not None and sample and (
                    sample['lastDissent'].get(label, 0) > waiting_since
                    or (min(sample[k]['sourceEarliest'] for k in ('extClock','nearClock')) > waiting_since
                        and (sample.get('action') != label or sample.get('modelAction', label) != label))):
                raise ValueError('model_choice_changed_during_admission_refresh')
            pairs = self.admission(sample, boundary, candidate_boundary=candidate_boundary)
            if pairs:
                if sample['action'] != label:
                    raise ValueError('model_choice_changed_during_admission_refresh')
                # Keep capture running while OFF if this pair already lacks the
                # reserve. The final pose and post-pause checks still run in full.
                if self.dispatch_reserve:
                    try:
                        self.require_dispatch_reserve(sample, self.clock())
                    except DispatchObservationExpired:
                        if waiting_since is None:
                            waiting_since = min(sample[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
                        sleep(.01)
                        continue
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
                if ready and overlap_pose_with_capture:
                    paused_at = gripper_gate.paused_at.value
                    if not finite(paused_at) or not started <= paused_at <= self.clock():
                        raise ValueError('gripper_pause_time_unverified')
                    reuse_pose = reuse_pose and paused_at <= received
                    # A paused writer cannot replace an expired first vote. Diagnose
                    # it now, while the second vote still has its dispatch reserve.
                    if not pairs and gripper_gate.refreshing is not None and gripper_gate.refreshing.is_set():
                        self._check_dispatch_vote(sample.get('previousPair'), label, boundary, self.clock())
                if pairs:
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

    def _quiet_shoulder_pair(self, start, sample, acknowledged, now, available_by, *, table=False):
        """같은 M4 명령의 독립된 두 쌍이 시작 장면과 모두 일치할 때만 추가 관찰한다."""
        from learning.sequence_approach import alignment_stable
        first = sample.get('previousPair')
        if (not usable(first, acknowledged, now, self.age, self.skew) or first.get('fault')
                or not finite(sample.get('decidedAt')) or sample['decidedAt'] > available_by
                or any(p[k]['availableAt'] > sample['decidedAt']
                       for p in (first, sample) for k in ('extClock', 'nearClock'))
                or first.get('activeCommandId') != sample['activeCommandId']
                or first.get('activeAcknowledgedAt', acknowledged) != acknowledged
                or first.get('modelAction', 'shoulder/down') != 'shoulder/down'
                or first.get('motionDecision', 'continue') != 'continue'
                or first.get('modelDecision', 'continue') != 'continue'
                or not finite(first.get('lastUnsafeHold', 0))
                or not 0 <= first.get('lastUnsafeHold', 0) <= min(start[k]['sourceEarliest'] for k in _MotionPairs.views)
                or first.get('unsafeMotionCommandId') is not None
                or first.get('supervisedMotor') is not None
                or any(first.get(k) == p.get(k) for k in _MotionPairs.ids
                       for p in (start, start.get('previousPair') or {}))
                or first.get('action') != 'shoulder/down'
                or first.get('reason') != 'visual_continue' or sample.get('reason') != 'visual_continue'
                or any(p.get('candidateVerifiedOffAt') != start.get('candidateVerifiedOffAt')
                       for p in (first, sample))
                or any(not first.get(k) or not sample.get(k) or first[k] == sample[k]
                       for k in ('frameId', 'nearFrameId'))
                or not _separate_exposures(first, sample)):
            return False
        pairs = ((start, first), (start, sample), (first, sample))
        if table:
            from learning.table_onset import still
            return (all((p.get('features') or {}).get('rawNear') and not p.get('unsafeMotionCommandId')
                        for p in (start, first, sample))
                    and all(still(a.get('features'), b.get('features'))
                            for a, b in pairs))
        return all(alignment_stable(a.get('features'), b.get('features')) for a, b in pairs)

    def feedback(self, label, boundary, trace=None, *, admitted_pair=None, sequence_v2=False,
                 near_review_ms=None, shoulder_timing=None, lateral_review_at=None, edge_review=False,
                 m3_agreement=False, active_context=False):
        # Only new evidence can sustain the current command. While the first
        # post-ack pair is in flight the last admitted OFF pair expires normally.
        last = self.latest() if admitted_pair is None else admitted_pair
        if not usable(last, boundary, self.clock(), self.age, self.skew) or last['action'] != label:
            raise ValueError('visual_start_changed')
        admitted = min(last[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
        deadline = admitted + self.age
        running = _MotionPairs(last, sequence_v2) if sequence_v2 or active_context else None
        if sequence_v2:
            from learning.sequence_approach import PLANNED
        # 전송 전 최종 검사 시각을 기준으로 응답 지연도 추가 관찰 예산에서 뺀다.
        extend_until = None
        extended = False
        observed_by_review = False
        if sequence_v2 and label == 'shoulder/down' and shoulder_timing:
            extend_until = self.clock() + (shoulder_timing['cutoffMs']-shoulder_timing['stopReserveMs'])/1000
        def check(request, acknowledged):
            nonlocal deadline, extended, observed_by_review
            sample = self.latest()
            now = self.clock()
            post_ack = usable(sample, acknowledged, now, self.age, self.skew)
            outcome, reason = 'continue', 'awaiting_post_ack_pair'
            wake = None
            review_at = None if near_review_ms is None else acknowledged + near_review_ms/1000
            if lateral_review_at is not None:
                review_at = lateral_review_at
            if extend_until is not None:
                review_at = min(review_at, extend_until)
                if now < review_at:
                    wake = review_at
            if now >= deadline or sample is None or sample.get('fault'):
                outcome, reason = 'cancel', 'observation_expired_or_camera_stopped'
            elif (edge_review or m3_agreement) and now > review_at and not observed_by_review:
                # 늦게 깨어난 경우 첫 관측으로 이미 지난 검토 기한을 복구하지 않는다.
                outcome = 'cancel'
                reason = 'near_descent_observation_missing' if m3_agreement else 'clearance_observation_missing'
            elif running and not post_ack and running.previous is not None:
                outcome, reason = 'cancel', 'unusable_pair'
            elif running and post_ack and (
                    sample.get('activeCommandId') != request['commandId']
                    or sample.get('activeAcknowledgedAt') != acknowledged
                    or not finite(sample.get('lastUnsafeHold')) or not 0 <= sample['lastUnsafeHold'] <= admitted
                    or sample.get('unsafeMotionCommandId') is not None or sample.get('supervisedMotor') is not None
                    or sample.get('modelAction') != sample['action']
                    or sample.get('policyAction', sample['action']) != sample['action']
                    or sample.get('modelDecision', sample.get('motionDecision')) != sample.get('motionDecision')
                    or not sequence_v2 and 'motionDecision' in sample and not (
                        sample['motionDecision'] == 'continue' and sample['action'] == label
                        or sample['motionDecision'] == 'stop' and label == 'gripper/close'
                        and sample['action'] == 'hold' and sample.get('reason') == 'close_stop_held_geometry_observed')
                    or not running.accepts(sample, now)):
                outcome, reason = 'cancel', 'unsafe_or_unbound_motion'
            elif sequence_v2 and post_ack:
                if (sample.get('motionDecision') == 'planned_stop' and sample.get('reason') in PLANNED
                      and sample['action'] == sample.get('modelAction') == 'hold'):
                    outcome, reason = 'planned_stop', sample['reason']
                elif (sample.get('motionDecision') != 'continue' or sample['action'] != label
                      or sample.get('modelAction') != label or sample['lastDissent'].get(label, 0) > admitted):
                    outcome, reason = 'cancel', 'visual_dissent_latched'
                elif review_at is not None and now >= review_at:
                    # 첫 검토 시점 이후에 도착한 쌍으로 뒤늦게 연장을 시작하지 않는다.
                    limit = (min(extend_until, acknowledged + shoulder_timing['quietReviewMs']/1000)
                             if extend_until is not None else None)
                    if (limit is not None and now < limit
                            and self._quiet_shoulder_pair(last, sample, acknowledged, now,
                                                          now if extended else review_at,
                                                          table=shoulder_timing.get('tableOnset', False))):
                        extended = True
                        reason = 'shoulder_onset_review'
                        wake = limit
                    else:
                        outcome = 'planned_stop'
                        reason = 'side_clearance_review' if label in ('elbow/up', 'wrist/up') else 'near_descent_review'
                        if lateral_review_at is not None:
                            reason = 'lateral_stop_review'
                else:
                    reason = 'visual_continue'
                if outcome != 'cancel':
                    observed_by_review = True
                    deadline = min(sample[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + self.age
            elif sample['lastDissent'].get(label, 0) > admitted:
                outcome, reason = 'cancel', 'visual_dissent_latched'
            elif post_ack:
                if sample['action'] != label:
                    outcome, reason = 'cancel', 'visual_choice_changed'
                else:
                    reason = 'same_action'
                    deadline = min(sample[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + self.age
            elif all(sample[k]['sourceEarliest'] > acknowledged for k in ('extClock', 'nearClock')):
                outcome, reason = 'cancel', 'unusable_pair'
            elif sequence_v2 and review_at is not None and now >= review_at:
                outcome = 'cancel'
                reason = ('clearance_observation_missing' if label in ('elbow/up', 'wrist/up')
                          else 'near_descent_observation_missing')
                if lateral_review_at is not None:
                    reason = 'lateral_observation_missing'
            if trace is not None:
                holds = {}
                if wake is not None and outcome == 'continue':
                    holds['shoulderReviewBy'] = wake
                if sample and 'lastUnsafeHold' in sample:
                    holds['unsafeHoldSinceAdmission'] = (not finite(sample['lastUnsafeHold'])
                                                         or not 0 <= sample['lastUnsafeHold'] <= admitted)
                trace.append(dict(at=now, acknowledged=acknowledged, decision=outcome, reason=reason,
                                  visualDeadline=deadline,
                                  **holds,
                                  postAckPair=post_ack,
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
                and (not request['commandId'].startswith(AUTO_M4_PREFIX)
                     or request['commandId'].startswith(f'{AUTO_M4_PREFIX}{speed:03d}-'))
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
                 else simulated_m4_pwm(request))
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


def _pair_ids(pairs):
    return [[x['frameId'], x['nearFrameId']] for x in (pairs or ())]


def _preemptive(catalog):
    return getattr(catalog, 'timings', {}).get('elbow/up', {}).get('preemptiveClearance') is True


def _clearance_pose(catalog, angles):
    from learning.postclose_cycle import M4_MIN_DELTA
    limit = .4 if getattr(catalog, 'standard_approach', False) is True else M4_MIN_DELTA
    return all(finite(a) and 0 < a < 360 for a in angles) and max(angles)-min(angles) <= limit


def _clearance_cursor(off_pose):
    cursor = getattr(off_pose, 'cursor', None)
    if type(cursor) is not int or not 0 <= cursor < 2**32:
        raise ValueError('invalid_preemptive_cursor')
    return cursor


def _visual_servo(catalog):
    return getattr(catalog, 'timings', {}).get('shoulder/down', {}).get('visualServo') is True


def stable_sequence_pair(catalog, first, second):
    from learning.sequence_approach import stable_pair
    if getattr(catalog, 'm3_agreement', False) is True:
        from learning.m3_agreement import stable_agreement
        return stable_agreement(first, second)
    if getattr(catalog, 'table_grip', False) is True:
        from learning.close_gate import verified_votes
        from learning.table_grip import stable
        if second.get('action') == 'gripper/close' and not verified_votes((first, second)):
            return False
        return (first.get('reason') == second.get('reason')
                and stable(first.get('features'), second.get('features'), second.get('reason')))
    timings = getattr(catalog, 'timings', {})
    from learning.joint_timing import ApproachGuards
    guards = ApproachGuards.read(timings)
    if (getattr(catalog, 'predictive_approach', False) is True
            and any(p.get('action') != 'hold' for p in (first, second))):
        from learning.approach_outcome import same_prediction
        if not same_prediction(first, second):
            return False
    if guards.round_trip:
        from learning.close_gate import stationary
        from learning.preemptive_clearance import UP, same_estimate, stable_support
        if not all(stationary(p) for p in (first, second)):
            return False
        if any(p.get('action') != 'hold' for p in (first, second)):
            return (all(p.get('action') == UP and p.get('reason') == 'clear_before_descent'
                        for p in (first, second))
                    and same_estimate(first, second)
                    and stable_support(first.get('features'), second.get('features')))
    if getattr(catalog, 'edge_clearance', False) is True:
        from learning.edge_clearance import stable
        return (first.get('reason') == second.get('reason')
                and stable(first.get('features'), second.get('features')))
    side = guards.side
    if side and first.get('reason') != second.get('reason'):
        return False
    if guards.servo:
        from learning.sequence_approach import LATERAL, alignment_stable
        if first['action'] not in (*LATERAL, 'elbow/down'):
            return alignment_stable(first.get('features'), second.get('features'))
    depth = any('nearReviewMs' in timings.get(label, {}) for label in ('wrist/down', 'shoulder/down'))
    return stable_pair(first, second, check_depth=depth, check_side=side)


@dataclass
class _VisualStep:
    """One command's images and checks. A refresh replaces images, never the command."""
    control: VisualControl
    catalog: Catalog
    off_pose: Callable
    sleep: Callable
    on_off_pose: Optional[Callable]
    on_active: Optional[Callable]
    gripper_gate: Optional[GripperDispatchGate]
    side_stop: object
    sync_dispatch: bool
    overlap_pose_with_capture: bool
    refresh_expired_dispatch: bool
    terminal_pick: bool
    close_id: Optional[str]

    pose_checks: list = field(default_factory=list, init=False)
    timing: dict = field(default_factory=dict, init=False)
    trace: list = field(default_factory=list, init=False)
    published: bool = field(default=False, init=False)
    menu: Optional[list] = field(default=None, init=False)
    close_pairs: Optional[tuple] = field(default=None, init=False)
    settled_at: Optional[float] = field(default=None, init=False)
    settled_pairs: Optional[tuple] = field(default=None, init=False)

    @property
    def sequence_v2(self):
        return getattr(self.catalog, 'sequence_v2', False) is True

    def _menu_at(self, angle):
        if getattr(self.catalog, 'regrip', False) is True:
            return self.catalog.menu(self.previous, angle)
        labels = self.catalog.eligible_at(angle)
        label = 'shoulder/down'
        if self.sequence_v2 and _visual_servo(self.catalog):
            prior = self.previous or {}
            if label in labels and prior.get('lastTarget') is not None:
                if self.catalog._command_at(label, angle)['targetDegrees'] >= prior['lastTarget']:
                    labels.remove(label)
            if prior.get('reentered'):
                labels = [k for k in labels if k != 'wrist/up']
            return labels
        second = getattr(self.catalog, 'timings', {}).get(label, {}).get('nextTargetDegrees')
        if not self.sequence_v2 or second is None:
            return labels
        # 첫 하강 전 M2 이격은 한 번만 가능하다. 각도만으로 두 번째 목표를 열지 않는다.
        prior = self.previous
        first = self.catalog.profiles[label][0]['targetDegrees']
        expected = first
        if prior and prior['label'] == label:
            if prior.get('depthTarget') != first:
                return []
            expected = second
        if label not in labels or self.catalog._command_at(label, angle)['targetDegrees'] != expected:
            return []
        return [label] if prior else labels

    def _publish_pose(self, angle, boundary):
        self.boundary = boundary
        if self.on_off_pose is not None:
            self.menu = self._menu_at(angle)
            if getattr(self.catalog, 'standard_approach', False) is True:
                self.on_off_pose(self.menu, boundary, angle=angle)
            elif getattr(self.catalog, 'regrip', False) is True and self.catalog.path is not None:
                from learning.regrip_path import motion_samples
                history = (self.previous or {}).get('alignmentHistory', self.catalog.history)
                self.on_off_pose(self.menu, boundary, alignment_history=motion_samples(history))
            else:
                self.on_off_pose(self.menu, boundary)

    def _v2_progress_error(self, pairs):
        from learning.sequence_approach import LATERAL, corrective_pair, observed_progress
        prior = self.previous
        if getattr(self.catalog, 'regrip', False) is True:
            if pairs[1]['action'] != 'hold' and pairs[1]['action'] not in self.menu:
                return 'grip_context_changed'
            return self.catalog.transition(prior, pairs, eligible=self.menu)
        if prior:
            if pairs[1]['unsafeMotionCommandId'] == prior['commandId']:
                return 'unsafe_motion_before_off'
            if prior.get('wristDescending') and pairs[1]['action'] == 'wrist/up':
                return 'wrist_reentry_reversed'
            band = getattr(self.catalog, 'brake_band', None)
            if band is not None and pairs[1]['action'] in LATERAL:
                last = prior['lastLateral']
                if last and pairs[1]['action'] != last['label']:
                    if last['correcting'] or not corrective_pair(last, pairs, band):
                        return 'lateral_correction_unverified'
                    # 다른 축을 거쳤다면 그 축의 실제 진행도 별도로 확인한다.
                    if prior['label'] in LATERAL:
                        return None
            if not all(observed_progress(prior['start'], p['features'], prior['label']) for p in pairs):
                return 'visual_progress_unverified'
            if getattr(self.catalog, 'edge_clearance', False) is True:
                from learning.edge_clearance import cleared
                if (not prior.get('edgePlanned') or not all(
                        cleared(prior['start'], p['features']) for p in pairs)):
                    return 'edge_clearance_unverified'
            if _visual_servo(self.catalog):
                from learning.visual_servo import transition_error
                return transition_error(prior, pairs, self.catalog.descent_limits)
            if prior.get('shoulderReentry'):
                from learning.sequence_approach import shoulder_reentry_gain
                if not all(shoulder_reentry_gain(prior['start'], p['features'], band, prior['wristSlope'],
                                                depth_step=prior.get('depthStep', False))
                           for p in pairs):
                    return 'shoulder_reentry_unverified'
            if prior.get('wristDescending') and prior['label'] == 'wrist/down':
                from learning.sequence_approach import wrist_descent_gain
                if not all(wrist_descent_gain(prior['start'], p['features']) for p in pairs):
                    return 'wrist_descent_unverified'
            if prior.get('sideClearance'):
                from learning.sequence_approach import side_progress
                if not all(side_progress(prior['start'], p['features']) for p in pairs):
                    return 'side_clearance_unverified'
                if prior['label'] == 'wrist/up':
                    from learning.sequence_approach import wrist_clearance_gain
                    if not all(wrist_clearance_gain(prior['start'], p['features'], prior['wristSlope'])
                               for p in pairs):
                        return 'wrist_clearance_unverified'
        return None

    def _stable_pair(self, first, second):
        return stable_sequence_pair(self.catalog, first, second)

    def _shoulder_after(self, angle):
        if self.sequence_v2 and self.previous and self.previous['label'] == 'shoulder/down':
            # 0.4° settle tolerance, one AS5600 step and displayed rounding.
            return self.previous['angle'] - angle > .4 + 360/4096 + .005
        return True

    def select(self, previous, cancelled, lift):
        """Return a stop reason or retain two independent observations after OFF."""
        self.previous = previous
        after = previous['off'] if previous else None
        grip = getattr(self.catalog, 'table_grip', False) is True
        if self.sequence_v2 and previous:
            after = settled_after_off(after, ACTIONS[previous['label']][0])
            self.sleep(max(0., after-self.control.clock()))
        self.starting_angle, boundary = self.off_pose()
        if not self._shoulder_after(self.starting_angle):
            if (getattr(self.catalog, 'timings', {}).get('shoulder/down', {}).get('tableOnset')
                    and finite(boundary) and boundary >= after):
                # 진전 미확인은 항상 종단이다. 후보를 비우고 정지 근거만 더 수집한다.
                self.on_off_pose([], boundary)
                from learning.table_onset import still
                deadline = self.control.clock() + 3
                while self.control.clock() < deadline:
                    sample = self.control.latest()
                    if sample and sample.get('fault'):
                        break
                    pairs = self.control.admission(sample, boundary, candidate_boundary=boundary)
                    if (pairs and all(p.get('action') == 'hold' and not p.get('closeCommandId')
                                      and p.get('candidateVerifiedOffAt') == boundary for p in pairs)
                            and still(*(p.get('features') for p in pairs))):
                        break
                    self.sleep(.02)
            return 'shoulder_progress_unverified'
        if previous and (not finite(boundary) or boundary < after):
            return 'stale_off_confirmation'
        self._publish_pose(self.starting_angle, boundary)
        if grip and (not self.menu or not self.catalog.regrip and self.catalog.label not in self.menu):
            return 'table_shoulder_pose_changed'
        control = self.control
        deadline = control.clock() + SCENE_WAIT_SECONDS
        if (self.sequence_v2 and previous and control.capture_deadline is not None
                and _record_settlement(self.catalog, previous['label'])):
            deadline = min(deadline, control.capture_deadline.value)
        while control.clock() < deadline:
            sample = control.latest()
            if sample and sample.get('fault'):
                return 'camera_stopped'
            if (usable(sample, boundary, control.clock(), control.age, control.skew)
                    and (self.on_off_pose is None or sample.get('candidateVerifiedOffAt') == boundary)):
                label = sample['action']
                if self.sequence_v2:
                    pairs = control.admission(sample, boundary)
                    if (pairs and label == 'hold' and previous is None and not grip
                            and not getattr(self.catalog, 'm3_agreement', False)
                            and not getattr(self.catalog, 'edge_clearance', False)
                            and not getattr(self.catalog, 'phase1_m3_pilot', False)
                            and not getattr(self.catalog, 'lateral_only_trial', False)):
                        from learning.close_gate import edge_hold
                        if (edge_hold(pairs, [p.get('closeEvidence') for p in pairs])
                                and pairs[1]['decidedAt'] <= control.clock()
                                and all(usable(p, boundary, p['decidedAt'], control.age, control.skew) for p in pairs)):
                            try:
                                control.require_dispatch_reserve(sample, control.clock())
                            except DispatchObservationExpired:
                                return 'insufficient_dispatch_reserve'
                            return 'side_edge_clearance'
                    after_close = grip and previous and previous['label'] == 'gripper/close'
                    if after_close:
                        self.close_pairs = pairs
                    if not pairs or not self._stable_pair(*pairs):
                        if after_close and pairs:
                            return 'unstable_grasp'
                        self.sleep(.02)
                        continue
                    if previous and _record_settlement(self.catalog, previous['label']) and not grip:
                        # 진전이 없어도 보존한다. 다음 제출에서 교체된 쌍과 구분한다.
                        at = control.clock()
                        if at >= deadline:
                            break
                        if not all(usable(p, boundary, at, control.age, control.skew) for p in pairs):
                            return 'scene_unstable_or_unobserved'
                        self.settled_pairs, self.settled_at = pairs, at
                    if grip and previous and not self.catalog.regrip:
                        from learning.table_grip import after_grip
                        return after_grip(previous, pairs, self.catalog)
                    if previous and previous.get('edgePlanned'):
                        self.catalog.edge_observations = (previous['commandId'], previous['edgeAdmission'], pairs)
                    error = self._v2_progress_error(pairs)
                    if error:
                        return error
                    if previous and 'preemptiveStarts' in previous:
                        from learning.preemptive_clearance import END_REASONS, improved
                        estimate = previous['clearanceEstimate']
                        angles = previous['clearanceAngles'] + [self.starting_angle]
                        if not _clearance_pose(self.catalog, angles):
                            return 'preemptive_pose_changed'
                        if (previous['last'] != _clearance_cursor(self.off_pose)
                                or not previous['preemptivePlanned']
                                or not all(p.get('reason') in END_REASONS for p in pairs)
                                or not improved(previous['preemptiveStarts'], [p['features'] for p in pairs],
                                                estimate['side'], near_cost=estimate['near'], drift=estimate['drift'],
                                                reentry_slope=previous['wristSlope'])):
                            return 'preemptive_gain_unverified'
                        return 'preemptive_clearance_observed'
                    self.selected_scene = sample
                    if (previous and getattr(self.catalog, 'edge_clearance', False) is True
                            and label == 'hold' and sample.get('reason') == 'edge_reobserve'):
                        return None
                    if (label == 'hold' and sample.get('profile') in ('observed_deep', 'observed_shallow')
                            and all(p.get('reason') == 'preclose_ready' and p.get('profile') == sample['profile']
                                    for p in pairs)):
                        from learning.close_gate import verified_votes
                        if not verified_votes(pairs):
                            return 'close_projection_unverified'
                        try:
                            control.require_dispatch_reserve(sample, control.clock())
                        except DispatchObservationExpired:
                            return 'insufficient_dispatch_reserve'
                        return 'preclose_ready'
                    # V9만 첫 하강의 실제 진전과 다음 목표의 시작각을 모두 확인하고 이어간다.
                    follow = (previous and previous.get('depthTarget') is not None
                              and label == 'shoulder/down' and self.menu == [label])
                    if previous and previous.get('shoulderReentry') and not follow:
                        if label == 'hold' and sample.get('reason') not in (
                                'shoulder_reentry_unverified', 'side_path_unavailable'):
                            return 'hold_or_uncommissioned'
                        if 'depthOrigin' in previous:
                            from learning.sequence_approach import JITTER, observed_progress
                            origin = previous['depthOrigin']
                            if not all(observed_progress(origin, p['features'], 'shoulder/down')
                                       and min(p['features']['distalDepth']) - max(origin['distalDepth']) > JITTER
                                       for p in pairs):
                                return 'net_depth_unverified'
                        return 'shoulder_reentry_observed'
                    if (('nextTargetDegrees' in getattr(self.catalog, 'timings', {}).get('shoulder/down', {})
                         or _visual_servo(self.catalog))
                            and label not in (self.menu or [])):
                        return 'hold_or_uncommissioned'
                if label not in self.catalog.profiles:
                    return 'hold_or_uncommissioned'
                if label in cancelled:
                    return 'cancelled_action_reselected'
                if self.terminal_pick or self.close_id is not None:
                    expected = 'gripper/close' if self.close_id is None else lift
                    if label != expected or sample.get('closeCommandId') != self.close_id:
                        return 'terminal_pick_context_mismatch'
                admission = control.admission(sample, boundary)
                if admission:
                    self.label, self.admission = label, admission
                    return None
            self.sleep(.02)
        return 'scene_unstable_or_unobserved' if self.sequence_v2 else 'fresh_pair_timeout'

    def _read_pose(self):
        if self.overlap_pose_with_capture:
            started = self.control.clock()
        angle, proved_at = self.off_pose()
        if _preemptive(self.catalog) and _clearance_cursor(self.off_pose) != self.start_cursor:
            raise ValueError('preemptive_cursor_changed')
        if _preemptive(self.catalog):
            angles = [self.starting_angle, angle, *self.selected_scene['clearanceEstimate']['angles'],
                      *(p['shoulderDeg'] for p in self.pose_checks)]
            if not _clearance_pose(self.catalog, angles):
                raise ValueError('preemptive_pose_changed')
        if not self._shoulder_after(angle):
            raise ValueError('shoulder_progress_unverified')
        self.pose_checks.append(dict(shoulderDeg=angle, offConfirmedAt=proved_at))
        if self.overlap_pose_with_capture:
            self.pose_checks[-1]['queryStartedAt'] = started
        return angle, proved_at

    def prepare(self, boot):
        _, lo, hi = self.catalog.profiles[self.label]
        self.shoulder_range = [lo, hi] if lo is not None else None
        angle, _ = self._read_pose()
        self.boot = boot
        self.cid = getattr(self.catalog, 'measurement_id', None) or self.catalog.command_id(self.label, uuid.uuid4().hex)
        try:
            if (('nextTargetDegrees' in getattr(self.catalog, 'timings', {}).get('shoulder/down', {})
                 or _visual_servo(self.catalog))
                    and self.label not in self._menu_at(angle)):
                raise PoseRejected('pose_candidate_menu_changed')
            self.request = self.catalog.request(self.label, angle, boot, self.cid)
        except PoseRejected as exc:
            return dict(schemaVersion=ACTION_RESULT_SCHEMA, commandId=self.cid, executionState='not_sent',
                        reason=str(exc), dispatchAttempted=False, automaticRetry=False,
                        physicalArrivalVerified=False, trainingEligible=False, observedRunningPairs=0,
                        motionFeedback=[], actionLabel=self.label, offConfirmedAt=self.boundary,
                        admissionPairs=_pair_ids(self.admission), shoulderRangeDeg=self.shoulder_range,
                        candidateShoulderDeg=self.starting_angle, startPoseChecks=self.pose_checks)
        return None

    def _verify_pose(self, request, *, check_menu=True):
        angle, proved_at = self._read_pose()
        if _visual_servo(self.catalog):
            if (request != self.request or self.label not in self._menu_at(angle)
                    or self.catalog.request_at_pose(self.label, angle, self.boot, self.cid, request) != request):
                raise ValueError('pose_or_profile_changed')
        elif self.catalog.request(self.label, angle, self.boot, self.cid) != request:
            raise ValueError('pose_or_profile_changed')
        if self.menu is not None:
            menu = self._menu_at(angle)
            if ((check_menu and self.menu != menu) or
                    ('nextTargetDegrees' in getattr(self.catalog, 'timings', {}).get('shoulder/down', {})
                     and self.label not in menu)):
                raise ValueError('pose_candidate_menu_changed')
        return angle, proved_at

    def _remember_alignment(self, pairs):
        self.timing.setdefault('alignedPoseAdmissions', []).append(_pair_ids(pairs))

    def _side_admission(self, checked, candidate_boundary):
        veto = self.side_stop.check(self.label, self.boundary, admission=True)
        if veto:
            self.trace.append(dict(sideStop=veto))
            raise ValueError('side_stop_before_submit')
        latest = self.control.latest()
        if (not self.control.admission(latest, self.boundary, candidate_boundary=candidate_boundary)
                or latest['action'] != self.label
                or not self.side_stop.covers(latest['frameId'])
                or latest['lastDissent'].get(self.label, 0) > min(
                    checked[1][key]['sourceEarliest'] for key in ('extClock', 'nearClock'))):
            raise ValueError('side_check_outlasted_admission')
        return latest['previousPair'], latest

    def _check_admission(self, request):
        candidate_boundary = self.boundary if self.on_off_pose is not None else None
        checked = self.control.dispatch_admission(
            self.label, self.boundary, lambda: self._verify_pose(request),
            synchronize=self.sync_dispatch, gripper_gate=self.gripper_gate, sleep=self.sleep,
            before_aligned_pose=None if self.overlap_pose_with_capture else self._remember_alignment,
            candidate_boundary=candidate_boundary, overlap_pose_with_capture=self.overlap_pose_with_capture)
        if self.overlap_pose_with_capture:
            self.timing['gripperPausedAt'] = self.gripper_gate.paused_at.value
            self._remember_alignment(checked)
        if self.side_stop:
            checked = self._side_admission(checked, candidate_boundary)
        if (self.terminal_pick or self.close_id is not None) and any(
                pair.get('closeCommandId') != self.close_id for pair in checked):
            raise ValueError('terminal_pick_context_changed')
        if self.sequence_v2:
            self._check_sequence_scene(checked)
            if self.control.capture_deadline is not None and _record_settlement(self.catalog, self.label):
                self.timing['settledCaptureUntil'] = self.control.reserve_settled_capture(request)
        if self.control.dispatch_reserve:
            self.timing['dispatchVisualRemainingMs'] = 1000 * self.control.require_dispatch_reserve(
                checked[1], self.control.clock())
        return checked

    def _check_sequence_scene(self, checked):
        if not self._stable_pair(*checked) or not all(self._stable_pair(self.selected_scene, p) for p in checked):
            raise ValueError('scene_unstable_before_dispatch')
        if getattr(self.catalog, 'standard_approach', False) is True:
            angles = [self.starting_angle, *(p['shoulderDeg'] for p in self.pose_checks)]
            if (not _clearance_pose(self.catalog, angles)
                    or any(p.get('candidateShoulderDeg') != self.starting_angle for p in checked)):
                raise ValueError('approach_pose_changed')
            self.timing['candidateShoulderDeg'] = self.starting_angle
        if getattr(self.catalog, 'predictive_approach', False) is True:
            from learning.action_journal import digest
            estimate = checked[-1]['motionEstimate']
            if (digest(dict(estimate['command'], bootId=self.boot, commandId=self.cid)) != digest(self.request)
                    or estimate['pose']['angle'] != self.starting_angle):
                raise ValueError('prediction_command_changed')
        error = self._v2_progress_error(checked)
        if error:
            raise ValueError(error)

    def _refresh(self, request):
        refreshing = None
        if self.gripper_gate is not None:
            self.gripper_gate.resume()
            refreshing = self.gripper_gate.refreshing
        refresh = self.timing['dispatchRefresh'] = dict(expiredPairs=_pair_ids(self.admission))
        self.admission = None
        try:
            self._publish_pose(*self._verify_pose(request, check_menu=False))
            refresh['offConfirmedAt'] = self.boundary
            if refreshing is not None:
                refreshing.set()
            # Only the sequence gate can wait for another pair while the same
            # proposal is reserved. Never enter this loop after a submission.
            bounded = refreshing is not None and self.overlap_pose_with_capture is True
            deadline = self.control.clock() + 3. if bounded else None
            after, dissent_since = self.boundary, self.boundary if bounded else None
            while True:
                fresh = self.control.wait_for_fresh_admission(
                    self.label, after, sleep=self.sleep, deadline=deadline, waiting_since=dissent_since,
                    candidate_boundary=self.boundary if self.on_off_pose is not None else None)
                refresh['pairs'] = _pair_ids(fresh)
                before = len(self.pose_checks) if bounded else 0
                try:
                    checked = self._check_admission(request)
                    break
                except DispatchObservationExpired as exc:
                    if (not bounded or len(self.pose_checks) <= before or not self.gripper_gate.paused.is_set()
                            or self.control.clock() >= deadline):
                        raise
                    if str(exc) == 'dispatch_observation_expired' and self.sequence_v2:
                        # Only replace the exact two votes admitted while OFF. A
                        # different mailbox, fault or changed scene still vetoes.
                        if (self.control.latest() != fresh[1] or not usable(
                                fresh[1], after, self.control.clock(), self.control.age, self.control.skew)):
                            raise
                        self._check_sequence_scene(fresh)
                    elif str(exc) != 'insufficient_visual_time_before_submit':
                        raise
                    after = self.pose_checks[-1]['offConfirmedAt']
                    refresh.setdefault('expiredAfterPose', []).append(
                        dict(pairs=refresh['pairs'], offConfirmedAt=after, reason=str(exc)))
                    self.gripper_gate.resume()
            if bounded and self.control.clock() >= deadline:
                raise ValueError('fresh_pair_timeout_during_admission_refresh')
            # The mailbox may advance again between refresh and alignment.
            refreshed_at = min(fresh[1][k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
            if checked[1]['lastDissent'].get(self.label, 0) > refreshed_at:
                raise ValueError('model_choice_changed_during_admission_refresh')
            self.admission = checked
        except ValueError as exc:
            refresh['reason'] = str(exc)
            raise
        finally:
            if refreshing is not None:
                refreshing.clear()

    def guard(self, executor, request):
        if request['kind'] == 'shoulder' and getattr(self.off_pose, 'cursor', None) is not None:
            shoulder_drive_limit(request, getattr(executor.port, 'm4_preflight_evidence', None))
        try:
            self.admission = self._check_admission(request)
        except ValueError as exc:
            if not self.refresh_expired_dispatch or not isinstance(exc, DispatchObservationExpired):
                self.timing['finalAdmissionError'] = str(exc)
                raise
            self._refresh(request)
        if self.gripper_gate is not None:
            self.timing['gripperPauseConfirmedAt'] = self.control.clock()
        options = {'sequence_v2': True} if self.sequence_v2 else {'active_context': self.on_active is not None}
        if self.sequence_v2:
            timing = getattr(self.catalog, 'timings', {}).get(self.label, {})
            if getattr(self.catalog, 'regrip', False) is True and self.label in ('wrist/up', 'elbow/down'):
                from learning.joint_timing import ONSET_MS
                options['near_review_ms'] = ONSET_MS[self.label]
                if self.label == 'wrist/up':
                    if any(p.get('alignmentEdge') is not False for p in self.admission):
                        options['near_review_ms'] = min(options['near_review_ms'], 500)
                    self.timing['clearanceReviewMs'] = options['near_review_ms']
            if getattr(self.catalog, 'left_edge_review', False) is True:
                from learning.sequence_approach import left_edge_start
                from learning.supervised_collection import plan_digest
                if (self.label != 'base/left' or timing.get('visualBrake') is not True
                        or not all(left_edge_start(p['features'], self.catalog.brake_band) for p in self.admission)):
                    self.timing['finalAdmissionError'] = 'left_review_start_unverified'
                    raise ValueError('left_review_start_unverified')
                # 응답이 늦어져도 정지 검사를 늦추지 않는다. 기존 영상 기한은 별도로 유지한다.
                self.timing['lateralReviewAt'] = options['lateral_review_at'] = self.control.clock() + .5
                self.timing['lateralObservationSha256'] = plan_digest(self.admission[1])
            elif getattr(self.catalog, 'early_m3_review', False) is True:
                if self.label != 'elbow/down' or timing.get('nearReviewMs') != 590:
                    raise ValueError('phase1_m3_review_timing_required')
                options['near_review_ms'] = timing['nearReviewMs']
            elif timing.get('nearReviewMs') and (self.admission[1]['features']['sy'] >= -35
                                               or self.admission[1].get('reason') in ('wrist_reentry', 'shoulder_reentry')):
                options['near_review_ms'] = timing['nearReviewMs']
                if self.label == 'elbow/down' and getattr(self.catalog, 'm3_agreement', False) is True:
                    options['m3_agreement'] = True
                if timing.get('quietReviewMs') and self.admission[1].get('reason') == 'shoulder_reentry':
                    options['shoulder_timing'] = timing
            if timing.get('clearanceReviewMs') and self.admission[1].get('reason') == 'clear_before_descent':
                options['near_review_ms'] = timing['clearanceReviewMs']
                if timing.get('alignmentEdgeReviewMs'):
                    from learning.sequence_approach import JITTER
                    # 전송 직전 두 쌍 중 하나라도 중심 경계 양쪽의 흔들림 폭에
                    # 걸리면 더 일찍 정지한다. 이탈·역행·만료는 feedback에서 우선한다.
                    band = self.catalog.brake_band
                    if any(abs(band - abs(p['features']['nx'])) <= JITTER for p in self.admission):
                        options['near_review_ms'] = min(options['near_review_ms'], timing['alignmentEdgeReviewMs'])
                self.timing['clearanceReviewMs'] = options['near_review_ms']
                if getattr(self.catalog, 'edge_clearance', False) is True or timing.get('preemptiveClearance'):
                    options['edge_review'] = True
            # 고정 검토 시각도 조회 대기를 끊는다. M4 연장 시각은 매 투표의 shoulderReviewBy로 갱신한다.
            if 'near_review_ms' in options and 'shoulder_timing' not in options:
                self.timing['earlyReviewMs'] = options['near_review_ms']
        if _visual_servo(self.catalog):
            from learning.visual_servo import updated_limits
            self.timing['descentLimits'] = updated_limits(self.previous, self.admission, self.catalog.descent_limits)
        self.feedback = self.control.feedback(
            self.label, self.boundary, self.trace, admitted_pair=self.admission[1], **options)
        if getattr(self.catalog, 'phase1_m3_pilot', False) is True:
            try:
                self.catalog.bind_prediction(self, request)
            except ValueError as exc:
                self.timing['finalAdmissionError'] = str(exc)
                raise

    def during(self, request, ack):
        if self.on_active is not None and not self.published:
            vote = self.admission[1]
            if 'descentLimits' in self.timing:
                vote = dict(vote, descentLimits=self.timing['descentLimits'])
            self.on_active(request, vote, ack)
            self.published = True
        if self.gripper_gate is not None and 'gripperReleaseAfterAckAt' not in self.timing:
            self.timing['gripperReleaseAfterAckAt'] = self.control.clock()
            self.gripper_gate.resume()
        if self.side_stop:
            veto = self.side_stop.check(self.label, ack)
            if veto:
                self.trace.append(dict(sideStop=veto, at=self.control.clock(), acknowledged=ack))
                return 'cancel'
        return self.feedback(request, ack)

    def feedback_deadline(self):
        # The submit reply itself may already be terminal, with no feedback poll.
        for entry in reversed(self.trace):
            if 'visualDeadline' in entry:
                return entry['visualDeadline']
        return min(self.admission[1][k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + self.control.age

    def feedback_wakeup(self):
        # 정지 검토 시점에 다시 판단하되, 종료 후 검증에는 원래 영상 기한을 쓴다.
        deadline = self.feedback_deadline()
        if 'lateralReviewAt' in self.timing:
            return min(deadline, self.timing['lateralReviewAt'])
        if self.trace and 'earlyReviewMs' in self.timing:
            return min(deadline, self.trace[0]['acknowledged'] + self.timing['earlyReviewMs']/1000)
        if self.trace and 'shoulderReviewBy' in self.trace[-1]:
            return min(deadline, self.trace[-1]['shoulderReviewBy'])
        return deadline

    def execute(self, executor, lookup_worker, recover_cancel_reads):
        def guard(req):
            self.guard(executor, req)
            if (getattr(lookup_worker, 'stream', False) is True
                    or getattr(lookup_worker, 'http_receipts', False) is True):
                angles = [p['shoulderDeg'] for p in self.pose_checks]
                if len(angles) < 2 or not all(map(finite, angles)) or max(angles)-min(angles) > .4:
                    raise ValueError('stream_pose_changed')

        executor.propose(self.request)
        try:
            return executor.confirm(
                self.cid, confirmed_request=self.request, dispatch_guard=guard,
                motion_feedback=self.during, feedback_deadline=self.feedback_wakeup,
                lookup_worker=lookup_worker, recover_cancel_reads=recover_cancel_reads)
        finally:
            if self.gripper_gate is not None:
                self.gripper_gate.resume()
            if self.published:
                self.on_active(None, None, None)

    def drain_side_frames(self, action):
        """A late veto ends the episode without another device write."""
        ack = action['startHostBounds']['latest']
        off = action['outputOffHostBounds']['latest']
        until = self.control.clock() + self.control.age
        while self.control.clock() < until:
            veto = self.side_stop.check(self.label, ack)
            if veto:
                self.trace.append(dict(sideStop=veto, terminalAlreadyObserved=True))
                return
            if self.side_stop.last_source is not None and self.side_stop.last_source > off:
                return
            self.sleep(.01)
        self.trace.append(dict(sideStop=dict(reason='side_frames_missing_at_off'), terminalAlreadyObserved=True))

    def evidence(self, result):
        unique_pairs = {tuple(row['frames']) for row in self.trace if row.get('postAckPair')}
        return dict(result, observedRunningPairs=len(unique_pairs), motionFeedback=self.trace,
                    actionLabel=self.label, offConfirmedAt=self.boundary, admissionPairs=_pair_ids(self.admission),
                    shoulderRangeDeg=self.shoulder_range, startPoseChecks=self.pose_checks, **self.timing)


def timely_motion_feedback(action, first):
    """자연 종료는 첫 새 판단이 출력 종료 가능 시각보다 빨라야 한다. 확정된 정지 요청은 별도다."""
    if first is None:
        return False
    rec, start = action['record'], action['startHostBounds']
    if rec['reason'] in ('planned_stop', 'cancelled'):
        return True
    return first['at'] < start.get('earliest', start['latest']) + rec['elapsedMs']/1000


def _verify_transition(step, result, previous, closing, intentional):
    """Validate actual output before publishing any evidence for a following step."""
    terminal = result['action']['record']['state']
    if terminal == 'completed' or intentional or closing and step.terminal_pick and terminal == 'timed_out':
        cursor = getattr(step.off_pose, 'cursor', None)
        if cursor is not None:
            step.timing['transitionOffSequence'] = cursor
        try:
            if _preemptive(step.catalog) and _clearance_cursor(step.off_pose) != step.start_cursor:
                raise ValueError('preemptive_cursor_changed')
            first = next((v for v in step.trace if v.get('postAckPair')), None)
            if step.on_active is not None and not timely_motion_feedback(result['action'], first):
                step.timing['visualTerminationUnverified'] = True
            prior = previous
            previous = transition_output(result, step.label, step.request, cursor, prior)
            if step.sequence_v2:
                previous.update(start=step.admission[1]['features'], label=step.label,
                                commandId=step.cid, angle=step.pose_checks[-1]['shoulderDeg'])
                if getattr(step.catalog, 'edge_clearance', False) is True:
                    previous['edgePlanned'] = result.get('plannedStopConfirmed') is True
                    previous['edgeAdmission'] = step.admission
                if getattr(step.catalog, 'regrip', False) is True:
                    if getattr(step.catalog, 'path', None) is not None:
                        previous['alignmentHistory'] = (prior or {}).get('alignmentHistory', step.catalog.history) + [
                            (step.label, previous['start'])]
                    previous['adjustments'] = {k: (prior or {}).get('adjustments', {}).get(k, 0)
                                               + int(step.label == k) for k in ('wrist/up', 'elbow/down')}
                if getattr(step.catalog, 'table_grip', False) is True and step.label == 'gripper/open':
                    from learning.action_execution import verified_release_output
                    previous['releaseOutputVerified'] = verified_release_output(result)
                servo = _visual_servo(step.catalog)
                if servo:
                    previous['starts'] = [p['features'] for p in step.admission]
                    previous['limits'] = step.timing['descentLimits']
                    previous['reentered'] = bool(prior and (prior['reentered'] or (
                        prior['label'] == 'wrist/up' and step.label != 'wrist/up')))
                    previous['lastTarget'] = (step.request['targetDegrees'] if step.label == 'shoulder/down'
                                              else (prior or {}).get('lastTarget'))
                elif step.admission[1].get('reason') == 'clear_before_descent':
                    previous['sideClearance'] = True
                    if getattr(step.catalog, 'timings', {}).get(step.label, {}).get('preemptiveClearance'):
                        previous['preemptiveStarts'] = [p['features'] for p in step.admission]
                        previous['clearanceEstimate'] = step.admission[1]['clearanceEstimate']
                        previous['clearanceAngles'] = [step.starting_angle, *previous['clearanceEstimate']['angles'],
                                                       *(p['shoulderDeg'] for p in step.pose_checks)]
                        previous['preemptivePlanned'] = result.get('plannedStopConfirmed') is True
                    if step.label == 'wrist/up' or 'preemptiveStarts' in previous:
                        previous['wristSlope'] = step.admission[1]['directionSlopes']['wrist/down']
                if 'clearanceReviewMs' in getattr(step.catalog, 'timings', {}).get('wrist/up', {}):
                    previous['wristDescending'] = step.label == 'wrist/down' or bool(prior and prior['wristDescending'])
                shoulder = getattr(step.catalog, 'timings', {}).get('shoulder/down', {})
                if 'nextTargetDegrees' in shoulder:
                    previous['depthOrigin'] = prior['depthOrigin'] if prior else previous['start']
                if not servo and step.label == 'shoulder/down' and shoulder.get('nearReviewMs'):
                    previous['shoulderReentry'] = True
                    if 'nextTargetDegrees' in shoulder:
                        previous['depthTarget'] = step.request['targetDegrees']
                    previous['depthStep'] = shoulder.get('depthStep', False)
                    previous['wristSlope'] = step.admission[1]['directionSlopes']['wrist/down']
                if getattr(step.catalog, 'brake_band', None) is not None:
                    from learning.sequence_approach import LATERAL
                    # 선택·전송 직전 검사는 여러 번 실행된다. 확인된 출력 전이에서만 갱신한다.
                    last = prior['lastLateral'] if prior else None
                    if step.label in LATERAL:
                        last = dict(label=step.label, start=previous['start'],
                                    planned=result.get('plannedStopConfirmed') is True,
                                    correcting=bool(last and (last['correcting'] or last['label'] != step.label)))
                    previous['lastLateral'] = last
            # A terminal reply can cross the deadline during I/O. Preserve the
            # confirmed OFF record, but don't let a later image resume this run.
            deadline = step.feedback_deadline()
            if not intentional and previous['off'] >= deadline:
                step.timing['observationExpiredAt'] = deadline
        except (KeyError, IndexError, TypeError, ValueError) as exc:
            step.timing['transitionOutputError'] = str(exc) if isinstance(exc, ValueError) else 'missing_evidence'
    if closing:
        from learning.relative_response_policy import closed_by_controller
        if (result.get('commandId') != step.cid or result['action'].get('request') != step.request
                or not closed_by_controller(result) or result.get('cancelConfirmed') is True and not intentional
                or 'transitionOutputError' in step.timing
                or 'visualTerminationUnverified' in step.timing
                or 'observationExpiredAt' in step.timing
                or not step.terminal_pick and terminal == 'timed_out'
                or any('sideStop' in row for row in step.trace)):
            step.timing['closeTransitionBlocked'] = True
    return previous


def _stop_reason(step, result, *, closing, intentional, finish_after, more_actions):
    if result['executionState'] != 'known_terminal':
        return result['executionState']
    terminal = result['action']['record']
    if step.sequence_v2:
        if result.get('cancelAttempted') and 'transitionOutputError' not in step.timing:
            from learning.action_execution import timer_preceded_cancel
            if timer_preceded_cancel(result):
                return 'timer_completed_before_cancel'
        if result.get('cancelAttempted') or terminal['state'] != 'completed':
            return 'action_cancelled' if terminal['state'] == 'cancelled' else 'device_stopped'
        from learning.action_execution import timer_won_planned_stop
        planned = terminal['reason'] == 'planned_stop'
        requested = planned or timer_won_planned_stop(result)
        if (not step.trace or not any(v.get('postAckPair') for v in step.trace)
                or requested != (step.trace[-1].get('decision') == 'planned_stop')
                or requested != (result.get('plannedStopAttempted') is True)
                or planned != (result.get('plannedStopConfirmed') is True)
                or any(v.get('decision') == 'cancel' for v in step.trace)):
            return 'visual_termination_unverified'
    if result.get('cancelAttempted') and not result.get('cancelConfirmed'):
        return 'unowned_or_late_cancel'
    if any('sideStop' in row for row in step.trace):
        return 'side_stop'
    if 'transitionOutputError' in step.timing and not closing:
        return 'action_output_unverified'
    if 'observationExpiredAt' in step.timing:
        return 'observation_expired_at_terminal'
    if step.timing.get('visualTerminationUnverified'):
        return 'visual_termination_unverified'
    if closing:
        if not step.terminal_pick and terminal['state'] == 'timed_out':
            return 'device_stopped'
        if step.timing.get('closeTransitionBlocked'):
            return 'terminal_pick_close_unverified'
        return None
    if terminal['state'] != 'completed' and not result.get('cancelConfirmed'):
        return 'device_stopped'
    if step.label == finish_after or step.close_id is not None:
        return 'lift_cancelled' if result.get('cancelConfirmed') else 'observe_after_lift'
    if result.get('cancelConfirmed') is True and more_actions and not intentional:
        return 'action_cancelled'
    return None


def _record_settlement(catalog, label):
    # 기존 M2·M3 영수증과 같은 기한과 검사를 예측 접근의 M4·M5에도 적용한다.
    return ACTIONS[label][0] in (2, 3) or getattr(catalog, 'standard_approach', False) is True


def run_actions(control, catalog, executor, boot, off_pose, max_actions, record, *, sleep=time.sleep,
                on_active=None, sync_dispatch=False, gripper_gate=None, side_stop=None, finish_after=None,
                lookup_worker=None, refresh_expired_dispatch=False, on_off_pose=None, terminal_pick=False,
                recover_cancel_reads=False, overlap_pose_with_capture=False, record_pre_lift=None,
                record_settled=None):
    """One owner at a time. Only confirmed transitions carry over to the next step."""
    close_id = None
    lift = 'elbow/up' if not terminal_pick and finish_after == 'elbow/up' else 'shoulder/up'
    cancelled = set()
    previous = None
    sequence_v2 = getattr(catalog, 'sequence_v2', False) is True
    pilot = getattr(catalog, 'phase1_m3_pilot', False) is True
    if _preemptive(catalog) and (
            not sequence_v2 or type(max_actions) is not int or max_actions not in (0, 1)
            or executor.limits is not catalog):
        raise ValueError('invalid_preemptive_clearance_context')
    if getattr(catalog, 'm3_agreement', False) is True and (
            not sequence_v2 or max_actions != 1 or executor.limits is not catalog
            or gripper_gate is None or not overlap_pose_with_capture or lookup_worker is None):
        raise ValueError('m3_agreement_context_required')
    if getattr(catalog, 'lateral_only_trial', False) is True and (
            not sequence_v2 or type(max_actions) is not int or max_actions != 1
            or executor.limits is not catalog or terminal_pick or finish_after is not None):
        raise ValueError('invalid_lateral_trial_context')
    if pilot:
        if (not sequence_v2 or max_actions != 1 or executor.limits is not catalog
                or gripper_gate is None or not overlap_pose_with_capture
                or (control.age, control.skew, control.dispatch_reserve) != (.69, .69, .4)):
            raise ValueError('phase1_m3_context_required')
    if sequence_v2 and (on_active is None or on_off_pose is None or terminal_pick or finish_after):
        raise ValueError('sequence_v2_requires_approach_context')
    if getattr(catalog, 'table_grip', False) is True:
        if not sequence_v2 or max_actions != (catalog.budget if catalog.regrip else 1):
            raise ValueError('invalid_table_action_budget')
    # Observe after the last OFF too. This extra pass cannot submit another command.
    for index in range(max_actions + int(sequence_v2)):
        step = _VisualStep(
            control, catalog, off_pose, sleep, on_off_pose=on_off_pose, on_active=on_active,
            gripper_gate=gripper_gate, side_stop=side_stop, sync_dispatch=sync_dispatch,
            overlap_pose_with_capture=overlap_pose_with_capture, refresh_expired_dispatch=refresh_expired_dispatch,
            terminal_pick=terminal_pick, close_id=close_id)
        if _preemptive(catalog):
            step.start_cursor = _clearance_cursor(off_pose)
        reason = step.select(previous, cancelled, lift)
        if (sequence_v2 and record_settled is not None and previous
                and _record_settlement(catalog, previous['label'])):
            record_settled(dict(commandId=previous['commandId'], outputSequence=previous['last'],
                                settledShoulderDeg=step.starting_angle if step.settled_pairs else None,
                                offLatest=previous['off'], pairs=_pair_ids(step.settled_pairs),
                                verifiedOffAt=step.boundary if step.settled_pairs else None, selectedAt=step.settled_at,
                                selectionReason=reason, controlEligible=False, trainingEligible=False))
        # 첫 접근 판단만으로는 단발 수집이 끝나지 않는다. 정상 전이와 OFF 이후
        # 새 관측을 확인한 경우만 구분하며, 사후 라벨 적합성은 별도 검증한다.
        if pilot and index == max_actions and reason in (None, 'preclose_ready'):
            if previous and previous['last'] == getattr(off_pose, 'cursor', None):
                return 'phase1_m3_observed'
            return 'phase1_m3_output_unverified'
        if (sequence_v2 and getattr(catalog, 'table_grip', False) is True
                and previous and previous['label'] == 'gripper/close'):
            from learning.table_grip import pre_lift_check
            verdict = pre_lift_check(step, previous, reason)
            if record_pre_lift is not None:
                record_pre_lift(dict(verdict, bootId=boot))
            return verdict['reason']
        if reason is not None:
            return reason
        if index == max_actions:
            return 'action_budget'
        rejected = step.prepare(boot)
        if rejected is not None:
            reason = rejected['reason']
            record(rejected)
            return reason

        result = step.execute(executor, lookup_worker, recover_cancel_reads)
        closing = step.label == 'gripper/close' and (terminal_pick or on_active is not None)
        intentional = False
        if result['executionState'] == 'known_terminal':
            if side_stop and not any('sideStop' in row for row in step.trace):
                step.drain_side_frames(result['action'])
            intentional = not sequence_v2 and result.get('cancelConfirmed') is True and intentional_stop(
                result, step.label, step.trace[-1] if step.trace else None, active_context=on_active is not None)
            previous = _verify_transition(step, result, previous, closing, intentional)

        record(step.evidence(result))
        reason = _stop_reason(step, result, closing=closing, intentional=intentional,
                              finish_after=finish_after, more_actions=index + 1 < max_actions)
        if reason is not None:
            return reason
        if closing:
            # A pulse does not prove grip. Require this close ID and fresh post-OFF images.
            close_id = result['commandId']
        elif intentional:
            cancelled.add(step.label)
    return 'action_budget'

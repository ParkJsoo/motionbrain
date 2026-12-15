"""양안 모델이 선택한 팔꿈치 하강을 별도 프로필에서 한 번 계측한다.

기존 540ms 명령의 종료 판정은 유지한다. 540ms 차단과 550ms 전체 기한을
구분하는 접근 계측은 별도 부팅에서만 허용한다. 모델은 방향만 제안한다.
"""
import math
import re
import time

from learning.action_execution import (M3_APPROACH_PREFIX, M3_APPROACH_PROFILE, canonical_request,
                                       checked_record, finite, selected_outputs)
from learning.dual_view_policy import Catalog, VisualControl, usable
from learning.open_side_approach import LEGACY_SIDE_VIEW

LABEL = 'elbow/down'
COMMAND = dict(motor=3, kind='pulse', percent=0, pwm=95, targetDegrees=0, durationMs=540)
APPROACH_COMMAND = dict(COMMAND, durationMs=550)
APPROACH = dict(profile=M3_APPROACH_PROFILE, cutoffMs=540, startCursor=5, command=APPROACH_COMMAND)
MENU = {'base/left', 'base/right', 'wrist/up', 'wrist/down', 'elbow/up', LABEL,
        'gripper/open', 'gripper/close', 'shoulder/up'}
FIELDS = ('sx', 'sy', 'nx', 'ny', 'gap', 'leftMargin', 'rightMargin', 'objectWidth', 'objectHeight')


class PoweredElbowCatalog(Catalog):
    """Require the full comparison while commissioning only one measurement."""

    def __init__(self, plan, profiles, *, approach=False):
        self.approach = approach
        key = 'm3ApproachMeasurement' if approach else 'poweredElbowMeasurement'
        if (type(approach) is not bool or {k for k in plan if k.endswith('Measurement')} != {key}
                or plan.get(key) != (APPROACH if approach else COMMAND)
                or type(plan.get('maxActions')) is not int or plan['maxActions'] != 1 or plan.get('seconds') != 20
                or plan['external']['viewConfigurationId'] != LEGACY_SIDE_VIEW
                or plan.get('scene', {}).get('object') != 'pink-prism'
                or plan.get('responsePolicy', {}).get('approachEvaluation') != 'close_coordinates'
                or plan.get('maxAge') != .69 or plan.get('maxSkew') != .69
                or plan.get('minDispatchVisualReserve') != .4
                or not plan.get('gripperSerial') or set(profiles) != MENU
                or profiles[LABEL]['command'] != APPROACH_COMMAND
                or any(plan.get(key) is not True for key in (
                    'useDevicePoseLimits', 'poseAwareCandidates', 'ackAlignedGripperCapture',
                    'asyncActionLookup', 'overlapPoseWithCapture', 'refreshExpiredDispatch'))
                or any(k in plan for k in ('developmentPick', 'terminalPickVerification'))):
            raise ValueError('invalid_powered_elbow_measurement')
        if approach and ('poweredElbowStartCursor' in plan or plan.get('recoverCancelledReads', False) is not False
                         or plan.get('sideSampleFps') != 8 or plan.get('compareApproachGoals')
                         or type(plan[key]['cutoffMs']) is not int):
            raise ValueError('invalid_m3_approach_measurement')
        self.entry_cursor = plan[key]['startCursor'] if approach else plan.get('poweredElbowStartCursor')
        boot = plan.get('controllerBootId')
        if (type(self.entry_cursor) is not int or not 5 <= self.entry_cursor < 2**32
                or not isinstance(boot, str) or not re.fullmatch('[0-9a-f]{32}', boot)):
            raise ValueError('powered_elbow_epoch_required')
        self.measurement_id = M3_APPROACH_PREFIX + boot if approach else f'powered-m3-{boot}-{self.entry_cursor}'
        self.required_profile = M3_APPROACH_PROFILE if approach else 'dual_view_timer_v1'
        command = plan[key]['command'] if approach else COMMAND
        canonical_request(dict(command, commandId=self.measurement_id, bootId=boot))
        self.full = Catalog(profiles)
        super().__init__({LABEL: dict(command=command)})

    def validate(self, request):
        req = super().validate(request)
        if self.approach and not (req['commandId'] == self.measurement_id == M3_APPROACH_PREFIX + req['bootId']):
            raise ValueError('m3_approach_boot_mismatch')
        return req

    def check_entry(self, cursor, journal):
        if cursor != self.entry_cursor or not journal.readiness(self.measurement_id)['ready']:
            raise ValueError('powered_elbow_spent_or_epoch_changed')

    def eligible_at(self, angle):
        return self.full.eligible_at(angle)


def guard_vote(vote):
    """A veto only. Never turn a different model proposal into elbow motion."""
    f = vote.get('features')
    vote['policyAction'] = vote['action']
    if vote['action'] != LABEL:
        return
    if not (isinstance(f, dict) and all(finite(f.get(k)) for k in FIELDS)
            and vote.get('reason') == 'predicted_close_coordinate_gain'
            and not vote.get('closeCommandId')
            and f['sy'] < -100 and abs(f['nx']) <= 8 and 110 <= f['gap'] <= 150
            and min(f['leftMargin'], f['rightMargin']) >= 12
            and min(f['objectWidth'], f['objectHeight']) > 0):
        vote.update(action='hold', reason='powered_elbow_visual_veto')


class PoweredElbowControl(VisualControl):
    retain_feedback_clocks = True

    def feedback(self, label, boundary, trace=None, *, admitted_pair=None):
        if trace is None:
            trace = []
        base = super().feedback(label, boundary, trace, admitted_pair=admitted_pair)

        def check(request, acknowledged):
            # Check the exact sample consumed by the ordinary feedback policy.
            result = base(request, acknowledged)
            if result == 'continue' and trace[-1]['postAckPair'] and (
                    trace[-1].get('activeCommandId') != request['commandId']
                    or trace[-1].get('activeAcknowledgedAt') != acknowledged):
                trace[-1].update(decision='cancel', reason='unbound_powered_elbow_feedback')
                return 'cancel'
            return result
        return check


def _frame_ids(pair):
    return isinstance(pair, list) and len(pair) == 2 and all(isinstance(f, str) and f for f in pair)


def _same_frame_clocks(known, frames, row):
    for key, frame in zip(('extClock', 'nearClock'), frames):
        clock = row.get(key)
        if not isinstance(clock, dict) or known.setdefault((key, frame), clock.copy()) != clock:
            return False
    return True


def _consistent_feedback(result, start, end):
    pairs = result.get('admissionPairs')
    if (not isinstance(pairs, list) or len(pairs) != 2 or not all(map(_frame_ids, pairs))
            or any(a == b for a, b in zip(*pairs))):
        return False
    last, known = start['latest'], {}
    for row in result['motionFeedback']:
        at = row.get('at')
        if (row.get('decision') != 'continue' or not finite(at) or not last <= at <= end['latest']
                or row.get('acknowledged') != start['latest'] or not _frame_ids(row.get('frames'))):
            return False
        last = at
        if row.get('postAckPair') is False and row.get('reason') == 'awaiting_post_ack_pair':
            if row.get('activeCommandId') is not None or row.get('activeAcknowledgedAt') is not None:
                return False
            continue
        if (row.get('postAckPair') is not True or row.get('reason') != 'same_action'
                or row.get('activeCommandId') != result['commandId']
                or row.get('activeAcknowledgedAt') != start['latest']
                or row.get('modelAction') != LABEL or row.get('effectiveAction') != LABEL
                or row.get('modelReason') != 'predicted_close_coordinate_gain'
                or not usable(row, start['latest'], at, .69, .69)
                or not _same_frame_clocks(known, row['frames'], row)
                or any(a == b for pair in pairs for a, b in zip(pair, row['frames']))):
            return False
    return True


def driven_pairs(result, first_drive_ms, first_zero_ms):
    """Count observations provably acquired and consumed during nonzero writes."""
    start = result['action']['startHostBounds']
    # The start is somewhere inside the submit round trip. Allow for both
    # millisecond timestamps being rounded down by the controller.
    after = math.nextafter(start['latest'] + (first_drive_ms + 1) / 1000, math.inf)
    # The driver timestamps zero *after* writing it. A delayed log entry
    # cannot extend the interval in which the output was known to be active.
    cutoff = min(first_zero_ms, APPROACH['cutoffMs'])
    before = math.nextafter(start['earliest'] + (cutoff - 1) / 1000, -math.inf)
    if not _consistent_feedback(result, start, result['action']['outputOffHostBounds']):
        return 0
    seen = [set(), set()]
    for pair in result['admissionPairs']:
        for ids, frame in zip(seen, pair):
            ids.add(frame)
    count = 0
    for row in result['motionFeedback']:
        pair = row.get('frames')
        if (row['postAckPair'] and row['at'] < before
                and usable(row, after, row['at'], .69, .69)
                and all(f not in ids for f, ids in zip(pair, seen))):
            for ids, frame in zip(seen, pair):
                ids.add(frame)
            count += 1
    return count


def timing(result, cursor, *, approach=False):
    action = result['action']
    req = canonical_request(action['request'])
    rec = checked_record(action['record'], req)
    command = APPROACH_COMMAND if approach else COMMAND
    cid = M3_APPROACH_PREFIX + req['bootId'] if approach else f"powered-m3-{req['bootId']}-{cursor}"
    if (req['commandId'] != cid
            or result['executionState'] != 'known_terminal' or result['commandId'] != req['commandId']
            or result['actionLabel'] != LABEL or result.get('replayed') or result['automaticRetry']
            or any(req[k] != v for k, v in command.items()) or rec['state'] not in ('completed', 'timed_out')):
        raise ValueError('powered_elbow_terminal_unverified')
    log = action['outputLog']
    if log.get('dropped') != 0 or action['outputSequenceBounds']['first'] != cursor+1:
        raise ValueError('powered_elbow_cursor_changed')
    e = log['entries']
    if (len(e) < 7 or [x['motor'] for x in e[-6:]] != [3, 1, 2, 3, 4, 5]
            or any(x['reason'] != 'forced_off' or x['pwm'] for x in e[-6:])
            or any(x['motor'] != 3 or x['reason'] != 'driver_write' or x['pwm'] != min(95, 10*i)
                   for i,x in enumerate(e[:-6],1))
            or action['outputSequenceBounds']['last'] != e[-1]['sequence']):
        raise ValueError('powered_elbow_stop_or_ramp_invalid')
    # Recheck the selected interval, including ordinal, contiguous sequences and rollover.
    baseline = dict(bootId=req['bootId'], dropped=0, entries=[dict(sequence=cursor)])
    if selected_outputs(log, rec, baseline)['entries'] != e:
        raise ValueError('powered_elbow_foreign_output')
    offsets = [(x['atMs']-rec['startedAtMs']) % 2**32 for x in e]
    if not offsets[-7] < 540 <= offsets[-6]:
        raise ValueError('powered_elbow_cutoff_unverified')
    start = action['startHostBounds']
    feedback = {tuple(row['frames']) for row in result['motionFeedback']
                if row.get('postAckPair') and row['decision'] == 'continue'
                and row.get('activeCommandId') == req['commandId']
                and row.get('activeAcknowledgedAt') == row['acknowledged'] == start['latest']
                and start['latest'] <= row['at'] < start['earliest'] + offsets[-6]/1000}
    report = dict(terminal=rec['state'], controllerElapsedMs=rec['elapsedMs'],
                firstZeroMs=offsets[-6], lastOffMs=offsets[-1], firstDriveMs=offsets[0],
                offWithin550Ms=offsets[-1] <= 550, terminalWithin550Ms=rec['elapsedMs'] <= 550,
                livePairs=len(feedback),
                normal=bool(feedback) and rec['state']=='completed' and not result.get('cancelAttempted'),
                trainingEligible=False, formalTrials=0)
    if approach:
        end = action['outputOffHostBounds']
        if (cursor != 5 or result.get('dispatchAttempted') is not True or result['automaticRetry'] is not False
                or not start.get('clockId') or end.get('clockId') != start['clockId']
                or not all(finite(t) for t in (start['earliest'], start['latest'], end['latest']))
                or not 0 <= start['earliest'] == end['earliest'] <= start['latest'] <= end['latest']
                or end['latest'] < start['earliest'] + (rec['elapsedMs']-1)/1000):
            raise ValueError('invalid_m3_approach_delivery')
        report['drivenPairs'] = driven_pairs(result, offsets[0], offsets[-6])
        report['normal'] = report['normal'] and report['drivenPairs'] > 0
    return report


def after_off(control, pose, result, publish, catalog, *, sleep=time.sleep):
    """Save fresh two-view observations after a known stop, including failed trials."""
    angle, boundary = pose()
    boundary = max(boundary, result['action']['outputOffHostBounds']['latest'])
    eligible = catalog.eligible_at(angle)
    publish(eligible, boundary)
    pairs = []
    used = [set(), set()]
    if catalog.approach:
        for frame_ids in [*result['admissionPairs'], *(v['frames'] for v in result['motionFeedback'])]:
            for ids, frame in zip(used, frame_ids):
                ids.add(frame)
    known = {}
    until = (boundary if catalog.approach else control.clock()) + 3
    while control.clock() < until and len(pairs) < 4:
        sample = control.latest()
        if sample and sample.get('fault'):
            break
        now = control.clock()
        if (now < until and usable(sample, boundary, now, control.age, control.skew)
                and sample.get('candidateVerifiedOffAt') == boundary
                and not sample.get('activeCommandId') and not sample.get('closeCommandId')
                and all(finite((sample.get('features') or {}).get(k)) for k in FIELDS)):
            frames = [sample.get(k) for k in ('frameId', 'nearFrameId')]
            if catalog.approach and (
                    sample.get('eligibleActions') != eligible or sample.get('activeAcknowledgedAt') is not None
                    or not _frame_ids(frames) or not _same_frame_clocks(known, frames, sample)
                    or any(frame in ids for frame, ids in zip(frames, used))):
                raise ValueError('m3_approach_observation_mismatch')
            if all(sample[k] != other[k] for other in pairs for k in ('frameId','nearFrameId')):
                if catalog.approach and pairs and not control._independent(pairs[-1], sample):
                    raise ValueError('m3_approach_observation_mismatch')
                pairs.append(sample)
        sleep(.02)
    return dict(boundary=boundary, pairs=pairs, complete=len(pairs)==4, finalPose=pose())


def observe_result(control, pose, result, publish, catalog):
    rec = result['action']['record']
    evidence = dict(commandId=result['commandId'], terminal=rec['state'], reason=rec['reason'],
                    complete=False, trainingEligible=False, formalTrials=0)
    if rec['state'] in ('completed', 'timed_out') and not result.get('cancelAttempted'):
        if catalog.approach:
            if result['commandId'] != catalog.measurement_id:
                raise ValueError('m3_approach_boot_mismatch')
            evidence['profile'] = catalog.required_profile
        evidence['timing'] = timing(result, catalog.entry_cursor, approach=catalog.approach)
        if catalog.approach and not evidence['timing']['normal']:
            return evidence
        try:
            evidence.update(after_off(control, pose, result, publish, catalog))
        except Exception as exc:
            evidence['postOffError'] = type(exc).__name__
    return evidence

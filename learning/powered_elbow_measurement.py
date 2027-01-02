"""기존 양안 제어기에서 새 540ms 팔꿈치 반응을 단발 계측한다.

원래 550ms 모델은 방향 제안에만 사용한다. 장치의 540ms 판정을 보존하고
550ms 이내 5축 정지 여부는 별도 진단으로만 기록한다.
"""
import re
import time

from learning.action_execution import checked_record, finite, selected_outputs
from learning.dual_view_policy import Catalog, VisualControl, usable
from learning.open_side_approach import LEGACY_SIDE_VIEW

LABEL = 'elbow/down'
COMMAND = dict(motor=3, kind='pulse', percent=0, pwm=95, targetDegrees=0, durationMs=540)
MENU = {'base/left', 'base/right', 'wrist/up', 'wrist/down', 'elbow/up', LABEL,
        'gripper/open', 'gripper/close', 'shoulder/up'}
FIELDS = ('sx', 'sy', 'nx', 'ny', 'gap', 'leftMargin', 'rightMargin', 'objectWidth', 'objectHeight')


class PoweredElbowCatalog(Catalog):
    """Keep the full directional comparison. Commission just the short measurement."""

    def __init__(self, plan, profiles):
        if (plan.get('poweredElbowMeasurement') != COMMAND
                or plan.get('maxActions') != 1 or plan.get('seconds') != 20
                or plan['external']['viewConfigurationId'] != LEGACY_SIDE_VIEW
                or plan.get('scene', {}).get('object') != 'pink-prism'
                or plan.get('responsePolicy', {}).get('approachEvaluation') != 'close_coordinates'
                or plan.get('maxAge') != .69 or plan.get('maxSkew') != .69
                or plan.get('minDispatchVisualReserve') != .4
                or not plan.get('gripperSerial') or set(profiles) != MENU
                or profiles[LABEL]['command'] != dict(COMMAND, durationMs=550)
                or any(plan.get(key) is not True for key in (
                    'useDevicePoseLimits', 'poseAwareCandidates', 'ackAlignedGripperCapture',
                    'asyncActionLookup', 'overlapPoseWithCapture', 'refreshExpiredDispatch'))
                or any(key in plan for key in ('shoulderEntryMeasurement', 'elbowResponseMeasurement',
                    'wristResponseMeasurement', 'developmentPick', 'terminalPickVerification'))):
            raise ValueError('invalid_powered_elbow_measurement')
        self.entry_cursor = plan.get('poweredElbowStartCursor')
        boot = plan.get('controllerBootId')
        if (type(self.entry_cursor) is not int or not 5 <= self.entry_cursor < 2**32
                or not isinstance(boot, str) or not re.fullmatch('[0-9a-f]{32}', boot)):
            raise ValueError('powered_elbow_epoch_required')
        self.measurement_id = f'powered-m3-{boot}-{self.entry_cursor}'
        self.full = Catalog(profiles)
        super().__init__({LABEL: dict(command=COMMAND.copy())})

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
    def feedback(self, label, boundary, trace=None, *, admitted_pair=None, active_context=False):
        if trace is None:
            trace = []
        base = super().feedback(label, boundary, trace, admitted_pair=admitted_pair, active_context=active_context)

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


def timing(result, cursor):
    action = result['action']
    req = action['request']
    rec = checked_record(action['record'], req)
    if (req['commandId'] != f"powered-m3-{req['bootId']}-{cursor}"
            or result['executionState'] != 'known_terminal' or result['commandId'] != req['commandId']
            or result['actionLabel'] != LABEL or result.get('replayed') or result['automaticRetry']
            or any(req[k] != v for k, v in COMMAND.items()) or rec['state'] not in ('completed', 'timed_out')):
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
    return dict(terminal=rec['state'], controllerElapsedMs=rec['elapsedMs'],
                firstZeroMs=offsets[-6], lastOffMs=offsets[-1], firstDriveMs=offsets[0],
                offWithin550Ms=offsets[-1] <= 550, terminalWithin550Ms=rec['elapsedMs'] <= 550,
                livePairs=len(feedback),
                normal=bool(feedback) and rec['state']=='completed' and not result.get('cancelAttempted'),
                trainingEligible=False, formalTrials=0)


def after_off(control, pose, result, publish, catalog, *, sleep=time.sleep):
    """Save fresh two-view observations after a known stop, including failed trials."""
    angle, boundary = pose()
    boundary = max(boundary, result['action']['outputOffHostBounds']['latest'])
    publish(catalog.eligible_at(angle), boundary)
    pairs = []
    until = control.clock()+3
    while control.clock() < until and len(pairs) < 4:
        sample = control.latest()
        if sample and sample.get('fault'):
            break
        if (usable(sample, boundary, control.clock(), control.age, control.skew)
                and sample.get('candidateVerifiedOffAt') == boundary
                and not sample.get('activeCommandId') and not sample.get('closeCommandId')
                and all(finite((sample.get('features') or {}).get(k)) for k in FIELDS)
                and all(sample[k] != other[k] for other in pairs for k in ('frameId','nearFrameId'))):
            pairs.append(sample)
        sleep(.02)
    return dict(boundary=boundary, pairs=pairs, complete=len(pairs)==4, finalPose=pose())


def observe_result(control, pose, result, publish, catalog):
    rec = result['action']['record']
    evidence = dict(commandId=result['commandId'], terminal=rec['state'], reason=rec['reason'],
                    complete=False, trainingEligible=False, formalTrials=0)
    if rec['state'] in ('completed', 'timed_out') and not result.get('cancelAttempted'):
        evidence['timing'] = timing(result, catalog.entry_cursor)
        try:
            evidence.update(after_off(control, pose, result, publish, catalog))
        except Exception as exc:
            evidence['postOffError'] = type(exc).__name__
    return evidence

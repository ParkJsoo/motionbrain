"""탁상 닫기·부분 열기 취소 후 수동 구간과 별도 정상 열기를 대조하는 무구동 재생.

호출자는 같은 잠금의 원장과 원본 대조를 마친 영상 판독·조회 시각을 공급한다.
기존 부분 열기 지시를 재사용하지 않으며 예약·전송·재시도·잠금 변경 경로가 없다.
"""
import numpy as np

from learning.action_execution import SEQUENCE_V2, finite, verified_release_output
from learning.action_journal import digest
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json
from learning.cancelled_grip import _cancelled, _observations, _pair
from learning.device_adapter import DeviceReadError
from learning.dual_view_policy import VisualControl, usable
from learning.m3_maintenance import _hex, _require
from learning.m3_sequence_maintenance import SCHEMA, _forward, _manual_history, _review, verify_setup
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.partial_release import PartialReleasePolicy, _visible
from learning.pre_lift import MAX_STOP_DRIFT_DEG
from learning.sequence_approach import JITTER
from learning.supervised_transport import SequencePort
from learning.table_cycle_audit import _feedback
from learning.table_grip import (OPEN, _closing_progress, grip_contract, grip_profile, overlap,
                                 stable, stationary_object)


def _maintenance(db, boot, rows):
    record = db.execute('SELECT sha256, proof_json FROM m3_sequence_maintenance WHERE boot_id=?',
                        (boot,)).fetchone()
    _require(record and not db.execute('SELECT 1 FROM withdrawn_v2_setup WHERE boot_id=?', (boot,)).fetchone(),
             'recovery_maintenance_missing')
    proof = _decode_json(record[1].encode())
    verify_setup(proof, boot)
    _require(digest(proof) == record[0] and proof['schemaVersion'] == SCHEMA
             and proof['commandCount'] == len(rows) and proof['snapshotSha256'] == digest(rows),
             'recovery_maintenance_changed')
    return proof


def _history(db, rows, resolutions, plan):
    contract = grip_contract(plan)
    event = contract['cancelledClose']
    n = len(rows) if rows[-1]['result'].get('cancelConfirmed') is True else len(rows)-1
    prior = rows[:n]
    _require(n >= 2, 'recovery_history_missing')
    close, result = _cancelled(prior[:-1], event['receipt'])
    opening = prior[-1]
    attempted = opening['request']['action']
    boot = plan['controllerBootId']
    _require(close['bootId'] == event['priorBoot'] and attempted['bootId'] == boot
             and opening['request']['sequenceProfile'] == SEQUENCE_V2
             and opening['phase'] == 'known_terminal' and opening['result']['cancelConfirmed'] is True
             and opening['result']['action']['record']['state'] == 'cancelled'
             and opening['result']['action']['record']['ordinal'] == 1
             and all(attempted[k] == v for k, v in grip_profile(OPEN)['command'].items()),
             'cancelled_partial_release_required')
    proof = _maintenance(db, boot, prior[:-1])
    _require(digest(proof) == event['maintenanceSha256'] and digest(prior[:-1]) == event['historySha256'],
             'cancelled_close_history_changed')
    parent = proof['cancelledHistory'][close['bootId']]
    _require(parent['terminalRecord'] == dict(result['action']['record'], taskSuccess=None, visuallySettled=None),
             'cancelled_close_record_changed')
    _observations(close, result, parent, event['receipt'], event['admission'], event['settled'],
                  event['snapshots'], {})

    records = [p for p in _manual_history(db) if p['commandCount'] >= n-1]
    _require(len(records) == 1 and records[0]['commandCount'] == n and records[0]['previousCursor'] == 5,
             'manual_checkpoint_required')
    manual = records[0]
    current = manual['bootId']
    setup = _maintenance(db, current, prior)
    _require(setup['cancelledHistory'][boot]['terminalRecord'] == dict(
        opening['result']['action']['record'], taskSuccess=None, visuallySettled=None),
        'cancelled_release_record_changed')
    _, cursor, ordinal = _review(db, rows, resolutions, current)
    outputs = manual['evidence']['outputs']
    nonzero = [e for e in outputs['entries'][5-outputs['dropped']:] if e['pwm']]
    signs = [e['pwm'] > 0 for e in nonzero]
    _require(nonzero and all(e['motor'] == 1 for e in nonzero)
             and not signs[0] and signs[-1] and signs == sorted(signs), 'manual_grip_sequence_required')
    _require(ordinal == 1+len(rows)-n, 'recovery_action_count_changed')
    external = plan['external']
    _require(external['viewConfigurationId'] == LEGACY_SIDE_VIEW and _hex(external['configurationSha256'], 64),
             'recovery_view_required')
    return dict(manualAtMs=manual['evidence']['outputStatus']['uptimeMs'], angle=contract['shoulderDeg'],
                configurationSha256=external['configurationSha256'], boot=current, cursor=cursor,
                manualCursor=outputs['entries'][-1]['sequence'],
                historySha256=digest(prior), manualSha256=digest(manual),
                maintenanceSha256=digest(setup), count=n, anchor=contract['openReference'],
                closeId=close['commandId'], cancelledId=attempted['commandId'])


def _aligned(row):
    ext, near = row['extClock'], row['nearClock']
    _require(near['sourceEarliest'] <= ext['sourceEarliest'] <= ext['sourceLatest'] <= near['sourceLatest'],
             'recovery_pair_time_mismatch')


def _stationary(window, history, camera, cursor, previous, after):
    off, end = window['off'], window['endOff']
    angles = []
    uptime = history['manualAtMs']
    for s in (off, end):
        state = s['state']
        _require(finite(s['at']) and s['at'] > after and state['shoulderAngle']['active'] is False
                 and state['state'] in ('IDLE', 'ARMED') and state['state'] == off['state']['state'],
                 'recovery_off_unverified')
        BoundedActionHTTP.verify_off_cursor(state, history['boot'], cursor, state=state['state'])
        _require(_forward(uptime, state['uptimeMs']) and uptime != state['uptimeMs'], 'recovery_stale_off')
        uptime = state['uptimeMs']
        angles.append(SequencePort._shoulder_angle(state))
        _require(abs(angles[-1]-history['angle']) <= .4, 'recovery_table_pose_changed')
    pairs = window['pairs']
    _require(len(pairs) == 2 and _hex(camera, 32) and window['cameraBoot'] == camera
             and window['configurationSha256'] == history['configurationSha256']
             and window['manualSha256'] == history['manualSha256']
             and window['maintenanceSha256'] == history['maintenanceSha256'],
             'recovery_epoch_changed')
    _pair(pairs, camera, off['at'], end['at'])
    a, b = [p['features'] for p in pairs]
    for p in pairs:
        _aligned(p)
        _require(p['candidateVerifiedOffAt'] == off['at'] and p['previousCommandId'] == previous
                 and _visible(history['anchor'], p['features']), 'recovery_scene_unverified')
    _require(stable(a, b, 'table_release') and stationary_object(a, b)
             and abs(angles[0]-angles[1]) <= MAX_STOP_DRIFT_DEG, 'recovery_scene_unstable')
    return angles


class _Progress(PartialReleasePolicy):
    """기존 양쪽 턱·외부 끝점·제동 검사만 재사용한다. 명령 선택은 하지 않는다."""
    def __init__(self, anchor, start):
        self.anchor, self.start = anchor, start
        self.sync = np.zeros(5)
        self.peak = np.zeros(9)
        self.returned = self.braking = False
        self.open_clearance = None
        self.progress = 0
        self.label = OPEN

    def check(self, f, *, stopped):
        _require(_visible(self.anchor, f) and not (f.get('closingExtension') and (stopped or self.returned))
                 and self._progress(f), 'recovery_motion_unverified')
        if not f.get('closingExtension'):
            self.returned = True
        if stopped:
            _require(f['gap']-self.start['gap'] >= 20 and self.peak[:4].min() > JITTER
                     and min(f['leftMargin'], f['rightMargin']) >= 3, 'release_unverified')
            return
        if self.anchor['gap']-f['gap'] <= 6:
            self.braking = True
        return self._moving(self.start, f).get('motionDecision')


def _follow(old, new):
    for frame, clock in [('frameId', 'extClock'), ('nearFrameId', 'nearClock')]:
        a, b = [p[frame].rpartition(':') for p in (old, new)]
        _require(a[0] == b[0] and int(a[2]) < int(b[2])
                 and old[clock]['sourceLatest'] < new[clock]['sourceEarliest']
                 and old['decidedAt'] < new['decidedAt'], 'recovery_frame_reused')


def _release(history, before, angles, result, release):
    cid = result['commandId']
    action = result['action']
    receipt = release['receipt']
    start, stop = action['startHostBounds'], action['outputOffHostBounds']
    ids = [[p['frameId'], p['nearFrameId']] for p in before['pairs']]
    _require(not any(k in receipt for k in ('transitionOutputError', 'observationExpiredAt', 'closeTransitionBlocked'))
             and all('sideStop' not in item and item['decision'] != 'cancel' for item in receipt['motionFeedback'])
             and _forward(before['endOff']['state']['uptimeMs'], action['record']['startedAtMs'])
             and all(finite(t[k]) for t in (start, stop) for k in ('earliest', 'latest'))
             and start['earliest'] == stop['earliest']
             and stop['latest']-start['earliest']+.001 >= action['record']['elapsedMs']/1000
             and receipt['actionLabel'] == OPEN and all(digest(receipt[k]) == digest(v) for k, v in result.items())
             and receipt['admissionPairs'] == receipt['alignedPoseAdmissions'][-1] == ids
             and receipt['offConfirmedAt'] == before['off']['at']
             and before['endOff']['state']['state'] == 'ARMED'
             and start['clockId'] == stop['clockId'] == before['clockId']
             and before['endOff']['at'] <= start['earliest'] <= start['latest'] < stop['latest']
             and all(p['action'] == p['modelAction'] == p.get('policyAction', OPEN) == OPEN
                     and usable(p, before['off']['at'], start['earliest'], .29, .69) for p in before['pairs']),
             'recovery_dispatch_unverified')
    ack = start['latest']
    prev = before['pairs'][-1]
    monitor = _Progress(history['anchor'], prev['features'])
    active = release['active']
    _require(active and receipt['observedRunningPairs'] == len(active), 'recovery_running_pairs_missing')
    # 원래 감시 루프의 첫 관측 기한, 이견 누적, 계획 정지와 타이머 경합을 다시 검증한다.
    pairs = {(p['frameId'], p['nearFrameId']): p for p in before['pairs']+active}
    _feedback({}, receipt, pairs, prev, start, stop['latest'], VisualControl(lambda: None, .69, .69))
    for row in active:
        _follow(prev, row)
        _aligned(row)
        _require(row['activeCommandId'] == cid and row['activeAcknowledgedAt'] == ack
                 and not row.get('unsafeMotionCommandId') and not row.get('fault')
                 and usable(row, ack, row['decidedAt'], .69, .69)
                 and row['decidedAt'] <= stop['latest']
                 and row['motionDecision'] == monitor.check(row['features'], stopped=False)
                 and (row['motionDecision'], row['reason'], row['action']) in (
                     ('continue', 'visual_continue', OPEN), ('planned_stop', 'visual_brake', 'hold'))
                 and row['action'] == row['modelAction'] == row.get('policyAction', row['action']),
                 'recovery_monitoring_failed')
        prev = row
    _require(monitor.braking == (result.get('plannedStopAttempted') is True),
             'recovery_stop_unverified')
    after = release['after']
    _require(after['clockId'] == before['clockId']
             and _forward(action['record']['endedAtMs'], after['off']['state']['uptimeMs']), 'recovery_clock_changed')
    final = _stationary(after, history, before['cameraBoot'], history['cursor'], cid, stop['latest'])
    _require(max(angles+final)-min(angles+final) <= MAX_STOP_DRIFT_DEG, 'recovery_shoulder_moved')
    _follow(prev, after['pairs'][0])
    for p in after['pairs']:
        _require(p['action'] == 'hold' and usable(p, after['off']['at']+.6, after['endOff']['at'], .69, .69),
                 'recovery_settling_required')
        monitor.check(p['features'], stopped=True)


def review(db, rows, resolutions, cancelled_plan, *, before=None, release=None):
    """원장 대조 후 전송 전 두 쌍과 선택적 정상 열기 이력을 재생한다. 판정은 실행 권한이 아니다."""
    report = dict(action='hold', historyVerified=False, openingRoomVerified=False,
                  releaseOutputVerified=False, separationVerified=False, recoveryVerified=False,
                  executionAuthorized=False, controlEligible=False, trainingEligible=False)
    try:
        history = _history(db, rows, resolutions, cancelled_plan)
        report.update(historyVerified=True, **{k: history[k] for k in (
            'count', 'manualCursor', 'cursor', 'manualSha256', 'maintenanceSha256', 'historySha256')})
        completed = len(rows) == history['count']+1
        if completed:
            result = rows[-1]['result']
            _require(result['commandId'] not in (history['closeId'], history['cancelledId'])
                     and result['action']['outputSequenceBounds']['first'] == history['manualCursor']+1
                     and verified_release_output(result), 'normal_open_unverified')
            report['releaseOutputVerified'] = True
        _require(before is not None, 'fresh_post_manual_observations_required')
        angles = _stationary(before, history, before['cameraBoot'], history['manualCursor'], None, 0)
        anchor = history['anchor']
        for p in before['pairs']:
            f = p['features']
            _require(overlap(f['sideOverlapDepth'], f['height']) and anchor['gap']-f['gap'] >= 20
                     and _closing_progress(anchor, f), 'opening_room_unverified')
        _require(all(usable(p, before['off']['at'], before['endOff']['at'], .29, .69)
                     for p in before['pairs']), 'recovery_dispatch_reserve_required')
        report['openingRoomVerified'] = True
        _require(completed and release is not None, 'normal_open_evidence_required')
        _release(history, before, angles, result, release)
        report.update(separationVerified=True, recoveryVerified=True, reason='recovery_evidence_verified')
    except (ValueError, DeviceReadError) as exc:
        report['reason'] = str(exc) if str(exc).isidentifier() else 'invalid_recovery_evidence'
    except (KeyError, IndexError, TypeError, AttributeError, OverflowError):
        report['reason'] = 'invalid_recovery_evidence'
    return report

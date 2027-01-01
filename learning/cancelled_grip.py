"""취소된 V2 탁상 닫기의 정비 전 기록 대조 전용. 열기 제안이나 실행 허용은 반환하지 않는다."""

from learning.action_execution import SEQUENCE_V2, V2_CLOSE_PREFIX, finite
from learning.action_journal import digest
from learning.dual_view_policy import usable
from learning.m3_maintenance import _require
from learning.m3_sequence_maintenance import verify_cancelled_before
from learning.sequence_approach import JITTER
from learning.stationary_pick_policy import UNRESOLVED_PX
from learning.table_grip import (CLOSE, centered, close_geometry_blockers, overlap,
                                 stable, stationary_object, table_scene)


def _pair(rows, camera, boundary, deadline):
    a, b = rows
    for item in rows:
        _require(item['nearFrameId'].rpartition(':')[0] == camera, 'camera_boot_changed')
        _require(usable(item, boundary, item['decidedAt'], .69, .69)
                 and item['decidedAt'] <= deadline and usable(item, boundary, deadline, .69, .69)
                 and not item.get('fault') and all(item.get(k) is None for k in (
                     'activeCommandId', 'activeAcknowledgedAt', 'closeCommandId', 'unsafeMotionCommandId')),
                 'pair_time_or_activity')
    _require(a['decidedAt'] < b['decidedAt'], 'pair_order')
    for field, clock in [('frameId', 'extClock'), ('nearFrameId', 'nearClock')]:
        old, new = (r[field].rpartition(':') for r in rows)
        _require(old[0] and old[0] == new[0] and int(old[2]) < int(new[2])
                 and a[clock]['sourceLatest'] < b[clock]['sourceEarliest'], 'pair_order')
        if field == 'frameId':
            _require(int(new[2]) == int(old[2])+1, 'pair_gap')


def _cancelled(rows, receipt):
    _require(rows and rows[-1]['phase'] == 'known_terminal', 'terminal_required')
    last = rows[-1]
    req = last['request']['action']
    _require(last['request']['sequenceProfile'] == SEQUENCE_V2 and req['commandId'].startswith(V2_CLOSE_PREFIX)
             and req['motor'] == 1 and req['kind'] == 'pulse' and req['pwm'] == -153
             and req['durationMs'] == 1500, 'table_close_required')
    result = last['result']
    _require(result['cancelConfirmed'] is True and result['action']['record']['state'] == 'cancelled',
             'confirmed_cancel_required')
    _require(receipt['actionLabel'] == CLOSE and receipt['commandId'] == req['commandId']
             and all(digest(receipt[k]) == digest(v) for k, v in result.items()), 'receipt_mismatch')
    return req, result


def _observations(req, result, before, receipt, approach, settled, snapshots, report):
    first, last = snapshots
    camera = first['cameraBoot']
    _require(camera and first['at'] < last['at'], 'snapshot_order')
    for sample in snapshots:
        status = sample['status']
        _require(sample['cameraBoot'] == camera and sample['leases']['bootId'] == req['bootId']
                 and digest(sample['actions']) == digest(before['capability'])
                 and digest(sample['outputs']) == digest(before['outputs']), 'snapshot_epoch_changed')
        _require(status['state'] == 'IDLE' and status['motorEnabled'] is False
                 and status['lastCommand']['type'] == 'disarm' and status['lastCommand']['success'] is True
                 and sample['leases']['opsArmed'] is False
                 and set(status['motors']) == {'M1', 'M2', 'M3', 'M4', 'M5'}
                 and all(not (m['enabled'] or m['speed'] or m['directionBits'] or m['pwmDutyRaw'])
                         for m in status['motors'].values()), 'idle_off_unverified')
    report['unchangedOutputs'] = True

    # 실제 전송 직전 채택된 두 쌍을 시간순으로 찾는다. 다른 시점의 좋은 프레임으로 교체하지 않는다.
    ids = receipt['admissionPairs']
    frames = [[r['frameId'], r['nearFrameId']] for r in approach]
    _require(len(ids) == 2 and receipt['alignedPoseAdmissions'][-1] == ids
             and all(frames.count(i) == 1 for i in ids)
             and frames.index(ids[1]) == frames.index(ids[0])+1, 'admission_mismatch')
    pair = [approach[frames.index(i)] for i in ids]
    off = receipt['offConfirmedAt']
    _require(finite(off) and off > 0 and all(t['candidateVerifiedOffAt'] == off for t in pair),
             'admission_off_mismatch')
    _pair(pair, camera, off, result['action']['startHostBounds']['earliest'])
    a, b = [t['features'] for t in pair]
    _require(all(t['action'] == CLOSE and t['reason'] == 'table_close_trial'
                 and t['features']['sideTracking'] == 'paired_markers'
                 and not close_geometry_blockers(t['features']) and centered(t['features'])
                 and table_scene(a, t['features']) for t in pair)
             and stable(a, b) and stationary_object(a, b), 'open_pose_unverified')
    report['openPoseVerified'] = True

    _require(len(settled) >= 2, 'stopped_pair_missing')
    stop = settled[-2:]
    _pair(stop, camera, result['action']['outputOffHostBounds']['latest']+.6, stop[-1]['decidedAt'])
    for key in ('nearFrameId', 'frameId'):
        old, new = (t[key].rpartition(':') for t in (pair[1], stop[0]))
        _require(old[0] != new[0] or int(new[2]) > int(old[2]), 'reused_frame')
    _require(all(t['action'] == 'hold' and t.get('features') for t in stop), 'stopped_landmarks_missing')
    for t in stop:
        f = t['features']
        distances = f['contourDistances']
        _require(f['bothVisible'] is True and f['sideTracking'] == 'paired_markers' and len(distances) == 2
                 and all(finite(d) and d >= 0 for d in distances)
                 and overlap(f.get('sideOverlapDepth'), f['height'])
                 and table_scene(b, f), 'stopped_geometry_unverified')
        _require(stationary_object(b, f), 'object_moved')
        _require(min(a['gap'], b['gap'])-f['gap'] >= 20, 'opening_room_unverified')
        _require(min(distances) > UNRESOLVED_PX, 'contact_unresolved')
        left, right = (x-y for x, y in zip(b['contourDistances'], distances))
        _require(min(left, right) > JITTER and abs(left-right) <= 2*JITTER
                 and abs(b['gap']-f['gap']-left-right) <= 2*JITTER, 'bilateral_change_unverified')
    _require(stable(stop[0]['features'], stop[1]['features'], 'partial_release'), 'stopped_pose_unstable')
    report['stoppedPoseVerified'] = True


def review(db, rows, resolutions, before, receipt, approach, settled, snapshots):
    """같은 잠금 아래의 원장과 저장된 영상 판독을 대조한다. 원본 해시 검증은 호출자의 몫이다."""
    report = dict(cancelVerified=False, unchangedOutputs=False, openPoseVerified=False,
                  stoppedPoseVerified=False, controlEligible=False, trainingEligible=False,
                  executionAuthorized=False, reason='cancelled_close_release_unsupported')
    try:
        req, result = _cancelled(rows, receipt)
        verify_cancelled_before(db, rows, resolutions, before)
        report['cancelVerified'] = True
        _observations(req, result, before, receipt, approach, settled, snapshots, report)
    except ValueError as exc:
        report['reason'] = str(exc) if str(exc).isidentifier() else 'invalid_evidence'
    except (KeyError, IndexError, TypeError, AttributeError, OverflowError):
        report['reason'] = 'invalid_evidence'
    return report

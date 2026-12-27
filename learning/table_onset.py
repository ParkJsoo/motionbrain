"""계획 정지 후 진전이 없었던 근접 M4의 별도 단일 기동 시험."""
import re
from pathlib import Path

import cv2
import numpy as np

from learning.action_execution import checked_record, finite
from learning.autonomous_output import SERVO_PREFIX
from learning.dual_view_policy import VisualControl, transition_output, usable
from learning.sequence_approach import JITTER
from learning.table_calibration import calibrated, open_gap
from learning.table_grip import centered, stable, stationary_object
from learning.visual_servo import _near, reserves


def check_contract(route):
    step = route['settledOnset']
    if ('calibration' not in route or not isinstance(step, dict)
            or set(step) != {'commandId', 'startDeg', 'settledDeg', 'before', 'after', 'images'}
            or not isinstance(step['commandId'], str)
            or not re.fullmatch(SERVO_PREFIX+'[a-f0-9]{24}', step['commandId'])
            or not all(finite(step[k]) for k in ('startDeg', 'settledDeg'))
            or abs(step['startDeg']-step['settledDeg']) > .4):
        raise ValueError('invalid_settled_onset')
    for name in ('before', 'after'):
        pair = step[name]
        if (not isinstance(pair, list) or len(pair) != 2 or not all(
                isinstance(p, dict) and isinstance(p.get('features'), dict)
                and all(isinstance(p.get(k), str) and p[k] for k in ('frameId', 'nearFrameId'))
                and not any(p.get(k) for k in ('activeCommandId', 'closeCommandId', 'unsafeMotionCommandId'))
                and usable(p, p.get('candidateVerifiedOffAt'), p.get('decidedAt'), .69, .69) for p in pair)
                or not VisualControl._independent(*pair) or pair[0]['decidedAt'] >= pair[1]['decidedAt']):
            raise ValueError('invalid_onset_observations')
    if any(len({p[k] for p in step['before'] + step['after']}) != 4 for k in ('frameId', 'nearFrameId')):
        raise ValueError('duplicate_onset_observations')


def verified_parent(catalog, rows, boot, cursor):
    """현 부팅 첫 하강의 실제 출력과 정지 이후 관측을 대조한다. 진전 표본에는 넣지 않는다."""
    from learning.table_depth import SHOULDER
    step = catalog.depth['settledOnset']
    cid = step['commandId']
    if not rows or rows[-1]['phase'] != 'known_terminal' or rows[-1]['commandId'] != cid:
        raise ValueError('onset_terminal_missing')
    row = rows[-1]
    result = row['result']
    req = catalog.request(SHOULDER, step['startDeg'], boot, cid)
    if (req != row['request']['action'] or result.get('executionState') != 'known_terminal'
            or result.get('plannedStopConfirmed') is not True or result.get('plannedStopAttempted') is not True
            or result.get('cancelAttempted') or result.get('automaticRetry') is not False):
        raise ValueError('onset_command_changed')
    rec = checked_record(result['action']['record'], req)
    out = transition_output(result, SHOULDER, req, 5, None)
    start = result['action']['startHostBounds']['earliest']
    if (rec['ordinal'] != 1 or rec['state'] != 'completed' or rec['reason'] != 'planned_stop'
            or not rec['outputOff'] or rec['targetReached'] or out['last'] != cursor
            or rec['elapsedMs'] > catalog.timings[SHOULDER]['cutoffMs']
            or any(abs(result['m4PreflightEvidence'][k]['json']['shoulderAngle']['angleDeg']
                       - step['startDeg']) > .4 for k in ('fullStatusReceipt', 'collectionStatusReceipt'))
            or not all(p['decidedAt'] <= start and usable(p, p['candidateVerifiedOffAt'], start, .69, .69)
                       for p in step['before'])
            or step['after'][0]['candidateVerifiedOffAt'] < out['off']
            or not all(usable(p, out['off']+1.2, p['decidedAt'], .69, .69) for p in step['after'])):
        raise ValueError('unverified_onset_stop')
    return rows[:-1], 5


def room(policy, f):
    # 남은 7~8px와 이전 한 번의 하강으로 생긴 변위를 따로 검사한다.
    step = policy.contract['depthRoute']['settledDescent']
    gain = max(max(p['distalDepth']) for p in step['after']) - min(
        min(p['distalDepth']) for p in step['before'])
    slope, drift, loss = policy.descent_limits
    return (0 < min(f['distalDepth']) < 70 and max(f['distalDepth']) + gain <= 97
            and f['sy'] + gain <= 82 and f['sx'] + slope*gain + JITTER < f['width']/2
            and abs(f['rawNear']['nx']) + drift <= 4.25
            and min(reserves(f, (slope, drift, loss))) >= 0)


def still(a, b):
    # 손목 이격용 하단 보정이 원본 물체 높이 변화나 상자 이동을 가리면 안 된다.
    return (stable(a, b, 'shoulder_reentry') and stationary_object(a, b)
            and stable(a, b, 'realign_with_wrist'))


def load_anchors(samples, images):
    from learning.dual_view_capture import verified
    from learning.table_calibration import registered_anchors, verify_fixed_fingers
    if (not isinstance(images, dict) or set(images) != {'reference', 'sha256', 'sources'}
            or not isinstance(images['sources'], list) or len(images['sources']) != 2):
        raise ValueError('invalid_onset_images')
    data = verified(Path(images['reference']), images['sha256'])
    ref = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
    if ref is None:
        raise ValueError('invalid_onset_reference')
    sources = [verified(Path(path), s['source']) for s, path in zip(samples, images['sources'])]
    anchors = registered_anchors(ref, samples, sources)
    verify_fixed_fingers(anchors, anchors[0])
    return anchors


def configure(policy, step):
    from learning.table_regrip import clear
    if any(abs(policy.contract['shoulderDeg']-step[k]) > .4 for k in ('startDeg', 'settledDeg')):
        raise ValueError('onset_angle_changed')
    refs = list(policy.start_pair)
    for p in step['before'] + step['after']:
        f = p['features']
        raw = f.get('rawNear')
        if (not isinstance(raw, dict) or calibrated(policy, dict(f, **raw)) != f
                or not all(still(a, f) for a in refs)
                or not clear(f) or not _near(f) or not centered(f) or not open_gap(policy, f)
                or not policy._room(f) or not room(policy, f)):
            raise ValueError('onset_pose_changed')
        refs.append(f)
    samples = policy.contract['depthRoute']['calibration']['samples']
    policy.onset_anchors = load_anchors(samples, step['images'])
    policy.start_pair = refs
    policy.recovery_reference = refs[-1]

"""탁상 재진입 전 남은 깊이와 측면 여유를 함께 비교한다. 단위는 영상 픽셀이다."""
import re

from learning.action_execution import checked_record
from learning.dual_view_policy import transition_output
from learning.sequence_approach import (JITTER, RIGHT_DRIFT_PX, _depth_verified, _jaw, _same_scene,
                                        observed_progress, side_progress)
from learning.table_grip import stable

UP, DOWN = 'wrist/up', 'elbow/down'
# 근접 M3 하강에서 깊이가 33px 증가하는 동안 측면으로 21px 이동했다.
# 이 값을 다음 이동의 예측값이나 물리적인 최대 변위로 간주하지 않는다.
SIDE_EXCURSION = RIGHT_DRIFT_PX[DOWN]


def adjustment_progress(a, b, label):
    sign = 1 if label == DOWN else -1
    return (observed_progress(a, b, label) and sign*(b['ny']-a['ny']) > JITTER
            and min(sign*(y-x) for x, y in zip(a['distalDepth'], b['distalDepth'])) > JITTER
            and abs(b['nx']) <= abs(a['nx'])+JITTER and (label != UP or side_progress(a, b)))


def route_scene(anchor, ref, f):
    # 기둥 윗변을 통과할 때도 같은 표식과 세 밝기의 말단 깊이가 필요하다.
    # 이격·복귀 경로만 부호 있는 높이를 쓰고 닫기에는 기존 탁상 검사를 쓴다.
    return (_same_scene(anchor, f) and _depth_verified(f) and f['height'] >= 2*f['width']
            and f['height'] > max(f['distalDepth'])+4 and -35 <= f['sy'] <= 82
            and -6 <= f['sx'] <= max(f['width']/2+4, ref['sx']+JITTER)
            and abs(f['nx']) <= 8 and abs(f['gap']-ref['gap']) <= JITTER
            and f['sideBox'][2:] == [f['width'], f['height']])


def path_history(contract, clear):
    path = contract['alignmentPath']
    if not isinstance(path, list) or len(path) > (8 if 'depthRoute' in contract else 4) or 'completedRelease' not in contract:
        raise ValueError('invalid_alignment_path')
    ref = last = contract['completedRelease']['settled']
    for item in path:
        if (not isinstance(item, dict) or set(item) != {'commandId', 'label', 'start', 'settled'}
                or item['label'] not in (UP, DOWN)
                or not re.fullmatch(r'seq-v2-[0-9a-f]{32}', item['commandId'])):
            raise ValueError('invalid_alignment_step')
        a, b = item['start'], item['settled']
        if (not stable(last, a, 'realign_with_wrist')
                or not all(route_scene(contract['openReference'], ref, f) and clear(f) for f in (a, b))
                or not adjustment_progress(a, b, item['label'])):
            raise ValueError('unverified_alignment_step')
        last = b
    return last


def checked_history(steps, slope):
    history = []
    for item in steps:
        history.append((item['label'], item['start']))
        error = route_error(history, item['settled'], slope)
        if error:
            raise ValueError(error)
    return history


def check_outputs(steps, rows, profiles, boot, cursor, *, first_ordinal=2):
    """같은 부팅의 연속된 정상 계획 정지만 이어받는다."""
    if len(rows) <= len(steps):
        raise ValueError('missing_alignment_history')
    for i, item in reversed(list(enumerate(steps))):
        row = rows[-1]
        if row['phase'] != 'known_terminal':
            raise ValueError('missing_alignment_terminal')
        result = row['result']
        label = item['label']
        request = dict(profiles[label]['command'], bootId=boot, commandId=item['commandId'])
        action = result['action']
        record = checked_record(action['record'], request)
        if (row['request']['action'] != request or result.get('cancelAttempted')
                or result.get('plannedStopAttempted') is not True or result.get('plannedStopConfirmed') is not True
                or record['state'] != 'completed' or record['reason'] != 'planned_stop'
                or not record['outputOff'] or record['ordinal'] != i+first_ordinal
                or result.get('automaticRetry') is not False):
            raise ValueError('unverified_alignment_output')
        prior_cursor = action['outputSequenceBounds']['first']-1
        proof = transition_output(result, label, request, prior_cursor, None)
        if proof['last'] != cursor:
            raise ValueError('discontinuous_alignment_history')
        rows, cursor = rows[:-1], prior_cursor
    return rows, cursor


def reserves(f, elbow_slope):
    # 시연 방향으로 남은 깊이를 채울 때와 근접 한 번의 횡이동을 따로 검사한다.
    remaining = max(0, 70-min(f['distalDepth']))
    room = f['width']/2-JITTER-f['sx']
    return dict(remainingDepthPx=remaining, goalRoomPx=room-elbow_slope*remaining,
                stepRoomPx=room-SIDE_EXCURSION)


def route_choice(policy, f, eligible, history):
    slopes = measured_slopes(history, f, policy.elbow_slope)
    if slopes is None:
        return policy.result('hold', 'unverified_alignment_response', f)
    elbow, wrist = slopes
    room = dict(reserves(f, elbow), elbowSlope=elbow, wristSlope=wrist)
    if (DOWN in eligible and room['remainingDepthPx'] > 0 and f['sx'] <= 12
            and min(room['stepRoomPx'], room['goalRoomPx']) >= 0
            and f['nx'] <= 0 and policy._room(f) and f['sy'] <= 42 and f['ny'] <= 32):
        return policy.result(DOWN, 'realign_with_elbow', f, **room)
    # 하강 횟수를 소진한 것이 이격의 이유가 되어서는 안 된다.
    if (UP in eligible and DOWN in eligible and (wrist is None or wrist > elbow) and f['nx'] < 0 and f['sx'] > JITTER
            and f['ny'] > 8 and f['sy'] > -35+JITTER
            and (min(room['stepRoomPx'], room['goalRoomPx']) < 0 or not policy._room(f)
                 or f['sy'] > 42 or f['ny'] > 32)):
        return policy.result(UP, 'realign_with_wrist', f, alignmentEdge=True, **room)
    return policy.result('hold', 'alignment_path_unavailable', f, **room)


def route_error(history, f, slope):
    """같은 깊이로 환산한 측면 여유와 중심을 비교해 왕복을 끊는다."""
    label, start = history[-1]
    if label == UP:
        # 이격 전까지 확인한 M3 기울기로 두 자세에 같은 비용을 적용한다.
        slopes = measured_slopes(history[:-1], start, slope)
        if slopes is None:
            return 'unverified_alignment_response'
        slope = slopes[0]
    elif max(f['sx']-start['sx'], _jaw(f)[0]-_jaw(start)[0]) > SIDE_EXCURSION+JITTER:
        return 'elbow_excursion_exceeded'
    for earlier, a in history[:-1]:
        if earlier == label:
            continue
        # 두 방향 모두 확인한다. 여러 펄스 뒤 더 오래된 출발점으로 돌아온 경우도 포함한다.
        gain = reserves(f, slope)['goalRoomPx']-reserves(a, slope)['goalRoomPx']
        if max(gain, abs(a['nx'])-abs(f['nx']), min(f['distalDepth'])-max(a['distalDepth'])) <= JITTER:
            return 'alignment_cycle_without_gain'
    if label == UP and reserves(f, slope)['goalRoomPx'] <= reserves(start, slope)['goalRoomPx']:
        return 'withdrawal_without_room_gain'
    return None


def measured_slopes(history, f, slope):
    # M3는 시연보다 더 많이 소진한 여유를 반영한다. M2는 누적 이격량으로 비교한다.
    # 정지 관측이 달라질 수 있어 전송 직전에도 같은 명령 시작점에서 재계산한다.
    retreat, lost = 0., 0.
    for i, (label, a) in enumerate(history):
        b = history[i+1][1] if i+1 < len(history) else f
        dx, dy = _jaw(b)-_jaw(a)
        if label == DOWN:
            depth = min(b['distalDepth'])-max(a['distalDepth'])
            if depth <= JITTER or dy <= JITTER:
                return None
            slope = max(slope, float(max(b['sx']-a['sx'], dx)/depth))
        else:
            depth = max(a['distalDepth'])-min(b['distalDepth'])
            if depth <= JITTER or dy >= -JITTER:
                return None
            retreat += float(min(a['sx']-b['sx'], -dx))
            lost += depth
    return slope, retreat/lost if lost else None


def motion_samples(history):
    # 정지 판단에 필요한 좌표만 별도 관측 프로세스에 전달한다.
    return [(label, {k: f[k] for k in ('sideBox', 'sx', 'sy', 'nx', 'distalDepth')}) for label, f in history]

"""목표각 수집의 정지 관측과 왕복 기록 검증. 장치 접근이나 구동 허가 없음."""
from bisect import bisect_left

from learning.action_execution import (canonical_request, checked_record, finite,
                                       output_snapshot_cursor, selected_output_window)
from learning.dual_view_policy import transition_output, usable


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def idle_angle(state):
    angle = state['shoulderAngle']
    motors = state['motors']
    require(state['state'] == 'IDLE' and state['motorEnabled'] is False
            and set(motors) == {f'M{i}' for i in range(1, 6)}
            and all(m['enabled'] is False and m['speed'] == 0 for m in motors.values())
            and all(state['teleop'][k] is False for k in ('deadman', 'controlActive'))
            and angle['active'] is False and angle['sensorFresh'] is True
            and angle['sensorReady'] is True and angle['sensorConnected'] is True
            and finite(angle['angleDeg']) and type(angle['ageMs']) is int and angle['ageMs'] >= 0,
            'idle_sensor_required')
    return angle['angleDeg']


OUTPUT_CAPACITY = 128  # AppliedOutputLog::CAPACITY


def snapshot(data, *, allow_rolled=False):
    cap, ring = data['cap'], data['ring']
    require(ring['clockDomain'] == 'controller_boot_millis' and ring['evidence'] == 'driver_write'
            and cap['active'] is False and cap['enabled'] is True and cap.get('stopOverrun', False) is False
            and ring['bootId'] == cap['bootId'] and (ring['dropped'] == 0 or
                 (allow_rolled and cap['profile'] == 'dual_view_sequence_v1'
                  and len(ring['entries']) == OUTPUT_CAPACITY))
            and len(ring['entries']) <= OUTPUT_CAPACITY
            and output_snapshot_cursor(ring) == data['cursor'], 'controller_snapshot')
    return idle_angle(data['state'])


def stationary_pairs(before, after, readings, rows, *, session, camera_boot, max_age, max_skew):
    """양 카메라 촬영이 시작되기 전에 수신한 센서만 연결한다."""
    start, end = snapshot(before), snapshot(after)
    require(before['cap'] == after['cap'] and before['ring'] == after['ring']
            and abs(start-end) <= .4, 'stationary_history_changed')
    require(all(finite(v) and 0 < v <= .69 for v in (max_age, max_skew)), 'invalid_time_budget')
    times, angles = [], []
    uptime = before['state']['uptimeMs']
    for sample in readings:
        state = sample['state']
        angle = idle_angle(state)
        require(finite(sample['start']) and finite(sample['end'])
                and (times[-1] if times else 0) < sample['start'] <= sample['end']
                and uptime < state['uptimeMs'] < after['state']['uptimeMs']
                and abs(angle-start) <= .4, 'unstable_sensor_series')
        uptime = state['uptimeMs']
        times.append(sample['end'])
        angles.append(angle)
    require(times and rows, 'empty_series')
    pairs, excluded = [], []
    previous = [-1, -1]
    for row in rows:
        ids = [row['frameId'], row['nearFrameId']]
        for i, prefix in enumerate((session, camera_boot)):
            source, _, number = ids[i].rpartition(':')
            require(source == prefix and number.isdecimal() and int(number) > previous[i],
                    'invalid_frame_sequence')
            previous[i] = int(number)
        require(not any(row.get(k) is not None for k in ('activeCommandId', 'activeAcknowledgedAt', 'closeCommandId', 'supervisedMotor')),
                'nonstationary_capture')
        if (row.get('fault') or not row.get('features')
                or not usable(row, 0, row['decidedAt'], max_age, max_skew)):
            excluded.append(dict(frames=ids, reason='invalid_pair'))
            continue
        earliest = min(row[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
        index = bisect_left(times, earliest)-1
        if index < 0:
            excluded.append(dict(frames=ids, reason='no_prior_reading'))
            continue
        sample = readings[index]
        age = row['decidedAt']-sample['start']+sample['state']['shoulderAngle']['ageMs']/1000
        if age > max_age:
            excluded.append(dict(frames=ids, reason='sensor_age'))
            continue
        pairs.append(dict(frames=ids, sensorIndex=index, angleDeg=angles[index], maxAgeSeconds=age))
    return dict(pairs=pairs, excluded=excluded, controlEligible=False, trainingEligible=False)


def _verified_output(before, result, after, *, allow_rolled=False):
    """단방향 구동과 정지 증거를 검증한다. 위치 정확도는 호출자가 별도로 판정한다."""
    start = snapshot(before, allow_rolled=allow_rolled)
    end = snapshot(after, allow_rolled=allow_rolled)
    action = result['action']
    req = canonical_request(action['request'])
    rec = checked_record(action['record'], req)
    require(req['kind'] == 'shoulder' and req['commandId'] == result['commandId']
            and req['bootId'] == before['cap']['bootId'] == after['cap']['bootId']
            and before['cap']['profile'] == after['cap']['profile']
            and rec['ordinal'] == before['cap']['recordCount'] + 1 == after['cap']['recordCount']
            and result['executionState'] == 'known_terminal' and result['dispatchAttempted'] is True
            and 'transitionOutputError' not in result and result['automaticRetry'] is False and not result.get('cancelAttempted')
            and not result.get('replayed') and not result.get('recoveredAfterReadError')
            and rec['state'] == 'completed' and rec['reason'] == 'target_reached'
            and rec['targetReached'] and rec['outputOff'] and rec['overrunMs'] == 0,
            'incomplete_shoulder_leg')
    # 이전 원본에서 밀려난 만큼만 앞을 자른다. 이번 동작의 출력은 하나도 잃을 수 없다.
    window = selected_output_window(after['ring'], rec, before['cursor'], before['ring']['dropped'])
    writes = window['entries']
    evicted = after['ring']['dropped'] - before['ring']['dropped']
    retained = before['ring']['entries'][evicted:]
    target = req['targetDegrees']
    bounds = action['outputSequenceBounds']
    require(action['outputLog'] == window
            and bounds == dict(first=before['cursor']+1, last=after['cursor'],
                               evidenceRef='host-journal:'+req['commandId'])
            and before['state']['uptimeMs'] <= rec['startedAtMs'] <= rec['endedAtMs']
            and rec['endedAtMs'] < after['state']['uptimeMs']-after['state']['shoulderAngle']['ageMs']
            and result['actionLabel'] == ('shoulder/down' if target < start else 'shoulder/up')
            and after['ring']['entries'] == retained + writes
            and target != start and any(e['pwm'] for e in writes),
            'shoulder_motion_unverified')
    transition_output(result, result['actionLabel'], req, before['cursor'], None)
    return dict(start=start, end=end, target=target, commandId=req['commandId'])


def audit_leg(before, result, after):
    """기존 왕복 판정. 오차 학습 자료가 이 검사를 대신하지 않는다."""
    leg = _verified_output(before, result, after)
    start, end, target = leg['start'], leg['end'], leg['target']
    require(abs(end-target) <= .4 and abs(end-start) > .4
            and (end-start)*(target-start) > 0, 'shoulder_motion_unverified')
    return leg


def audit_roundtrip(outbound, inbound):
    """분리된 과거 성공이나 중단 후 각도 근접을 왕복 성공으로 집계하지 않는다."""
    first = audit_leg(*outbound)
    second = audit_leg(*inbound)
    mid, resume = outbound[2], inbound[0]
    require(mid['cap'] == resume['cap'] and mid['ring'] == resume['ring']
            and first['commandId'] != second['commandId']
            and mid['state']['uptimeMs'] <= resume['state']['uptimeMs']
            and abs(first['end']-second['start']) <= .4
            and (first['end']-first['start'])*(second['end']-second['start']) < 0
            and abs(second['target']-first['start']) <= .4
            and abs(second['end']-first['start']) <= .4, 'disconnected_roundtrip')
    return dict(outbound=first, inbound=second, controlEligible=False, trainingEligible=False)

"""탁상 정렬을 유지한 채 M4로 깊이를 얻는다. 닫기는 실제 정지 영상으로만 허용한다."""
import re

from learning.action_execution import checked_record, finite
from learning.action_journal import digest
from learning.autonomous_output import SERVO_PREFIX
from learning.dual_view_policy import transition_output
from learning.postclose_cycle import M4_MIN_DELTA
from learning.artifacts import _decode_json
from learning.regrip_path import UP, DOWN, SIDE_EXCURSION, adjustment_progress, route_scene
from learning.sequence_approach import JITTER, _jaw, _same_scene, observed_progress
from learning.table_grip import CLOSE, after_grip, balanced_contours, centered, stable, stationary_object
from learning.visual_servo import _near, fit_limits, reserves, updated_limits

SHOULDER = 'shoulder/down'
FLOOR = 210.5


def depth_profile():
    return dict(motorDefaultSpeed=204, command=dict(kind='shoulder', motor=4, pwm=0,
                percent=75, targetDegrees=FLOOR, durationMs=1500))


def check_route(c, boot):
    r = c['depthRoute']
    if (not isinstance(r, dict) or set(r)-{'settledDescent', 'sideRecovery', 'recoveryRestart', 'calibration', 'settledOnset'} != {'releaseBoot', 'releaseCursor', 'maintenanceSha256', 'samples'}
            or not re.fullmatch('[a-f0-9]{32}', r['releaseBoot']) or r['releaseBoot'] in (boot, c['priorBoot'])
            or not re.fullmatch('[a-f0-9]{64}', r['maintenanceSha256'])
            or type(r['releaseCursor']) is not int or r['releaseCursor'] <= 5
            or not c.get('alignmentPath') or not isinstance(r['samples'], list) or not r['samples']):
        raise ValueError('invalid_table_depth_route')

    if 'settledDescent' in r:
        step = r['settledDescent']
        if (not isinstance(step, dict) or set(step) != {'source', 'before', 'after'}
                or not re.fullmatch(SERVO_PREFIX+'[a-f0-9]{24}', step['source'])):
            raise ValueError('invalid_settled_descent')
    if 'sideRecovery' in r:
        path = r['sideRecovery']
        if ('settledDescent' not in r or not isinstance(path, list) or not 2 <= len(path) <= 4
                or any(not isinstance(x, dict) or set(x) != {'commandId', 'label', 'before', 'after'}
                       or not re.fullmatch('seq-v2-[a-f0-9]{32}', x['commandId'])
                       or any(not isinstance(x[k], list) or len(x[k]) != 2 for k in ('before', 'after'))
                       for x in path)
                or [x['label'] for x in path] != [UP]*(len(path)-1)+[DOWN]):
            raise ValueError('invalid_side_recovery')
    if 'settledOnset' in r:
        from learning.table_onset import check_contract
        check_contract(r)
    if 'calibration' in r and 'recoveryRestart' not in r:
        raise ValueError('calibration_requires_restart')
    if 'recoveryRestart' in r:
        step = r['recoveryRestart']
        if ('sideRecovery' not in r or not isinstance(step, dict)
                or set(step) != {'priorBoot', 'priorCursor', 'maintenanceSha256'}
                or not isinstance(step['priorBoot'], str) or not re.fullmatch('[a-f0-9]{32}', step['priorBoot'])
                or step['priorBoot'] in (boot, r['releaseBoot'], c['priorBoot'])
                or type(step['priorCursor']) is not int or step['priorCursor'] <= 5
                or not isinstance(step['maintenanceSha256'], str)
                or not re.fullmatch('[a-f0-9]{64}', step['maintenanceSha256'])):
            raise ValueError('invalid_recovery_restart')


def recovery_pose(policy, route):
    """횡이동 한도를 초과한 종료는 진전으로 인정하지 않는다. 이격 출발점만 복원한다."""
    from learning.table_regrip import clear
    ref = policy.contract['completedRelease']['settled']
    last = route['settledDescent']['after'][-1]
    for step in route['sideRecovery']:
        before, after = step['before'], step['after']
        if (not all(stable(last, f, 'realign_with_wrist') for f in before)
                or not all(stable(*pair, 'realign_with_wrist') for pair in (before, after))
                or not all(clear(f) and _near(f) and route_scene(policy.anchor, ref, f) for f in before+after)
                or not all(adjustment_progress(before[-1], f, step['label']) for f in after)):
            raise ValueError('recovery_scene_changed')
        last = after[-1]
    if not all(centered(f) and f['sx']-before[-1]['sx'] > SIDE_EXCURSION+JITTER
               and f['sx'] >= f['width']/2-JITTER and f['nx'] < 0 for f in after):
        raise ValueError('unverified_side_excursion')
    return last


def resume_descent(catalog, rows, records):
    """새 부팅만 실행 근거로 쓴다. 이전 부팅에서는 명령·각도·출력 이력만 읽는다."""
    step = catalog.depth['settledDescent']
    row = rows[-1]
    result = row['result']
    req = row['request']['action']
    old = req['bootId']
    if (row['phase'] != 'known_terminal' or req['commandId'] != step['source']
            or old in (catalog.boot, catalog.depth['releaseBoot'])
            or result.get('plannedStopConfirmed') is not True or result.get('plannedStopAttempted') is not True
            or result.get('cancelAttempted') or result.get('automaticRetry') is not False):
        raise ValueError('unverified_descent_terminal')
    # 중간의 빈 부팅도 같은 원장인지 대조한다. 실제 출력이 추가된 구간은 건너뛰지 않는다.
    snapshots = {True: digest(rows), False: digest(rows[:-1])}
    for i, (boot, checksum, raw) in enumerate(records):
        proof = _decode_json(raw.encode())
        if (digest(proof) != checksum or proof['commandCount'] != len(rows)-int(boot == old)
                or proof['snapshotSha256'] != snapshots[boot != old]
                or proof['after']['capability']['bootId'] != boot):
            raise ValueError('descent_history_changed')
        angle = proof['after']['outputStatus']['shoulderAngle']['angleDeg']
        if not finite(angle):
            raise ValueError('descent_angle_missing')
        if boot == old:
            break
        if abs(angle-catalog.contract['shoulderDeg']) > .4:
            raise ValueError('descent_pose_changed')
    else:
        raise ValueError('descent_boot_missing')
    if (angle-catalog.contract['shoulderDeg'] <= M4_MIN_DELTA
            or req != catalog.request(SHOULDER, angle, old, step['source'])):
        raise ValueError('descent_command_changed')
    rec = checked_record(result['action']['record'], req)
    if (rec['ordinal'] != 1 or rec['state'] != 'completed' or rec['reason'] != 'planned_stop'
            or not rec['outputOff']):
        raise ValueError('unverified_descent_stop')
    transition_output(result, SHOULDER, req, 5, None)
    return rows[:-1], records[i+1:]


def _restart_proof(route, rows, records, boot, cursor):
    if cursor != 5 or not records or records[0][:2] != (boot, route['maintenanceSha256']):
        raise ValueError('depth_restart_changed')
    proof = _decode_json(records[0][2].encode())
    if (digest(proof) != route['maintenanceSha256'] or proof['commandCount'] != len(rows)
            or proof['snapshotSha256'] != digest(rows) or proof['executionAuthorized'] is not False
            or proof['devicesConnected'] is not True):
        raise ValueError('depth_restart_history_changed')
    from learning.m3_sequence_maintenance import verify_setup
    verify_setup(proof, boot)
    return proof


def recovery_restart(step, rows, records, boot, cursor, angle):
    """새 부팅은 미전송까지 포함한 전체 원장에 결속한다. 출력은 직전 부팅에서만 찾는다."""
    from learning.m3_sequence_maintenance import POWERED_IDLE
    proof = _restart_proof(step, rows, records, boot, cursor)
    if (proof['schemaVersion'] != POWERED_IDLE or len(records) < 2 or records[1][0] != step['priorBoot']
            or any(abs(group[k]['shoulderAngle']['angleDeg']-angle) > .4
                   for group in (proof['initialIdle'], proof['after'])
                   for k in ('initialStatus', 'outputStatus'))):
        raise ValueError('recovery_restart_changed')
    return step['priorBoot'], step['priorCursor'], records[1:]


def restart(route, rows, records, boot, cursor):
    _restart_proof(route, rows, records, boot, cursor)
    # check_entry가 새 부팅을 확인했다. 그 바로 앞 부팅의 열기와 모든 보정을 별도로 대조한다.
    return route['releaseBoot'], route['releaseCursor']


def configure(policy, route):
    d = policy._direction(SHOULDER)
    if d is None or d[3] < 0 or not any(g['profile'] == 'observed_deep' for g in policy.goals):
        raise ValueError('unverified_table_descent')
    samples = route['samples']
    policy.descent_limits = fit_limits(samples)
    policy.depth_steps = len(policy.history)
    # 서로 다른 두 자세의 누적 변화를 깊이당 소모량으로 환산한다.
    a, b = samples[0]['before'][-1], samples[-1]['after'][-1]
    gain = min(b['distalDepth'])-max(a['distalDepth'])
    if (gain <= JITTER or not _same_scene(a, b)
            or any(not _same_scene(a, f) for s in samples for f in s['before']+s['after'])
            or not all(x['after'] == y['before'] for x, y in zip(samples, samples[1:]))):
        raise ValueError('discontinuous_depth_samples')
    policy.depth_cost = (max(0., b['sx']-a['sx'])/gain, (b['nx']-a['nx'])/gain)

    if 'settledDescent' in route:
        from learning.table_regrip import clear
        step = route['settledDescent']
        policy.descent_limits = fit_limits(samples+[step])
        start = policy.contract['alignmentPath'][-1]['settled']
        ref = policy.contract['completedRelease']['settled']
        if (not all(stable(start, f, 'realign_with_wrist') and centered(f) for f in step['before'])
                or not stable(*step['after'], 'realign_with_wrist')
                or not all(clear(f) and route_scene(policy.anchor, ref, f)
                           for f in step['before']+step['after'])):
            raise ValueError('descent_scene_changed')
        # 양안 갱신 시차에 따른 차이도 포함해 남은 깊이에 대한 중심 여유를 추정한다.
        side, center = policy.depth_cost
        for x in step['before']:
            for y in step['after']:
                gain = min(y['distalDepth'])-max(x['distalDepth'])
                side = max(side, (y['sx']-x['sx'])/gain)
                center = min(center, (y['nx']-x['nx'])/gain)
        policy.depth_cost = side, center
        if 'sideRecovery' in route:
            policy.recovery_reference = recovery_pose(policy, route)


def depth_menu(catalog, prior, angle):
    if not prior and abs(angle-catalog.contract['shoulderDeg']) > .4:
        return []
    if prior and prior['label'] == CLOSE:
        return [CLOSE]
    if prior and prior['label'] == SHOULDER and angle < prior['lastTarget']-.4:
        return []
    if prior and prior['label'] != SHOULDER and abs(angle-prior['angle']) > .4:
        return []
    menu = catalog.eligible_at(angle)
    if not prior:
        if 'calibration' in catalog.depth:
            return [SHOULDER] if SHOULDER in menu else []
        if 'sideRecovery' in catalog.depth:
            return [UP] if UP in menu and SHOULDER in menu else []
        return [SHOULDER, UP] if SHOULDER in menu else []
    labels = [k for k, _ in prior['alignmentHistory'][len(catalog.history):]]
    if SHOULDER in menu and (labels.count(SHOULDER) >= 4 or prior.get('lastTarget') is not None
            and catalog._command_at(SHOULDER, angle)['targetDegrees'] >= prior['lastTarget']):
        menu.remove(SHOULDER)
    if 'calibration' in catalog.depth:
        if 'settledOnset' in catalog.depth:
            return [CLOSE] if labels == [SHOULDER] and CLOSE in menu else []
        if not labels or any(k != SHOULDER for k in labels):
            return []
        return [k for k in menu if k in (SHOULDER, CLOSE)]
    if 'sideRecovery' in catalog.depth:
        # 한 번의 이격 구간 뒤에는 M4·닫기만 허용한다. M3 재하강 금지.
        if not labels or labels[0] != UP:
            return []
        return [k for k in menu if k in (SHOULDER, CLOSE) or
                (k == UP and labels == [UP] and SHOULDER in menu)]
    # M2/M3는 중심을 되찾는 한 구간만 쓴다. 깊이 확보를 위해 같은 왕복을 반복하지 않는다.
    if DOWN in labels or (UP in labels and labels[-1] != UP) or SHOULDER not in menu:
        return [k for k in menu if k not in (UP, DOWN)]
    if labels.count(UP) >= 3:
        menu.remove(UP)
    if UP not in labels or labels[-1] != UP:
        menu.remove(DOWN)
    return menu


def _estimate(policy, history, f):
    # 현재 세션에서 실제로 하강한 구간만 더한다. 손목 이격량을 M4 반응으로 쓰지 않는다.
    side, center = policy.depth_cost
    drift = policy.descent_limits[1]
    for i, (label, a) in enumerate(history):
        if label != SHOULDER:
            continue
        b = history[i+1][1] if i+1 < len(history) else f
        gain = min(b['distalDepth'])-max(a['distalDepth'])
        if gain <= JITTER:
            return None
        side = max(side, (b['sx']-a['sx'])/gain)
        center = min(center, (b['nx']-a['nx'])/gain)
        drift = max(drift, abs(b['nx']-a['nx']))
    remaining = max(0, 70-min(f['distalDepth']))
    return dict(depthRemainingPx=remaining, sideRoomPx=f['width']/2-JITTER-f['sx']-side*remaining,
                centerRoomPx=4.25-abs(f['nx']+center*remaining), stepDriftPx=drift)


def _during(policy, a, f, limits):
    if (not isinstance(limits, (tuple, list)) or len(limits) != 3
            or not all(low <= x < float('inf') for x, low in zip(limits, policy.descent_limits))
            or not _near(a) or not centered(a) or min(reserves(a, limits)) < 0 or not _same_scene(a, f)
            or min(f['sy']-a['sy'], _jaw(f)[1]-_jaw(a)[1], f['ny']-a['ny'],
                   f.get('rawNear', f)['ny']-a.get('rawNear', a)['ny']) < -JITTER
            or all(y-x < -JITTER for x, y in zip(a['distalDepth'], f['distalDepth']))):
        return policy.result('hold', 'depth_motion_unverified', f)
    if (not centered(f) or min(reserves(f, limits)) < 0 or max(f['distalDepth']) >= 70
            or observed_progress(a, f, SHOULDER) or _jaw(f)[0]-_jaw(a)[0] > JITTER):
        return policy.result('hold', 'visual_brake', f, motionDecision='planned_stop')
    return policy.result(SHOULDER, 'visual_continue', f, motionDecision='continue')


def _withdrawal_start(policy, f):
    if (not stable(policy.recovery_reference, f, 'realign_with_wrist')
            or f['sx'] < f['width']/2-JITTER or f['nx'] >= 0 or f['ny'] <= 8):
        return False
    if centered(f):
        return True
    # 첫 이격에만 모델의 정렬 범위를 쓴다. 분홍 하단과 두 턱이 마지막 정지
    # 두 쌍 모두와 일치해야 한다. 접근·닫기에는 보정하지 않은 중심을 다시 쓴다.
    settled = policy.contract['depthRoute']['sideRecovery'][-1]['after']
    return ('pinkBottom' in f and abs(f['nx']) <= policy.center_band and balanced_contours(f)
            and stable(settled[0], f, 'realign_with_wrist'))


def choose(policy, f, eligible, active, history):
    from learning.table_regrip import clear
    ref = policy.contract['completedRelease']['settled']
    if not route_scene(policy.anchor, ref, f) or not clear(f) or not _near(f):
        return policy.result('hold', 'depth_scene_unverified', f)
    registered = 'calibration' in policy.contract['depthRoute']
    if registered:
        from learning.table_calibration import open_gap
        if not open_gap(policy, f) or active and active['label'] != SHOULDER:
            return policy.result('hold', 'calibrated_scene_unverified', f)
    if active:
        if active['label'] == SHOULDER:
            return _during(policy, active['startFeatures'], f, active.get('descentLimits'))
        if active['label'] in (UP, DOWN):
            return policy._adjust(active['label'], active['startFeatures'], f)
        return policy.result('hold', 'grip_context_changed', f)
    eligible = eligible or []
    moves = (history if history is not None else policy.history)[policy.depth_steps:]
    recovery = 'sideRecovery' in policy.contract['depthRoute']
    if registered:
        eligible = [k for k in eligible if k == SHOULDER or moves and k == CLOSE]
        if 'settledOnset' in policy.contract['depthRoute']:
            from learning.table_onset import room as onset_room, still
            if moves:
                eligible = [k for k in eligible if k == CLOSE]
            elif not all(still(a, f) for a in policy.start_pair):
                return policy.result('hold', 'depth_start_changed', f)
            elif not onset_room(policy, f):
                return policy.result('hold', 'depth_clearance_exhausted', f)
        elif not moves and not all(stable(a, f, 'realign_with_wrist') for a in policy.start_pair):
            return policy.result('hold', 'depth_start_changed', f)
    elif recovery and not moves:
        if eligible == [UP] and _withdrawal_start(policy, f):
            return policy.result(UP, 'realign_with_wrist', f, alignmentEdge=True)
        return policy.result('hold', 'recovery_start_changed', f)
    if CLOSE in eligible and centered(f) and policy._ready(f):
        return policy.result(CLOSE, 'table_close_trial', f, forceVerified=False)
    room = _estimate(policy, moves, f)
    if not room or SHOULDER not in eligible:
        return policy.result('hold', 'depth_path_unavailable', f)
    # 남은 전체 이동량은 보정 필요성을 판단하는 데만 쓴다. 매번 실제 한 단계 뒤 재계산한다.
    correcting = moves and moves[-1][0] == UP
    if (room['depthRemainingPx'] and centered(f) and policy._room(f)
            and min(reserves(f, policy.descent_limits)) >= 0 and room['sideRoomPx'] > 0
            and (room['centerRoomPx'] >= 0
                 or not moves and 'settledDescent' not in policy.contract['depthRoute']
                 and abs(f['nx'])+room['stepDriftPx'] <= policy.center_band
                 or (not correcting or recovery) and abs(f['nx'])+room['stepDriftPx'] <= 4.25)):
        return policy.result(SHOULDER, 'shoulder_reentry', f, **room)
    if f['nx'] < 0 and (room['centerRoomPx'] < 0 or not centered(f) or room['sideRoomPx'] <= 0):
        if (not recovery and DOWN in eligible and correcting and f['sx'] <= 12 and policy._room(f)
                and f['sx']+SIDE_EXCURSION <= f['width']/2-JITTER
                and f['ny'] <= 32 and f['sy'] <= 42 and max(f['distalDepth']) < 70):
            return policy.result(DOWN, 'realign_with_elbow', f, **room)
        if UP in eligible and f['sx'] > JITTER and f['ny'] > 8 and f['sy'] > -35+JITTER:
            return policy.result(UP, 'realign_with_wrist', f, alignmentEdge=True, **room)
    return policy.result('hold', 'depth_clearance_exhausted', f, **room)


def transition(catalog, prior, pairs, eligible):
    if prior and prior['label'] == CLOSE:
        return after_grip(prior, pairs, catalog)
    first, second = (p['features'] for p in pairs)
    if all(p.get('action') == UP for p in pairs) and 'sideRecovery' in catalog.depth:
        if not stable(first, second, 'realign_with_wrist'):
            return 'depth_scene_changed'
    elif not stationary_object(first, second):
        return 'depth_scene_changed'
    history = prior['alignmentHistory'] if prior else catalog.history
    try:
        limits = updated_limits(prior, pairs, catalog.descent_limits)
    except ValueError as exc:
        return str(exc)
    if eligible is None:
        if prior:
            return 'depth_menu_missing'
        eligible = catalog.menu(None, catalog.contract['shoulderDeg'])
    for p in pairs:
        f = p['features']
        if p.get('activeCommandId') or p.get('closeCommandId') or p.get('unsafeMotionCommandId'):
            return 'unsafe_motion_before_off'
        if not prior:
            if not stable(catalog.reference, f, 'realign_with_wrist'):
                return 'depth_start_changed'
        else:
            a, label = prior['start'], prior['label']
            if label != SHOULDER and not adjustment_progress(a, f, label):
                return 'adjustment_progress_unverified'
            elif label == DOWN:
                origin = next(x for k,x in history[len(catalog.history):] if k == UP)
                if abs(f['nx']) >= abs(origin['nx']) or f['sx']-a['sx'] > SIDE_EXCURSION+JITTER:
                    return 'centering_gain_unverified'
        if p['action'] == 'hold':
            continue
        # M2/M3를 거쳐도 직전 하강에서 실제 소진한 여유를 전송 전에 다시 검사한다.
        if p['action'] == SHOULDER and min(reserves(f, limits)) < 0:
            return 'depth_clearance_exhausted'
        vote = choose(catalog.route, f, eligible, None, history)
        if p['action'] != vote['action'] or p['reason'] != vote['reason']:
            return 'depth_choice_changed'
    return None

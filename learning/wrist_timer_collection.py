"""장치 타이머를 사용하는 감독 손목 내림 단발 계측. 직접 ARM하거나 재전송하지 않는다."""
from copy import deepcopy

from learning.action_execution import canonical_request, checked_record, selected_output_window
from learning.artifacts import read_json_artifact
from learning.dual_view_policy import usable
from learning.supervised_collection import plan_digest
from learning.wrist_observation import check_reference, coordinates, require

SCHEMA = 'motionbrain.wrist_timer.v1'
PROFILE = 'dual_view_timer_v1'


def wrist_request(boot, command_id, duration_ms):
    """기존 손목 47% 내림과 같은 목표 PWM. 새 파형은 별도 개발 자료로만 기록한다."""
    require(type(duration_ms) is int and duration_ms in (550, 600), 'unsupported_wrist_duration')
    return canonical_request(dict(bootId=boot, commandId=command_id, kind='pulse', motor=2,
                                  pwm=-119, durationMs=duration_ms, targetDegrees=0, percent=0))


def _validate(request):
    r = canonical_request(request)
    require(r == wrist_request(r['bootId'], r['commandId'], r['durationMs']), 'wrong_wrist_profile')
    return r


def timing(request, action, baseline, ring):
    """첫 M2 0 기록과 다섯 축 정지 처리 완료를 분리한다. 시각은 제어기 millis 기준이다."""
    r = _validate(request)
    require(action['request'] == r, 'wrong_action')
    record = checked_record(action['record'], r)
    require(record['outputOff'] and record['state'] in ('completed', 'timed_out', 'cancelled', 'failed'),
            'terminal_required')
    cursor = baseline['verifiedOffSequence']
    log = selected_output_window(ring, record, cursor, baseline['dropped'])
    require(log == action['outputLog'], 'terminal_log_changed')
    edges = log['entries']
    bounds = action['outputSequenceBounds']
    require(bounds['first'] == cursor + 1 and bounds['last'] == edges[-1]['sequence'], 'wrong_output_bounds')
    require([e['motor'] for e in edges[-5:]] == [1, 2, 3, 4, 5]
            and all(e['reason'] == 'forced_off' and e['pwm'] == 0 for e in edges[-5:]),
            'missing_five_axis_stop')
    wrist = [e for e in edges if e['motor'] == 2]
    zero = next(i for i, e in enumerate(wrist) if e['pwm'] == 0)
    require(all(e['pwm'] == 0 and e['reason'] == 'forced_off' for e in wrist[zero:]),
            'wrist_restarted_or_unverified_stop')
    # MotionSequence의 감속 파형 및 다른 축의 개입은 이 경로에 속하지 않는다.
    powered = wrist[:zero]
    stops = edges[zero:]
    require(edges[:zero] == powered and all(e['pwm'] == 0 and e['reason'] == 'forced_off'
                                           for e in stops), 'mixed_output')
    # 타이머 만료 시 장치가 M2 차단을 먼저 게시하고 그 뒤 전체 축을 정지한다.
    # 조기 취소의 일괄 정지에 포함된 M2 0은 타이머가 작동했다는 증거가 아니다.
    timer_zero = [e['motor'] for e in stops] == [2, 1, 2, 3, 4, 5]
    require(timer_zero or (len(stops) == 5 and record['state'] != 'completed'),
            'unverified_timer_cutoff')
    previous = 0
    for edge in powered:
        require(edge['pwm'] == max(previous - 10, r['pwm']) and edge['reason'] == 'driver_write',
                'unexpected_wrist_ramp')
        previous = edge['pwm']
    offsets = [(e['atMs'] - record['startedAtMs']) % (2**32) for e in wrist[:zero+1]]
    cutoff = offsets[-1] if timer_zero else None
    area = sum(-e['pwm'] * (b-a) for e, a, b in zip(powered, offsets[:-1], offsets[1:], strict=True))
    return dict(terminal=record['state'], reason=record['reason'], terminalMs=record['elapsedMs'],
                cutoffMs=cutoff, cutoffErrorMs=cutoff-r['durationMs'] if timer_zero else None,
                firstPwmMs=offsets[0] if zero else None, firstZeroMs=offsets[-1],
                driverMs=offsets[-1]-offsets[0], peakPwm=-previous, absPwmMs=area,
                lastSequence=edges[-1]['sequence'], onTime=cutoff == r['durationMs'],
                validPulse=record['state'] == 'completed' and cutoff == r['durationMs'] and area > 0)


def _window(ref, window, boot, cursor, since, now, *, before):
    proof = window['proof']
    require(proof['boot'] == boot and proof['before']['cursor'] == cursor
            and isinstance(proof['cameraBoot'], str) and proof['cameraBoot']
            and since <= proof['before']['t'] < proof['after']['t'] <= now, 'unbound_window')
    position = coordinates(window, ref, 'B' if before else None)
    if before:
        for row in window['rows']:
            f = row['features']
            require(f['sx'] - f['sideBox'][2]/2 >= 15 and -20 <= f['sy'] <= -15
                    and 50 <= f['sx'] <= 62 and 36 <= f['ny'] <= 42, 'wrist_start_outside_envelope')
    return position


def _distinct(before, after=None):
    rows = before['rows']
    if after is not None:
        require(before['proof']['cameraBoot'] == after['proof']['cameraBoot'], 'camera_boot_changed')
        rows = rows + after['rows']
    for key in ('frameIds', 'hashes'):
        require(len({value for row in rows for value in row[key]}) == 2*len(rows), 'reused_frame')
    near = [int(row['frameIds'][1].rsplit(':', 1)[1]) for row in rows]
    require(all(a < b for a, b in zip(near, near[1:])), 'near_frame_regressed')


def _fresh(window, now):
    require(all(usable(row, window['proof']['before']['t'], now, .69, .69)
                for row in window['rows']), 'expired_dispatch_observation')


def measure(root, report, reference):
    """해시로 묶인 원본을 다시 읽어 개발용 좌표 변화만 계산한다."""
    require(report.get('status') == 'measured' and report.get('measurementReady') is True
            and 'failureType' not in report, 'measurement_not_ready')
    return _measure(root, report, reference)


def _measure(root, report, reference):
    check_reference(reference)
    request = _validate(report['request'])
    boot = request['bootId']
    require(report['schemaVersion'] == SCHEMA and report['profile'] == PROFILE
            and report['referenceSha256'] == plan_digest(reference)
            and report['trainingEligible'] is False and report['automaticRetry'] is False
            and report.get('sceneVerified') is True, 'wrong_collection_context')
    intent, prior, result, ring, after = (
        read_json_artifact(root, report[k]) for k in ('intent', 'before', 'execution', 'ring', 'after'))
    require(intent['request'] == request and intent['referenceSha256'] == report['referenceSha256']
            and intent['schemaVersion'] == SCHEMA and intent['profile'] == PROFILE, 'changed_intent')
    require(result['commandId'] == request['commandId'] and result['executionState'] == 'known_terminal'
            and result['dispatchAttempted'] is True and result['automaticRetry'] is False
            and not result.get('cancelAttempted') and not result.get('replayed'), 'invalid_execution')
    action = result['action']
    metrics = timing(request, action, prior['baseline'], ring)
    require(metrics['validPulse'] and report['timing'] == metrics, 'invalid_timer_measurement')
    sent, off = action['startHostBounds'], action['outputOffHostBounds']
    require(sent['clockId'] == off['clockId'] and sent['earliest'] <= sent['latest'] <= off['latest']
            <= report['quietStart'] and report['quietEnd'] >= report['quietStart'] + 3., 'invalid_host_order')
    before = prior['window']
    start = _window(reference, before, boot, prior['baseline']['verifiedOffSequence'],
                    0., sent['earliest'], before=True)
    _fresh(before, sent['earliest'])
    end = _window(reference, after, boot, metrics['lastSequence'],
                  report['quietEnd'], report['verifiedAt'], before=False)
    _distinct(before, after)
    return dict(start=start, end=end, delta=[b-a for a, b in zip(start, end, strict=True)])


def collect_once(executor, store, *, confirmed_request, reference, capture_window, scene_clear,
                 motion_feedback):
    """한 번 명시적으로 확인한 요청만 받는다. 실행기와 양안 관측은 같은 호스트 시계를 쓴다.

    capture_window(phase, cursor)는 observe_window로 검증한 새 정지 구간을 반환한다.
    scene_clear(phase, window)는 현장 이격·장면 유지·무개입을 확인해야 한다.
    motion_feedback은 기존 실행기의 continue/cancel 판정이다. 호출자가 ARM과 종료를 소유한다.
    """
    request = _validate(confirmed_request)
    ref = deepcopy(reference)
    check_reference(ref)
    port, clock = executor.port, executor.clock
    require(port.required_profile == PROFILE and port.allow_rolled_history is True
            and port.total_deadline is True and port.clock is clock, 'timer_port_required')
    require(all(callable(fn) for fn in (capture_window, scene_clear, motion_feedback)), 'missing_observer')
    cid, boot = request['commandId'], request['bootId']
    report = dict(schemaVersion=SCHEMA, profile=PROFILE, request=request, referenceSha256=plan_digest(ref),
                  status='not_sent', measurementReady=False, trainingEligible=False, automaticRetry=False)
    report['intent'] = store.write_json('intent.json', report)

    def guard(actual):
        require(actual == request, 'changed_request')
        baseline = executor.result(cid)['outputBaseline']
        cursor = baseline['verifiedOffSequence']
        since = clock.monotonic()
        window = deepcopy(capture_window('before', cursor))
        _window(ref, window, boot, cursor, since, clock.monotonic(), before=True)
        _distinct(window)
        require(scene_clear('before', deepcopy(window)) is True, 'clearance_not_verified')
        report['before'] = store.write_json('before.json', dict(baseline=baseline, window=window))
        port.verify_armed_off(boot, cursor)
        _fresh(window, clock.monotonic())

    try:
        require(executor.journal.get(cid) is None, 'command_id_already_used')
        executor.propose(request)
        report['status'] = 'outcome_unknown'
        result = executor.confirm(cid, confirmed_request=request, dispatch_guard=guard,
                                  motion_feedback=motion_feedback)
        report['execution'] = store.write_json('execution.json', result)
        require(not result.get('replayed'), 'replayed_execution')
        if result['executionState'] != 'known_terminal':
            report['status'] = result['executionState']
            return report
        report['status'] = 'terminal_unverified'
        action = result['action']
        ring = port.outputs()
        report['ring'] = store.write_json('ring.json', ring)
        baseline = read_json_artifact(store.root, report['before'])['baseline']
        metrics = timing(request, action, baseline, ring)
        report['timing'] = metrics
        cursor = metrics['lastSequence']
        port.verify_armed_off(boot, cursor)
        report['status'] = 'excluded'
        if not metrics['validPulse'] or result.get('cancelAttempted'):
            return report
        # 3초 동안 다른 축을 포함한 새 출력이 없어야 한다.
        quiet = clock.monotonic()
        clock.sleep(3.)
        require(clock.monotonic() >= quiet + 3., 'quiet_interval_short')
        port.verify_armed_off(boot, cursor)
        since = clock.monotonic()
        after = deepcopy(capture_window('after', cursor))
        report['after'] = store.write_json('after.json', after)
        _window(ref, after, boot, cursor, since, clock.monotonic(), before=False)
        require(scene_clear('after', deepcopy(after)) is True, 'scene_not_verified')
        port.verify_armed_off(boot, cursor)
        report.update(quietStart=quiet, quietEnd=since, verifiedAt=clock.monotonic(), sceneVerified=True)
        measurement = _measure(store.root, report, ref)
        report.update(status='measured', measurementReady=True, **measurement)
        return report
    except BaseException as exc:
        report['failureType'] = type(exc).__name__
        raise
    finally:
        store.write_json('report.json', report)

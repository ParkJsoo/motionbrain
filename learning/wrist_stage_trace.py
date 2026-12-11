"""손목 단발 계측의 사후 검산. 출력 원장의 종료 판정은 변경하지 않는다."""
from learning.wrist_observation import require
from learning.wrist_timer_collection import timing

PROFILE = 'wrist_stage_trace_v1'
STAGES = ('submit', 'http', 'input', 'safety', 'shoulderSensor', 'control', 'motor',
          'routines', 'serial', 'wifi', 'delay', 'check', 'stop')


def _uint(n):
    require(type(n) is int and 0 <= n < 2**32, 'invalid_trace_time')
    return n


def _vector(values, total):
    require(type(values) is list and len(values) == len(STAGES)
            and sum(map(_uint, values)) == total, 'stage_time_mismatch')
    return dict(zip(STAGES, values, strict=True))


def _intervals(values):
    return [b-a for a, b in zip(values, values[1:])]


def analyze(trace, action, baseline, ring):
    """조회한 최신 명령의 계측을 같은 부팅·명령·출력 순번의 증거와 대조한다."""
    metrics = timing(action['request'], action, baseline, ring)
    try:
        return _analyze(trace, action['record'], action['outputLog']['entries'], metrics)
    except (KeyError, TypeError, IndexError) as exc:
        raise ValueError('incomplete_wrist_trace') from exc


def _analyze(t, record, edges, metrics):
    require(isinstance(t, dict) and t['schemaVersion'] == 'motionbrain.wrist_trace.v1'
            and all(type(t[k]) is type(record[k]) and t[k] == record[k] for k in
                    ('bootId', 'commandId', 'ordinal', 'startedAtMs', 'durationMs', 'state'))
            and _uint(t['terminalMs']) == metrics['terminalMs']
            and t['stages'] == list(STAGES), 'wrong_wrist_trace')
    start, stop, end = map(_uint, (t['startUs'], t['stopUs'], t['endUs']))
    require(start <= stop <= end and t['terminalMs'] * 1000 <= end, 'terminal_time_mismatch')
    checks = _uint(t['checks'])
    gap = _uint(t['maxCheckGapUs'])
    if checks:
        last = _uint(t['lastCheckUs'])
        require(t['lastCheckFrom'] in STAGES and start <= last <= stop
                and gap <= last-start <= checks*gap, 'invalid_checkpoint')
    else:
        require(t['lastCheckUs'] is None and t['lastCheckFrom'] is None and not gap, 'missing_checkpoint')

    def ms(edge):
        return (edge['atMs'] - record['startedAtMs']) % 2**32

    steps = t['steps']
    powered = [e for e in edges if e['pwm']]
    require(type(steps) is list and len(steps) == len(powered) <= 12, 'missing_wrist_step')
    prior = start
    decisions, writes, windows = [], [], []
    for step, edge in zip(steps, powered, strict=True):
        d, du, w, wu = (_uint(step[k]) for k in ('decisionMs', 'decisionUs', 'writeMs', 'writeUs'))
        # 두 시계 표본 사이에 선점될 수 있으므로 같은 밀리초라고 가정하지 않는다.
        require(type(step['pwm']) is int and step['pwm'] == edge['pwm'] and w == ms(edge)
                and d <= w and d*1000 <= du <= wu and w*1000 <= wu
                and prior <= du < (w+1)*1000 and prior < (d+1)*1000 and wu <= stop
                and (not decisions or d-decisions[-1] >= 50), 'wrist_step_mismatch')
        stage = _vector(step['stageUs'], wu-prior)
        late = max(0, wu-max(prior, (decisions[-1]+50)*1000)) if decisions else 0
        overdue = _vector(step['overdueUs'], late)
        require(not stage['stop'] and all(overdue[k] <= stage[k] for k in STAGES), 'invalid_step_overdue')
        windows.append(dict(stageUs=stage, overdueUs=overdue, decisionToLogUs=wu-du))
        decisions.append(d)
        writes.append(w)
        prior = wu

    off = t['offUs']
    require(type(off) is list and type(t['offMs']) is list and len(off) == len(t['offMs']) == 5
            and all(_uint(m) == ms(e) and m*1000 <= _uint(u)
                    for m, u, e in zip(t['offMs'], off, edges[-5:], strict=True))
            and all(x >= 0 for x in _intervals([stop, *off, end]))
            and all(prev < (m+1)*1000 for prev, m in
                    zip([stop, *off], [*t['offMs'], t['terminalMs']], strict=True)), 'wrong_axis_stop')
    tail = _vector(t['tailUs'], end-prior)
    deadline = t['durationMs'] * 1000
    after = _vector(t['afterDeadlineUs'], max(0, end-max(start, deadline)))
    require(tail['stop'] == end-stop and after['stop'] == max(0, end-max(stop, deadline)), 'wrong_stop_stage')
    # 시한 전에 끝난 창의 소요 시간을 시한 뒤로 옮겨 합계만 맞추는 경우를 거부한다.
    ends = [step['writeUs'] for step in steps] + [end]
    spans = [window['stageUs'] for window in windows] + [tail]
    for k in STAGES:
        before_only = sum(s[k] for s, b in zip(spans, ends) if b <= deadline)
        after_only = sum(s[k] for s, a in zip(spans, [start, *ends[:-1]]) if a >= deadline)
        require(after_only <= after[k] <= sum(s[k] for s in spans)-before_only, 'wrong_deadline_stage')
    cut = t['cutoff']
    detail = None
    if metrics['cutoffMs'] is None:
        require(cut is None, 'unexpected_cutoff')
    else:
        entered, acquired, writing, returned = (_uint(cut[k]) for k in
                                                ('enteredUs', 'acquiredUs', 'writingUs', 'returnedUs'))
        require(cut['source'] in ('timer', 'service', 'driver') and type(cut['stalled']) is bool
                and _uint(cut['atMs']) == metrics['cutoffMs'] and cut['atMs']*1000 <= returned
                and entered <= acquired <= writing <= returned <= off[0]
                and writing < (cut['atMs']+1)*1000 and returned < (t['offMs'][0]+1)*1000
                and prior <= acquired, 'wrong_cutoff')
        if cut['stalled']:
            # 서비스가 정상 반환해도 같은 tick 안에서 주 루프가 선점될 수 있다.
            # 타이머 또는 정지 쓰기가 그 사이 먼저 차단하면 원장에는 시간 초과 등이 남는다.
            during_tick = cut['source'] == 'timer' or (cut['source'] == 'driver' and entered >= stop)
            concurrent = (during_tick and checks
                          and t['lastCheckUs']//1000 + 150 < t['durationMs']
                          and t['lastCheckUs']//1000 + 150 <= writing//1000)
            require(writing >= 150000 and not metrics['validPulse']
                    and (record['state'] == 'cancelled' or concurrent), 'wrong_stall')
        else:
            require(writing >= deadline, 'early_cutoff')
        if cut['source'] == 'service':
            require(checks and t['lastCheckUs'] <= entered and returned <= stop, 'wrong_service_cutoff')
        detail = dict(source=cut['source'], stalled=cut['stalled'], lockWaitUs=acquired-entered,
                      checkToWriteUs=writing-acquired, writeToSampleUs=returned-writing,
                      cutoffToStopEntryUs=stop-returned, cutoffToEndMs=t['terminalMs']-cut['atMs'])
    return dict(timing=metrics, decisionIntervalsMs=_intervals(decisions), writeIntervalsMs=_intervals(writes),
                windows=windows, cutoff=detail, tailUs=tail, afterDeadlineUs=after,
                stopToEndUs=end-stop, trainingEligible=False, controlEligible=False)

"""수동 M3 시연의 파지·들기·단계별 하강을 출력 종료 순서로 재생한다.

시간과 원본을 대조한 두 영상 및 M4 표본만 입력받는다. 위치, 각도 변화,
연속 파지 관측을 따로 남긴다. 지지력·모터 구동 권한은 부여하지 않는다.
"""
from itertools import combinations
from math import dist
from statistics import median

from learning import postclose_cycle as cycle
from learning.action_execution import finite
from learning.m4_round_trip import sensor_degrees


def require(test, reason):
    if not test:
        raise ValueError(reason)


def hold(reason):
    return dict(action='hold', releaseAllowed=False, loadTransferVerified=False,
                controlEligible=False, support='unknown', reason=reason)


def _start(row):
    return min(row[k]['sourceEarliest'] for k in cycle.CLOCKS)


def _end(row):
    return max(row[k]['sourceLatest'] for k in cycle.CLOCKS)


def _stats(rows, table):
    base = table['external']['object']
    objects = [r['external']['object'] for r in rows]
    states = [r['near']['state'] for r in rows]
    relative_y = [state[1] for state in states]
    return dict(count=len(rows), spanSeconds=cycle._source_span(rows) if len(rows) > 1 else 0.,
                frames=[[r['frameId'], r['nearFrameId']] for r in rows],
                risePx=median(base['bottom']-o['bottom'] for o in objects),
                shiftXPx=median(o['center'][0]-base['center'][0] for o in objects),
                nearYRangePx=[min(relative_y), max(relative_y)],
                nearMedianPx=[median(column) for column in zip(*states)])


def _angles(samples):
    values = [s['deg'] for s in samples]
    raw = [s['raw'] for s in samples]
    return dict(count=len(values), medianDeg=median(values), rawRange=[min(raw), max(raw)],
                spreadDeg=round(max(values)-min(values), 5))


def _window(stop, rows):
    after, until = stop['after'], stop['until']
    readings = stop['samples']
    require(len(readings) >= 2, 'two_off_angles_required')
    previous = None
    for s in readings:
        require(all(finite(s[k]) for k in ('earliest', 'latest', 'start', 'end', 'deg'))
                and after < s['start'] <= s['end'] <= until
                and after < s['earliest'] <= s['latest'] <= s['end']
                and abs(sensor_degrees(s['raw'])-s['deg']) <= .00501, 'invalid_off_sample')
        if previous:
            require(previous['end'] < s['start'] and previous['latest'] < s['earliest'],
                    'unordered_m4_samples')
        previous = s
    # 양쪽 정지 조회의 수신까지 다음 출력보다 앞선 구간만 사용한다.
    window = [r for r in rows if readings[0]['end'] < _start(r)
              and _end(r) < readings[-1]['start'] and r['decidedAt'] <= until]
    require(window, 'no_bracketed_pairs')
    boundary = after + cycle.M4_SETTLE_SECONDS
    settled = [r for r in window if _start(r) > boundary]
    samples = [s for s in readings if s['earliest'] > boundary]
    early = until <= boundary
    # 정착 뒤 두 번의 조회를 기다릴 시간도 없는 하강은 전체 정지 구간을
    # 검사해 진단만 남긴다. 충분히 긴 정지에서의 결측은 계속 중단한다.
    if (stop['stage'] == 'lower' and until <= boundary + 2*cycle.AGE
            and (not settled or len(samples) < 2)):
        early = True
    if early:
        require(stop['stage'] == 'lower', 'settling_interval_missing')
        settled, samples = window, readings
    require(settled and len(samples) >= 2, 'settled_observations_missing')
    if stop['stage'] == 'table':
        settled, samples = settled[-3:], samples[-3:]
    else:
        require(samples[0]['end']-(after if early else boundary) <= cycle.AGE
                and _start(settled[0])-(after if early else boundary) <= cycle.AGE, 'late_stop_observation')
    require(all(b['end']-a['end'] <= cycle.AGE for a, b in zip(samples, samples[1:])),
            'off_sensor_gap')
    if len(settled) > 1:
        require(cycle._source_span(settled) > 0 and cycle._maximum_gap(settled) <= cycle.AGE,
                'invalid_pair_spacing')
    at = max(readings[-1]['end'], settled[-1]['decidedAt'])
    require(until-at <= cycle.AGE and at-samples[-1]['earliest'] <= cycle.AGE
            and cycle.usable(settled[-1], after, at, cycle.AGE, cycle.AGE), 'expired_stop_observation')
    require(_angles(samples)['spreadDeg'] <= cycle.MAX_STOP_DRIFT_DEG, 'post_stop_drift')
    return settled, samples, at, early


def _trajectory(rows, closed, table, stops):
    """동작 중 관측 누락을 양 끝의 정지 결과로 채우지 않는다."""
    missing = []
    moving = []
    base = table['external']['object']
    for row in rows:
        obj = cycle._check_pair(row, table, 0)
        frames = [row['frameId'], row['nearFrameId']]
        issue = None
        try:
            cycle._held(row)
            cycle._jaw_transition(row, released=False)
            cycle._retained(closed, row)
        except ValueError as exc:
            issue = str(exc)
            missing.append(dict(frames=frames, reason=issue))
        for stop in stops[2:]:
            if stop['driveAfter'] < _start(row) and _end(row) < stop['driveUntil']:
                moving.append(dict(stage=stop['stage'], offCursor=stop['cursor'], frames=frames,
                                   risePx=base['bottom']-obj['bottom'],
                                   shiftXPx=obj['center'][0]-base['center'][0],
                                   nearPx=row['near']['state'], jawIssue=issue))
                break
    return dict(count=len(rows), unverified=missing, allPairsPassJawChecks=not missing, duringM3=moving)


def _lower(table, closed, raised, views, stop, samples, at, table_angle, early, late):
    result = cycle.assess_load_return(table, views, after=stop['after'], decision_at=at,
                                      table_deg=table_angle, stopped_degrees=[s['deg'] for s in samples])
    require(len(result['pairs']) == len(views), result['reason'])
    for r in views + late:
        cycle._retained(closed, r)
        cycle._retained(raised, r)
    at_table = result['position'] == 'table_height_between_jaws'
    if at_table and late:
        objects = [r['external']['object'] for r in views + late]
        if not cycle.final_table_stability(table['external']['object'], objects)['accepted']:
            return 'unknown', ['late_external_conflict', *result['blockers']]
    short = any(b in result['blockers'] for b in ('observation_span_too_short', 'two_new_pairs_required'))
    if at_table and not early and not short:
        check = cycle.assess_transition('lower', table, views, after=stop['after'],
                                        hold_references=(closed, raised))
        require(check['accepted'], check.get('reason'))
        require(result['blockers'] == ['load_transfer_unverified'], result['reason'])
    centers = [r['external']['object']['center'] for r in views]
    if any(dist(a, b) > cycle.POLICY['maximumStableCenterDistancePx'] for a, b in combinations(centers, 2)):
        result['blockers'].insert(0, 'external_object_not_stable')
    return result['position'], result['blockers']


def _fusion(closing, lift, lower, trajectory, views):
    """현재 파지의 직전 들기와 비교한다. 신호 일치도는 하중의 직접 측정이 아니다."""
    raw_min, raw_max = lift['m4']['rawRange']
    left, right = lower['m4']['rawRange']
    y0, y1 = closing['nearYRangePx']
    y_margin = lower['nearYRangePx'][0] - lift['nearYRangePx'][1]
    raw_margin = left - raw_max
    lower.update(m4DeltaFromLiftDeg=round(lower['m4']['medianDeg'] - lift['m4']['medianDeg'], 5),
                 nearDeltaFromLiftPx=[x-y for x, y in zip(lower['nearMedianPx'], lift['nearMedianPx'])],
                 m4RangesDisjoint=right < raw_min or left > raw_max)
    at_table = lower['position'] == 'table_height_between_jaws'
    lower['evidence'] = ('unsettled' if not lower['settledWindowAvailable'] else
                         'return_unverified' if not at_table else
                         'return_with_m4_change' if lower['m4RangesDisjoint'] else 'return_only')
    reasons = [b for b in lower['blockers'] if b != 'load_transfer_unverified']
    if not lower['settledWindowAvailable'] and 'settling_interval_missing' not in reasons:
        reasons.append('settling_interval_missing')
    if not trajectory['allPairsPassJawChecks']:
        reasons.append('continuous_grip_unverified')
    if not lift['transitionAccepted']:
        reasons.append('lift_observation_span_too_short')
    if raw_margin <= 0:
        reasons.append('m4_not_separated_upward')
    if y_margin <= 0:
        reasons.append('near_y_not_separated_downward')
    y = [r['near']['state'][1] for r in views]
    if not (y0 <= median(y) <= y1 and any(y0 <= value <= y1 for value in y)):
        reasons.append('near_y_not_back_at_close')
    # 마지막 OFF 요청 이후의 영상은 관측 수·시간·범위에 보태지 않고 모순만 검사한다.
    extra_lift = [r['nearY'] for r in lift['vetoOnlyPairs']]
    extra_lower = [r['nearY'] for r in lower['vetoOnlyPairs']]
    if ((extra_lift or extra_lower) and y_margin > 0
            and (min(y + extra_lower) <= max([lift['nearYRangePx'][1], *extra_lift])
                 or not y0 <= median(y + extra_lower) <= y1)):
        reasons.append('late_near_y_conflict')
    if at_table and not reasons:
        state = 'load_transfer_candidate'
    elif not lower['settledWindowAvailable']:
        state = 'unsettled'
    elif at_table:
        state = 'table_height_only'
    elif lower['position'] == 'above_table_between_jaws':
        state = 'above_table'
    else:
        state = 'return_unverified'
    return dict(state=state, liftCursor=lift['cursor'], candidateBlockers=reasons,
                nearYSeparationPx=y_margin, m4SeparationCounts=raw_margin,
                oneCountMargin=raw_margin == 1)


def _stages(stops):
    stages = [s['stage'] for s in stops]
    require(stages[:3] == ['table', 'close', 'lift'] and stages[-1] == 'lower'
            and all(b == 'lower' or (a == 'lower' and b == 'lift')
                    for a, b in zip(stages[2:], stages[3:])), 'not_m3_return_sequence')


def assess_m3_return(stops, rows):
    """하강마다 그 정지 구간의 끝까지 관측한 근거를 고정한다. 출력 검증은 재생기가 맡는다."""
    out = dict(hold('load_transfer_unverified'), windows=[], position='unknown',
               assessment='unknown', schema='motionbrain.manual_m3_return.v2')
    try:
        _stages(stops)
        require(rows and all(type(s['cursor']) is int and s['cursor'] > 0 and finite(s['after'])
                             and finite(s['until']) and 0 < s['after'] < s['until'] for s in stops)
                and all(a['until'] <= b['driveAfter'] < b['driveUntil'] <= b['after'] and a['cursor'] < b['cursor']
                        for a, b in zip(stops, stops[1:])), 'invalid_stop_clock')
        for r in rows:
            require(finite(r['decidedAt']) and cycle.usable(r, 0, r['decidedAt'], cycle.AGE, cycle.AGE)
                    and all(r.get(k) is None for k in ('activeCommandId', 'activeAcknowledgedAt',
                                                       'unsafeMotionCommandId', 'closeCommandId')),
                    'invalid_manual_observation')
        for a, b in zip(rows, rows[1:]):
            cycle._sequence(a, b)
        for index, stop in enumerate(stops):
            stage = stop['stage']
            views, samples, at, early = _window(stop, rows)
            late = [r for r in rows if views[-1]['decidedAt'] < r['decidedAt'] <= at]
            angles = _angles(samples)
            if stage == 'table':
                require(len(views) >= 2, 'two_table_references_required')
                table, table_angle = views[-1], angles['medianDeg']
                for r in views:
                    cycle._check_pair(r, table, stop['after'])
                    cycle._jaw_transition(r, released=True)
                    require(r['near']['nearClosingVisibilityGate']['passed'] is True, 'invalid_table_reference')
                objects = [r['external']['object'] for r in views]
                require(cycle.final_table_stability(objects[-1], objects)['accepted'], 'table_unstable')
                position = 'table_reference'
            elif stage in ('close', 'lift'):
                ref = table if stage == 'close' else closed
                result = cycle.assess_transition(stage, ref, views, after=stop['after'])
                # 3초 미달의 들기도 다음 하강과 수치는 비교하되 후보 자격을 주지 않는다.
                short = stage == 'lift' and result.get('reason') == 'observation_span_too_short'
                require(result['accepted'] or short, result.get('reason'))
                if late and result['accepted']:
                    veto = cycle.assess_transition(stage, ref, views + late, after=stop['after'])
                    require(veto['accepted'], veto.get('reason'))
                if stage == 'close':
                    closed = views[-1]
                    position = 'closed_at_table'
                else:
                    if short:
                        for row in views:
                            cycle._jaw_transition(row, released=False)
                    raised = views[-1]
                    position = 'raised_observation_short' if short else 'raised_between_jaws'
            else:
                position, blockers = _lower(table, closed, raised, views, stop, samples, at, table_angle, early, late)
            item = dict(stage=stage, cursor=stop['cursor'], after=stop['after'], evidenceAvailableAt=at,
                        vetoOnlyPairs=[dict(frames=[r['frameId'], r['nearFrameId']], nearY=r['near']['state'][1])
                                       for r in late],
                        settlingTimeElapsed=stop['until'] > stop['after'] + cycle.M4_SETTLE_SECONDS,
                        settledWindowAvailable=not early, position=position, m4=angles, **_stats(views, table))
            if 'offMs' in stop and 'nextMs' in stop:
                item['pauseMs'] = stop['nextMs'] - stop['offMs']
            if stage == 'close':
                closing = item
            elif stage == 'lift':
                item['transitionAccepted'] = result['accepted']
                lift = item
            elif stage == 'lower':
                # 판정 당시까지의 누락·미끄러짐만 반영한다. 이후 들기는 기존 판정을 바꾸지 않는다.
                segment = [r for r in rows if closed['decidedAt'] <= r['decidedAt'] <= at]
                require(cycle._maximum_gap(segment) <= cycle.AGE, 'observation_gap')
                trajectory = _trajectory(segment, closed, table, stops[:index+1])
                out['trajectory'] = trajectory
                item['blockers'] = blockers
                item['fusion'] = _fusion(closing, lift, item, trajectory, views)
                out['assessment'] = item['fusion']['state']
                out['position'] = 'unsettled' if early else position
                out['reason'] = blockers[0] if trajectory['allPairsPassJawChecks'] else 'continuous_grip_unverified'
            out['windows'].append(item)
    except (KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError) as exc:
        out.update(position='unknown', assessment='unknown',
                   reason=str(exc) if isinstance(exc, ValueError) else 'invalid_m3_replay')
    return out

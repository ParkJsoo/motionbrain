"""수동 M3 시연의 파지·들기·단계별 하강을 출력 종료 순서로 재생한다.

시간과 원본을 대조한 두 영상 및 M4 표본만 입력받는다. 위치, 각도 변화,
연속 파지 관측을 따로 남긴다. 지지력·모터 구동 권한은 부여하지 않는다.
"""
from collections import Counter
from itertools import combinations
from math import dist
from statistics import median

from learning import postclose_cycle as cycle
from learning.action_execution import finite
from learning.m4_round_trip import sensor_degrees
from learning.pre_lift import stability
from learning.stationary_pick_policy import UNRESOLVED_PX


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


def _interval(stop, rows):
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
    max_gap = max(b['end']-a['end'] for a, b in zip(samples, samples[1:]))
    if len(settled) > 1:
        require(cycle._source_span(settled) > 0 and cycle._maximum_gap(settled) <= cycle.AGE,
                'invalid_pair_spacing')
    at = max(readings[-1]['end'], settled[-1]['decidedAt'])
    require(until-at <= cycle.AGE and at-samples[-1]['earliest'] <= cycle.AGE
            and cycle.usable(settled[-1], after, at, cycle.AGE, cycle.AGE),
            'off_sensor_gap' if max_gap > cycle.AGE else 'expired_stop_observation')
    sensor = dict(**_angles(samples), maxGapSeconds=max_gap, blockers=[])
    if max_gap > cycle.AGE:
        sensor['blockers'].append('off_sensor_gap')
    if sensor['spreadDeg'] > cycle.MAX_STOP_DRIFT_DEG:
        sensor['blockers'].append('post_stop_drift')
    return settled, samples, at, early, sensor


def _window(stop, rows):
    views, samples, at, early, sensor = _interval(stop, rows)
    if sensor['blockers']:
        raise ValueError(sensor['blockers'][0])
    return views, samples, at, early


def _position_window(table, grasp_x, stop, rows):
    """외부 위치와 나머지 관측 품질을 따로 보고한다. 하중 후보에는 항상 _window 검사를 쓴다."""
    views, _, at, early, sensor = _interval(stop, rows)
    late = [r for r in rows if views[-1]['decidedAt'] < r['decidedAt'] <= at]
    objects, ys, late_y = [], [], []
    measured_issues, late_issues = Counter(), Counter()
    for i, r in enumerate(views + late):
        issues = measured_issues if i < len(views) else late_issues
        require('external' in r, 'external_object_unavailable')
        objects.append(cycle._check_external(r, table, stop['after']))
        if r.get('perceptionIssue'):
            issues[r['perceptionIssue']] += 1
            continue
        cycle._check_pair(r, table, stop['after'])
        (ys if i < len(views) else late_y).append(r['near']['state'][1])
        try:
            cycle._held(r)
            cycle._jaw_transition(r, released=False)
        except ValueError as exc:
            issues[str(exc)] += 1
    base = table['external']['object']
    origin = cycle._table_origin(base, grasp_x)
    measured = objects[:len(views)]
    x = median(obj['center'][0] for obj in measured)
    rises = [base['bottom']-obj['bottom'] for obj in objects]
    span = cycle._source_span(views) if len(views) >= 2 else 0.
    if early or span < cycle.POLICY['minimumSourceSeparationSeconds']:
        state = 'insufficient_observation'
    elif any(dist(a['center'], b['center']) > cycle.POLICY['maximumStableCenterDistancePx']
             for a, b in combinations(objects, 2)):
        state = 'unstable'
    elif min(rises) > cycle.POLICY['maximumTableBottomDifferencePx']:
        state = 'above_table'
    elif cycle.final_table_stability(origin, objects)['accepted']:
        state = 'at_table_height'
    else:
        state = 'position_unverified'
    return dict(count=len(views), spanSeconds=span, evidenceAvailableAt=at,
                external=dict(state=state, risePx=median(rises[:len(views)]),
                              shiftFromOpenPx=x-base['center'][0], shiftFromClosePx=x-grasp_x),
                near=dict(validY=len(ys), yRangePx=[min(ys), max(ys)] if ys else None,
                          medianYPx=median(ys) if ys else None),
                vetoOnlyCount=len(late), vetoOnlyIssues=dict(late_issues), vetoOnlyY=late_y,
                jawIssues=dict(measured_issues), m4=sensor)


def _rest_variation(table, closed):
    """이미 검증한 두 정지 구간 안에서만 변동을 잰다. 오래된 표본은 후보 취소에만 쓴다."""
    windows = []
    for stop in (table, closed):
        samples = [s for s in stop['samples'] if s['earliest'] > stop['after'] + cycle.M4_SETTLE_SECONDS]
        raw = [s['raw'] for s in samples]
        windows.append(dict(stage=stop['stage'], cursor=stop['cursor'], count=len(raw),
                            rawRange=[min(raw), max(raw)], spreadCounts=max(raw)-min(raw),
                            maxGapSeconds=max(b['end']-a['end'] for a, b in zip(samples, samples[1:]))))
    return dict(windows=windows, spreadCounts=max(w['spreadCounts'] for w in windows))


def _m4_margin(lift, lower, rest):
    gap = lower['m4']['rawRange'][0] - lift['m4']['rawRange'][1]
    return dict(m4SeparationCounts=gap, oneCountMargin=gap == 1,
                m4MarginAboveRestCounts=gap-rest['spreadCounts'])


def _position_evidence(stops, rows, grasp_x, rest):
    """검증한 파지 중심을 고정하고, 일부 구간의 관측 누락을 다음 구간으로 메우지 않는다."""
    if grasp_x is None:
        return []
    table = _window(stops[0], rows)[0][-1]
    evidence = []
    lift = None
    for stop in stops[2:]:
        item = dict(stage=stop['stage'], cursor=stop['cursor'])
        try:
            item.update(_position_window(table, grasp_x, stop, rows))
        except ValueError as exc:
            item['unavailable'] = str(exc)
        if stop['stage'] == 'lift':
            lift = item
        elif 'external' in item and 'external' in lift:
            item.update(liftCursor=lift['cursor'], **_m4_margin(lift, item, rest))
            gap = item['m4SeparationCounts']
            short = any(w['external']['state'] == 'insufficient_observation' for w in (item, lift))
            if short or lift['m4']['blockers'] or item['m4']['blockers']:
                item['m4Comparison'] = 'unverified'
            elif gap > 0 and item['m4MarginAboveRestCounts'] <= 0:
                item['m4Comparison'] = 'within_rest_variation'
            else:
                item['m4Comparison'] = 'not_separated' if gap <= 0 else 'one_count' if gap == 1 else 'separated'
            item['nearComparison'] = 'unverified'
            if item['near']['yRangePx'] and lift['near']['yRangePx']:
                item['nearYSeparationPx'] = item['near']['yRangePx'][0] - lift['near']['yRangePx'][1]
                if item['nearYSeparationPx'] <= 0:
                    item['nearComparison'] = 'not_separated'
                elif (not short and not any(w['jawIssues'] or w['vetoOnlyIssues'] for w in (item, lift))
                      and min(item['near']['yRangePx'] + item['vetoOnlyY'])
                      > max(lift['near']['yRangePx'] + lift['vetoOnlyY'])):
                    item['nearComparison'] = 'separated'
        evidence.append(item)
    return evidence


def _trajectory(rows, closed, table, stops):
    """동작 중 관측 누락을 양 끝의 정지 결과로 채우지 않는다."""
    missing = []
    moving = []
    base = table['external']['object']
    for row in rows:
        frames = [row['frameId'], row['nearFrameId']]
        issue = row.get('perceptionIssue')
        obj = None
        if not issue:
            obj = cycle._check_pair(row, table, 0)
            try:
                cycle._held(row)
                cycle._jaw_transition(row, released=False)
                cycle._retained(closed, row)
            except ValueError as exc:
                issue = str(exc)
        if issue:
            missing.append(dict(frames=frames, reason=issue))
        for stop in stops[2:]:
            if stop['driveAfter'] < _start(row) and _end(row) < stop['driveUntil']:
                moving.append(dict(stage=stop['stage'], offCursor=stop['cursor'], frames=frames,
                                   risePx=base['bottom']-obj['bottom'] if obj else None,
                                   shiftXPx=obj['center'][0]-base['center'][0] if obj else None,
                                   nearPx=row['near']['state'] if obj else None, jawIssue=issue))
                break
    return dict(count=len(rows), unverified=missing, allPairsPassJawChecks=not missing, duringM3=moving)


def _lower(table, closed, raised, views, stop, samples, at, table_angle, early, late, grasp_x):
    result = cycle.assess_load_return(table, views, after=stop['after'], decision_at=at,
                                      table_deg=table_angle, stopped_degrees=[s['deg'] for s in samples],
                                      grasp_x=grasp_x)
    require(len(result['pairs']) == len(views), result['reason'])
    for r in views + late:
        cycle._retained(closed, r)
        cycle._retained(raised, r)
    at_table = result['position'] == 'table_height_between_jaws'
    if at_table and late:
        objects = [r['external']['object'] for r in views + late]
        origin = cycle._table_origin(table['external']['object'], grasp_x)
        if not cycle.final_table_stability(origin, objects)['accepted']:
            return 'unknown', ['late_external_conflict', *result['blockers']]
    short = any(b in result['blockers'] for b in ('observation_span_too_short', 'two_new_pairs_required'))
    if at_table and not early and not short:
        check = cycle.assess_transition('lower', table, views, after=stop['after'],
                                        hold_references=(closed, raised), grasp_x=grasp_x)
        require(check['accepted'], check.get('reason'))
        require(result['blockers'] == ['load_transfer_unverified'], result['reason'])
    centers = [r['external']['object']['center'] for r in views]
    if any(dist(a, b) > cycle.POLICY['maximumStableCenterDistancePx'] for a, b in combinations(centers, 2)):
        result['blockers'].insert(0, 'external_object_not_stable')
    return result['position'], result['blockers']


def _fusion(closing, lift, lower, trajectory, views, rest):
    """현재 파지의 직전 들기와 비교한다. 신호 일치도는 하중의 직접 측정이 아니다."""
    raw_min, raw_max = lift['m4']['rawRange']
    left, right = lower['m4']['rawRange']
    y0, y1 = closing['nearYRangePx']
    y_margin = lower['nearYRangePx'][0] - lift['nearYRangePx'][1]
    margin = _m4_margin(lift, lower, rest)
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
    if margin['m4SeparationCounts'] <= 0:
        reasons.append('m4_not_separated_upward')
    elif margin['m4MarginAboveRestCounts'] <= 0:
        reasons.append('m4_within_rest_variation')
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
                nearYSeparationPx=y_margin, **margin)


def _stages(stops):
    stages = [s['stage'] for s in stops]
    require(stages[:2] == ['table', 'close'], 'not_m3_return_sequence')
    last = 1
    while last+1 < len(stages) and stages[last+1] == 'close':
        last += 1
    motion = stages[last+1:]
    require(not motion or (motion[0] == 'lift'
            and (motion[-1] == 'lower' or (motion[-1] == 'lift' and stops[-1].get('interrupted') is True))
            and all(b == 'lower' or (a == 'lower' and b == 'lift')
                    for a, b in zip(motion, motion[1:]))), 'not_m3_return_sequence')
    return last


def _close_segment(stop):
    return dict(cursor=stop['cursor'], driveAfter=stop['driveAfter'], driveUntil=stop['driveUntil'],
                after=stop['after'], until=stop['until'], offSamples=len(stop['samples']))


def _grip_channels(table, validated, count):
    """정착 후 들기 전의 동일 표본에서 근접·측면을 따로 센다. 빠진 쌍을 건너뛰어 변화를 추정하지 않는다."""
    near, side = Counter(), Counter()
    gaps, shifts, distances = [], [], []
    for row in validated:
        try:
            left, right = cycle._jaw_distances(row)
        except ValueError:
            continue
        proximity = (left <= UNRESOLVED_PX, right <= UNRESOLVED_PX)
        near[('neither', 'one', 'both')[sum(proximity)]] += 1
        side[cycle._side_overlap_status(row)] += 1
        gaps.append(row['near']['state'][2])
        shifts.append(row['external']['object']['center'][0]-table['center'][0])
        distances.append((left, right))
    missing = count-len(gaps)
    result = dict(pairs=count, unverifiedPairs=missing, nearProximity=dict(near), sideOverlap=dict(side),
                  controlEligible=False, trainingEligible=False, evaluationEligible=False)
    if not missing and len(gaps) >= 2:
        minimum = gaps[0]
        reopening = 0.
        for gap in gaps[1:]:
            minimum = min(minimum, gap)
            reopening = max(reopening, gap-minimum)
        result.update(maxReopeningPx=reopening, objectShiftXRangePx=[min(shifts), max(shifts)],
                      contourRangesPx=[[min(v), max(v)] for v in zip(*distances)])
    return result


def _pre_lift(table_stop, close, rows):
    """마지막 닫기까지의 정보로만 영상상 들기 후보를 판정한다. 실제 구동 권한은 없다."""
    out = dict(state='hold', closeCursor=close['cursor'], controlEligible=False,
               count=0, passedPairs=0, pairIssues={}, blockers=[])
    try:
        references, _, _, _ = _window(table_stop, rows)
        require(len(references) >= 2, 'two_table_references_required')
        table = references[-1]
        for row in references:
            require(not row.get('perceptionIssue'), 'table_image_unavailable')
            cycle._check_pair(row, table, table_stop['after'])
            cycle._jaw_transition(row, released=True)
        base = table['external']['object']
        require(cycle.final_table_stability(base, [r['external']['object'] for r in references])['accepted'],
                'table_unstable')
        out['openVisibilityVerified'] = all(r['near']['nearClosingVisibilityGate']['passed'] is True
                                            for r in references)
        views, _, at, _ = _window(close, rows)
        out['m4Rest'] = _rest_variation(table_stop, close)
        # 마지막 정지 조회보다 늦은 관측은 후보를 취소할 수만 있다.
        observed = [r for r in rows if _start(r) > close['after'] + cycle.M4_SETTLE_SECONDS
                    and r['decidedAt'] <= close['until']]
        at = max(at, observed[-1]['decidedAt'])
        out.update(count=len(observed), bracketedPairs=len(views), evidenceAvailableAt=at,
                   frames=[[r['frameId'], r['nearFrameId']] for r in observed])
        issues = Counter()
        objects, validated = [], []
        for r in observed:
            try:
                require(not r.get('perceptionIssue'), r.get('perceptionIssue'))
                obj = cycle._check_pair(r, table, close['after'])
                validated.append(r)
                cycle._held(r)
                cycle._jaw_transition(r, released=False)
                require(r['near']['state'][2] < table['near']['state'][2], 'gap_did_not_decrease')
                objects.append(obj)
            except ValueError as exc:
                issues[str(exc)] += 1
        out.update(passedPairs=len(objects), pairIssues=dict(issues),
                   channels=_grip_channels(base, validated, len(observed)))
        require(not issues, 'grip_not_continuous')
        require(len(views) >= 2, 'two_new_pairs_required')
        require(cycle._maximum_gap(observed) <= cycle.AGE
                and at-close['samples'][-1]['earliest'] <= cycle.AGE, 'observation_gap')
        out.update(stability(base, objects, [r['near']['state'] for r in observed]))
        x = median(r['external']['object']['center'][0] for r in views)
        out.update(state='lift_candidate', graspXPx=x, shiftFromOpenPx=x-base['center'][0])
    except ValueError as exc:
        out['blockers'].append(str(exc))
    return out


def assess_manual_opening(report, stops, rows, tail):
    """저장된 수동 개방 한 구간의 영상 전이만 판독한다. 앞선 하중 판단은 바꾸지 않는다."""
    lower, opening = stops[-2:]
    require(opening['stage'] == 'opening' and lower['stage'] == 'lower'
            and report['position'] == 'table_height_between_jaws'
            and report['windows'][-1]['cursor'] == lower['cursor']
            and report['windows'][-1]['blockers'] == ['load_transfer_unverified'],
            'settled_table_return_required')
    require(lower['until'] <= opening['driveAfter'] < opening['driveUntil']
            <= opening['after'] < opening['until'], 'invalid_opening_clock')
    table = _window(stops[0], rows)[0][-1]
    before = _window(lower, rows)[0][-1]
    require(cycle.usable(before, lower['after'], opening['driveAfter'], cycle.AGE, cycle.AGE),
            'stale_preopen_pair')
    views, samples, at, _ = _window(opening, tail)
    require(len(views) >= 2, 'two_new_pairs_required')
    # 늦은 모순 검사까지 마친 시각에도 정지 근거 자체가 유효해야 한다.
    at = max(at, tail[-1]['decidedAt'])
    require(at-samples[-1]['earliest'] <= cycle.AGE
            and cycle.usable(views[-1], opening['after'], at, cycle.AGE, cycle.AGE),
            'expired_opening_observation')
    output = opening['driver']
    previous = before
    moving = []
    objects = [before['external']['object']]
    for r in [r for r in rows if r['decidedAt'] > before['decidedAt']] + tail:
        cycle._sequence(previous, r)
        require(cycle._maximum_gap([previous, r]) <= cycle.AGE, 'observation_gap')
        require(not r.get('perceptionIssue'), r.get('perceptionIssue'))
        require(r['decidedAt'] <= opening['until'] and all(r.get(k) is None for k in (
            'activeCommandId', 'activeAcknowledgedAt', 'unsafeMotionCommandId', 'closeCommandId')),
            'invalid_manual_observation')
        objects.append(cycle._check_pair(r, table, lower['after']))
        if _end(r) < lower['until']:
            cycle._held(r)
            cycle._jaw_transition(r, released=False)
            cycle._retained(before, r)
        if opening['driveAfter'] < _start(r) and _end(r) < opening['driveUntil']:
            elapsed = [1000*(_start(r)-opening['driveAfter']), 1000*(_end(r)-lower['until'])]
            # 원시각 오차 구간에 걸친 모든 출력 단계를 보존한다.
            levels = [a['pwm'] for a, b in zip(output, output[1:])
                      if a['atMs']-output[0]['atMs'] <= elapsed[1]
                      and b['atMs']-output[0]['atMs'] >= elapsed[0]]
            moving.append(dict(frames=[r['frameId'], r['nearFrameId']], gapPx=r['near']['state'][2],
                               elapsedMs=elapsed, driverPwmRange=[min(levels), max(levels)]))
        previous = r
    require(cycle.final_table_stability(table['external']['object'], objects)['accepted'],
            'unstable_during_opening')
    out = dict(imageTransitionAccepted=False, offCursor=opening['cursor'],
               driverDurationMs=opening['offMs']-output[0]['atMs'],
               peakPwm=max(e['pwm'] for e in output), duringOpening=moving,
               beforeGapPx=before['near']['state'][2], m4=_angles(samples),
               evidenceAvailableAt=at, **_stats(views, table))
    verdict = cycle.assess_transition('release', table, views, after=opening['after'], before_open=before)
    extra = [r for r in tail if r['decidedAt'] > views[-1]['decidedAt']]
    if verdict['accepted'] and extra:
        # 조회 외의 영상은 전이를 취소할 수만 있다.
        verdict = cycle.assess_transition('release', table, views + extra,
                                          after=opening['after'], before_open=before)
    if not verdict['accepted']:
        return dict(out, reason=verdict['reason'])
    metrics = [cycle.released_for_cycle(before, r, table, decision_at=r['decidedAt'])['evidence'] for r in views]
    return dict(out, imageTransitionAccepted=True, minimumGapIncreasePx=min(m['gapIncreasePx'] for m in metrics),
                minimumJawMarginPx=min(min(m['leftJawMarginPx'], m['rightJawMarginPx']) for m in metrics))


def assess_m3_return(stops, rows):
    """하강마다 그 정지 구간의 끝까지 관측한 근거를 고정한다. 출력 검증은 재생기가 맡는다."""
    out = dict(hold('load_transfer_unverified'), windows=[], position='unknown',
               assessment='unknown', schema='motionbrain.manual_m3_return.v4')
    try:
        last = _stages(stops)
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
        out['closeSegments'] = [_close_segment(s) for s in stops[1:last+1]]
        out['preLift'] = _pre_lift(stops[0], stops[last], rows)
        grasp_x = out['preLift'].get('graspXPx')
        rest = out['preLift'].get('m4Rest')
        stops = [stops[0], *stops[last:]]
        if len(stops) < 4:
            out['reason'] = 'interrupted_before_return' if stops[-1].get('interrupted') else 'before_lift'
            return out
        interrupted = stops[-1].get('interrupted') is True
        if stops[-1]['stage'] == 'lift':
            stops = stops[:-1]
        out['positionEvidence'] = _position_evidence(stops, rows, grasp_x, rest)
        for index, stop in enumerate(stops):
            stage = stop['stage']
            views, samples, at, early = _window(stop, rows)
            late = [r for r in rows if views[-1]['decidedAt'] < r['decidedAt'] <= at]
            for r in views + late:
                require(not r.get('perceptionIssue'), r.get('perceptionIssue'))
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
                anchor = grasp_x if stage == 'close' else None
                result = cycle.assess_transition(stage, ref, views, after=stop['after'], grasp_x=anchor)
                # 3초 미달의 들기도 다음 하강과 수치는 비교하되 후보 자격을 주지 않는다.
                short = stage == 'lift' and result.get('reason') == 'observation_span_too_short'
                require(result['accepted'] or short, result.get('reason'))
                if late and result['accepted']:
                    veto = cycle.assess_transition(stage, ref, views + late, after=stop['after'], grasp_x=anchor)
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
                position, blockers = _lower(table, closed, raised, views, stop, samples, at, table_angle,
                                            early, late, grasp_x)
            item = dict(stage=stage, cursor=stop['cursor'], after=stop['after'], evidenceAvailableAt=at,
                        vetoOnlyPairs=[dict(frames=[r['frameId'], r['nearFrameId']], nearY=r['near']['state'][1])
                                       for r in late],
                        settlingTimeElapsed=stop['until'] > stop['after'] + cycle.M4_SETTLE_SECONDS,
                        settledWindowAvailable=not early, position=position, m4=angles, **_stats(views, table))
            if 'offMs' in stop and 'nextMs' in stop:
                item['pauseMs'] = stop['nextMs'] - stop['offMs']
            if stage == 'close':
                closing = item
                require(rest is not None, 'pre_lift_grip_unverified')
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
                item['fusion'] = _fusion(closing, lift, item, trajectory, views, rest)
                if out['preLift']['state'] != 'lift_candidate':
                    item['fusion']['candidateBlockers'].append('pre_lift_grip_unverified')
                    if item['fusion']['state'] == 'load_transfer_candidate':
                        item['fusion']['state'] = 'table_height_only'
                out['assessment'] = item['fusion']['state']
                out['position'] = 'unsettled' if early else position
                out['reason'] = blockers[0] if trajectory['allPairsPassJawChecks'] else 'continuous_grip_unverified'
            out['windows'].append(item)
        if interrupted:
            out.update(position='unknown', assessment='unknown', reason='interrupted_before_return')
    except (KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError) as exc:
        out.update(position='unknown', assessment='unknown',
                   reason=str(exc) if isinstance(exc, ValueError) else 'invalid_m3_replay')
    return out

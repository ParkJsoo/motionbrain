"""하강 후 개방 전 판독 결과를 비교한다. 영상 위치와 실제 하중 이전을 구분한다.

원본 대조는 기존 재생기가 맡는다. 한 하강의 결과만 사용하며, 이전 하강이나
개방 뒤의 관측으로 부족한 정지 시간을 채우지 않는다. 제어에는 사용하지 않는다.
"""
from learning import postclose_cycle as cycle
from learning.action_execution import finite
from learning.m3_load_return import hold, require


UNVERIFIED = 'load_transfer_unverified'
AT_TABLE = 'table_height_between_jaws'
ABOVE = 'above_table_between_jaws'


def _m4_window(report):
    """M4는 구동 축이다. M3 시연의 무구동 M4 반응을 이 경로에 적용하지 않는다."""
    pairs = report['pairs']
    n = len(pairs)
    require(isinstance(pairs, list) and n and type(report.get('count', n)) is int and report.get('count', n) == n
            and report.get('motor', 4) == 4, 'incomplete_m4_window')
    require(all(isinstance(p['frames'], list) and len(p['frames']) == 2 for p in pairs),
            'invalid_frame_pair')
    for side in (0, 1):
        session, last = None, -1
        for row in pairs:
            name, index = row['frames'][side].rsplit(':', 1)
            require(name and index.isdecimal() and int(index) > last and session in (None, name),
                    'reused_frame_or_changed_session')
            session, last = name, int(index)
    rises = [p['risePx'] for p in pairs]
    shifts = [p['shiftXPx'] for p in pairs]
    gaps = [p['gapPx'] for p in pairs]
    require(all(finite(v) for v in rises + shifts + gaps) and min(gaps) > 0
            and all(len(p['contoursPx']) == 2 and all(finite(d) and 0 <= d <= cycle.UNRESOLVED_PX
                                                       for d in p['contoursPx']) for p in pairs),
            'invalid_return_geometry')
    limit = cycle.POLICY['maximumTableBottomDifferencePx']
    x_margin = cycle.POLICY['maximumTableCenterXDifferencePx'] - max(map(abs, shifts))
    at_table = report['position'] == AT_TABLE
    margin = limit - max(map(abs, rises)) if at_table else min(rises) - limit
    require(x_margin >= 0 and ((at_table and margin >= 0)
            or (report['position'] == ABOVE and margin > 0)), 'inconsistent_table_position')

    require(('above_table' in report['blockers']) == (report['position'] == ABOVE),
            'inconsistent_table_position')
    blockers = [r for r in report['blockers'] if r not in (UNVERIFIED, 'above_table')]
    settled = report['settledPairs']
    require(type(settled) is int and 0 <= settled <= n, 'invalid_settled_count')
    if settled != n:
        blockers.append('settling_interval_missing')
    span = gap = None
    if n < 2:
        blockers.append('two_new_pairs_required')
    else:
        span, gap = report['spanSeconds'], report['maximumGapSeconds']
        require(finite(span) and finite(gap) and span > 0 and gap > 0, 'invalid_return_timing')
        if span < cycle.POLICY['minimumSourceSeparationSeconds']:
            blockers.append('observation_span_too_short')
        if gap > cycle.AGE:
            blockers.append('observation_gap')
    angles = report.get('angleDeltaDeg', [])
    # 닫기 전 기준각이 없으면 하강 뒤 각도 표본이 있어도 차이를 계산할 수 없다.
    count = report.get('angleCount', len(angles))
    require(isinstance(angles, list) and all(map(finite, angles)) and type(count) is int and count >= 0
            and (count == len(angles) if 'angleDeltaDeg' in report else 'return_angle_unavailable' in blockers),
            'invalid_return_angles')
    if count < 2:
        blockers.append('two_off_angles_required')
    if angles and max(map(abs, angles)) > .5:
        blockers.append('table_pose_lost')
    if angles and round(max(angles)-min(angles), 10) > cycle.MAX_STOP_DRIFT_DEG:
        blockers.append('post_stop_drift')
    if max(gaps)-min(gaps) > cycle.POLICY['maximumRetentionGapChangePx']:
        blockers.append('object_slipped')
    # ±1px는 하단 차이를 바꿔 보는 민감도 검사다. 카메라 오차의 상한이 아니다.
    # 같은 M4 값에서 지지와 미지지 모두 관찰돼 높이가 일치해도 미지지는 배제할 수 없다.
    return dict(source='m4_lower', state='table_height_only' if at_table else 'above_table',
                riseRangePx=[min(rises), max(rises)], heightMarginPx=margin, xMarginPx=x_margin,
                heightRobustToOnePixel=margin >= 1 if at_table else margin > 1,
                gapRangePx=[min(gaps), max(gaps)], count=n, settledPairs=settled,
                spanSeconds=span, maximumGapSeconds=gap, angleCount=count,
                windowComplete=not blockers, windowBlockers=list(dict.fromkeys(blockers)),
                candidateBlockers=['near_table_suspension_not_excluded' if at_table else 'above_table'])


def _m3_window(report):
    """v4의 마지막 하강만 쓴다. 같은 파지의 이전 후보를 이어받지 않는다."""
    windows = report['windows']
    last = windows[-1]
    fusion = last['fusion']
    state = report['assessment']
    require(report.get('motor', 3) == 3 and 'pairs' not in report
            and last['stage'] == 'lower' and last['position'] == report['position']
            and state == fusion['state'] and state in ('table_height_only', 'above_table',
                                                       'load_transfer_candidate')
            and report['position'] == (ABOVE if state == 'above_table' else AT_TABLE),
            'inconsistent_lower_window')
    if state == 'load_transfer_candidate':
        # 양안·M4 비교와 보류 검사를 함께 통과한 동일한 들기-하강 조합만 유지한다.
        witness = report['positionEvidence'][-1]
        lift = [w for w in windows if w['stage'] == 'lift'][-1]
        require(report['reason'] == UNVERIFIED and report['preLift']['state'] == 'lift_candidate'
                and report['trajectory']['allPairsPassJawChecks'] is True
                and last['blockers'] == [UNVERIFIED] and fusion['candidateBlockers'] == []
                and lift['transitionAccepted'] is True
                and witness['stage'] == 'lower' and witness['cursor'] == last['cursor']
                and witness['liftCursor'] == fusion['liftCursor'] == lift['cursor'] < last['cursor']
                and all(w['settledWindowAvailable'] is True and finite(w['spanSeconds'])
                        and w['spanSeconds'] >= cycle.POLICY['minimumSourceSeparationSeconds']
                        for w in (lift, last))
                and witness['external']['state'] == 'at_table_height'
                and witness['nearComparison'] == 'separated'
                and witness['m4Comparison'] in ('separated', 'one_count')
                and all(finite(fusion[k]) and fusion[k] == witness[k] > 0
                        for k in ('m4MarginAboveRestCounts', 'nearYSeparationPx')),
                'unconfirmed_m3_candidate')
    return dict(source='manual_m3_lower', state=state, count=last['count'],
                spanSeconds=last['spanSeconds'], candidateBlockers=fusion['candidateBlockers'].copy(),
                m4MarginAboveRestCounts=fusion['m4MarginAboveRestCounts'],
                nearYSeparationPx=fusion['nearYSeparationPx'])


def assess_table_support(load_return):
    """assess_load_return 또는 개방 전 assess_m3_return(v4) 결과 하나를 받는다.

    state는 위치 단서 또는 M3 시연의 후보일 뿐이다. 한 쌍으로도 위치가 보이면
    표시하되 M4의 정착·시간·각도 검증 상태는 windowComplete로 따로 제공한다.
    """
    out = dict(hold(UNVERIFIED), state='unknown')
    try:
        r = load_return
        require(isinstance(r, dict) and not {'manualOpening', 'afterManualOpen', 'lower'} & r.keys()
                and r.get('action') == 'hold' and r.get('releaseAllowed') is False
                and r.get('controlEligible') is False, 'pre_open_hold_required')
        if r.get('position') not in (AT_TABLE, ABOVE):
            return dict(out, candidateBlockers=[r.get('reason') or 'return_unverified'])
        require(r['loadTransferVerified'] is False and r['support'] == 'unknown',
                'unverified_support_required')
        if r.get('schema') == 'motionbrain.manual_m3_return.v4':
            return dict(out, **_m3_window(r))
        require('schema' not in r and 'windows' not in r and 'assessment' not in r
                and isinstance(r['blockers'], list) and UNVERIFIED in r['blockers'],
                'unsupported_return_report')
        return dict(out, **_m4_window(r))
    except (KeyError, TypeError, AttributeError, IndexError, OverflowError, ValueError) as exc:
        return dict(out, candidateBlockers=[str(exc) if isinstance(exc, ValueError) else 'invalid_return_report'])

"""오른쪽 턱 경계에서 측면 겹침이 다시 보인 전이를 비교한다. 재생 전용이며 명령을 만들지 않는다."""
from collections import Counter
from itertools import product

import numpy as np

from learning.close_goal import (GROUPS, _project, _vector, approach_menu, candidate_exclusion,
                                 correction_supported, feedback_accepts_stop, projection_blocker)
from learning.relative_response_policy import APPROACH
from learning.sequence_approach import (JITTER, MIN_DIRECTION_GAIN_PX, SequenceApproachPolicy,
                                        _depth_verified, observed_progress, side_progress)
from learning.table_grip import MAX_CENTER_OFFSET_PX, centered, close_geometry_blockers

# 시작에 없는 겹침 깊이는 거리와 변위 양쪽에서 제외한다. 회복은 실제 종단 영상에서만 센다.
OBSERVED = {k: n for k, n in GROUPS.items() if k != 'edgeOverlapDepth'}
MISSING = {'direct_edge_overlap', 'side_edge_clearance'}
NEARBY_PX = 2*JITTER


def visibility_start(report, features, *, admission=False):
    projection = report.get('openProjection', {})
    expected = MISSING | {'approach_not_ready'} if admission else MISSING
    return (not report['referenceBound'] and set(report['blockers']) == expected
            and projection.get('state') == 'side_unobserved'
            and all(f['sx'] > 0 and abs(_margin(f)) <= JITTER and f['sideOverlapDepth'] is None
                    and f['edgeOverlapDepth'] is None for f in features))


def _margin(f):
    return f['width']/2-abs(f['sx'])


def _paired(features):
    return all(f and f.get('sideTracking') == 'paired_markers' for f in features)


def _reference_admission(policy, current, profiles):
    """현재 두 쌍 모두에 가까운 제출 장면에서 일반 접근의 펄스 선택이 불가능한 경우만 판별한다."""
    unknown = dict(state='undetermined')
    if type(policy) is not SequenceApproachPolicy:
        return unknown
    timing = policy.timings
    shoulder = timing.get('shoulder/down', {})
    if (shoulder.get('depthStep') or shoulder.get('visualServo')
            or any(timing.get(k, {}).get('clearanceReviewMs') for k in ('wrist/up', 'elbow/up'))
            or not timing.get('elbow/down', {}).get('nearReviewMs')
            or not any(g['profile'] == 'observed_deep' for g in policy.goals)):
        return unknown

    # _nearby의 교집합에 제출 전 중심 조건을 추가한다. 이 안에서 후퇴 분기도 없어야 한다.
    bounds = {k: [max(f[k] for f in current)-NEARBY_PX, min(f[k] for f in current)+NEARBY_PX]
              for k in ('sx', 'sy', 'nx', 'ny', 'gap', 'objectHeight')}
    lo, hi = bounds['nx']
    bounds['nx'] = [max(lo, -MAX_CENTER_OFFSET_PX), min(hi, MAX_CENTER_OFFSET_PX)]
    if (any(a > b for a, b in bounds.values()) or max(map(abs, bounds['nx'])) > policy.center_band
            or bounds['sy'][0] < 0 or bounds['objectHeight'][0] <= 50):
        return unknown
    # 깊은 접근의 축별 잔차는 해당 좌표에 대해 단조 감소한다.
    # 세로축은 max(세로 잔차, 70-말단 깊이)이므로 두 좌표가 함께 커질 때 최소다.
    depths = [f['distalDepth'][1] for f in current]
    depth_bounds = [max(depths)-NEARBY_PX, min(depths)+NEARBY_PX]
    residuals = []
    for index, depth in enumerate(depth_bounds):
        point = {k: limits[index] for k, limits in bounds.items()}
        point.update(width=current[0]['width'], distalDepth=[depth]*3)
        residuals.append(policy._residual(point))
    upper, lower = residuals
    # 참고 장면의 자세별 메뉴는 달라질 수 있다. 같은 계획의 모든 접근 방향을 포함하고
    # 목표 일치·하강 여유 등의 추가 거부 조건은 상한을 낮추는 데 쓰지 않는다.
    scores = {}
    for label in APPROACH:
        if label not in profiles:
            continue
        direction = policy._direction(label)
        if direction is not None:
            scores[label] = float(np.where(direction < 0, lower, upper) @ direction)
    if not scores or not all(np.isfinite(s) and s <= MIN_DIRECTION_GAIN_PX for s in scores.values()):
        return unknown
    reason = 'insufficient_direction_gain' if np.any(residuals) else 'zero_approach_residual'
    return dict(state='no_nearby_pulse', reason=reason, scoreUpperBoundsPx=scores,
                requiredAbovePx=MIN_DIRECTION_GAIN_PX, boundsPx=bounds, middleDepthBoundsPx=depth_bounds)


def _progress(a, b, label):
    return (observed_progress(a, b, label) and side_progress(a, b)
            and abs(a['gap']-b['gap']) <= JITTER and _margin(b)-_margin(a) > JITTER)


def visibility_sample(label, before, report, after):
    """출발로만 근접도를 정한다. 회복 실패와 판독 불가도 해당 배치의 한 표다."""
    projection = report['openProjection']
    if (not _paired(before) or not _paired(after)
            or projection['state'] in ('unverified_window', 'inconsistent_projection',
                                       'tip_unverified', 'bracket_unverified')):
        outcome = 'unknown'
    elif (report['state'] != 'geometry_only' or projection_blocker(projection)
          or not correction_supported(after)
          or any(p['side']['threeColumn'] != 'in_range' for p in projection['pairs'])):
        outcome = 'not_recovered'
    elif not all(_progress(a, b, label) for a, b in product(before, after)):
        outcome = 'motion_unverified'
    else:
        outcome = 'recovered'
    return before, after, outcome


def _nearby(before, current):
    return all(np.max(np.abs(_vector(a, OBSERVED)-_vector(f, OBSERVED))) <= NEARBY_PX
               for a, f in product(before, current))


def _gain(policy, profile, label, current, nearby):
    """관측된 좌표 변화만 옮겨 정렬·정지 조건과 측면 여유 개선의 하한을 검사한다."""
    gains = []
    near = policy.near.policy
    for before, after, _ in nearby:
        for a, b in product(before, after):
            if not feedback_accepts_stop(policy, label, a, b):
                return None
            delta = _vector(b, OBSERVED)-_vector(a, OBSERVED)
            for f in current:
                future = _project(f, delta, OBSERVED)
                # nearTop은 더 긴 턱 기준이다. 단면 길이의 상한도 최소치에 못 미치면 탈락한다.
                if (-future['nearTop'] < near['minimumVerticalProfileOverlapPx']
                        or any(not near[k][0] <= future[k] <= near[k][1] for k in ('objectHeight', 'objectWidth'))
                        or not _depth_verified(future) or not centered(future)
                        or set(close_geometry_blockers(future)) != {'direct_edge_overlap'}
                        or not _progress(f, future, label)):
                    return None
                vote = policy.decide(future, eligible=[])
                if (vote['reason'] != 'preclose_ready' or vote.get('profile') != profile
                        or not feedback_accepts_stop(policy, label, f, future)):
                    return None
                gains.append(_margin(future)-_margin(f))
    return min(gains)


def _rank(policy, profile, current, menu, references):
    candidates, scores = {}, {}
    for label in menu:
        samples = references.get(label, [])
        nearby = [s for s in samples if _nearby(s[0], current)]
        outcomes = Counter(s[2] for s in nearby)
        entry = dict(referenceCount=len(samples), commandOnly=dict(Counter(s[2] for s in samples)),
                     nearbyCount=len(nearby), nearbyOutcomes=dict(outcomes))
        candidates[label] = entry
        reason = candidate_exclusion(policy, current, menu, label)
        if not reason and policy._direction(label)[0] >= 0:
            reason = 'no_inward_response'
        if not reason and outcomes['recovered'] != len(nearby):
            reason = 'recovery_not_consistent'
        if not reason and len(nearby) < 2:
            reason = 'insufficient_support'
        if not reason:
            gain = _gain(policy, profile, label, current, nearby)
            if gain is None:
                reason = 'projected_recovery_unverified'
            else:
                scores[label] = entry['minMarginGainPx'] = gain
        entry['reason'] = reason or 'supported'
    if not scores:
        return 'hold', 'no_supported_recovery', candidates
    best = max(scores.values())
    winners = [k for k, v in scores.items() if v == best]
    if len(winners) != 1:
        return 'hold', 'tie', candidates
    return winners[0], 'supported_recovery', candidates


def compare_visibility(policy, profiles, rows, report, current, references):
    """같은 정책의 마지막 제출에서 검증된 표본만 비교한다. 접근 정지 판단은 유지한다."""
    result = dict(selected='hold', candidates={}, pairChoices=[], controlEligible=False,
                  trainingEligible=False, evaluationEligible=False, suppliedReferencesOnly=True,
                  setupVerified=False, suppliedOutcomes={k: dict(Counter(s[2] for s in samples))
                                                         for k, samples in references.items()})
    if not visibility_start(report, current) or any(r.get('motionDecision', 'continue') != 'continue' for r in rows):
        return dict(result, reason='visibility_start_unverified')
    menu = approach_menu(profiles, rows[-1])
    result['referenceAdmission'] = _reference_admission(policy, current, profiles)
    result['sideTracking'] = [f.get('sideTracking') for f in current]
    if not _paired(current):
        return dict(result, reason='visibility_tracking_unverified')
    if result['referenceAdmission']['state'] == 'no_nearby_pulse':
        return dict(result, reason='no_nearby_pulse')
    profile = rows[-1]['profile']
    label, reason, result['candidates'] = _rank(policy, profile, current, menu, references)
    if label != 'hold':
        result['pairChoices'] = [_rank(policy, profile, [f], menu, references)[0] for f in current]
        if result['pairChoices'] != [label, label]:
            return dict(result, reason='visibility_vote_disagreement')
    return dict(result, selected=label, reason=reason)

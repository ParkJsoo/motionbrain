"""오른쪽 턱 경계에서 측면 겹침이 다시 보인 전이를 비교한다. 재생 전용이며 명령을 만들지 않는다."""
from collections import Counter
from itertools import product

import numpy as np

from learning.close_goal import (GROUPS, _project, _vector, approach_menu, candidate_exclusion,
                                 feedback_accepts_stop, projection_blocker)
from learning.sequence_approach import JITTER, _depth_verified, observed_progress, side_progress
from learning.table_grip import centered, close_geometry_blockers

# 시작에 없는 겹침 깊이는 거리와 변위 양쪽에서 제외한다. 회복은 실제 종단 영상에서만 센다.
OBSERVED = {k: n for k, n in GROUPS.items() if k != 'edgeOverlapDepth'}
MISSING = {'direct_edge_overlap', 'side_edge_clearance'}


def visibility_start(report, features, *, admission=False):
    projection = report.get('openProjection', {})
    expected = MISSING | {'approach_not_ready'} if admission else MISSING
    return (not report['referenceBound'] and set(report['blockers']) == expected
            and projection.get('state') == 'side_unobserved'
            and all(f['sx'] > 0 and abs(_margin(f)) <= JITTER and f['sideOverlapDepth'] is None
                    and f['edgeOverlapDepth'] is None for f in features))


def _margin(f):
    return f['width']/2-abs(f['sx'])


def _progress(a, b, label):
    return (observed_progress(a, b, label) and side_progress(a, b)
            and abs(a['gap']-b['gap']) <= JITTER and _margin(b)-_margin(a) > JITTER)


def visibility_sample(label, before, report, after):
    """출발로만 근접도를 정한다. 회복 실패와 판독 불가도 해당 배치의 한 표다."""
    projection = report['openProjection']
    if projection['state'] in ('unverified_window', 'inconsistent_projection', 'tip_unverified',
                               'bracket_unverified'):
        outcome = 'unknown'
    elif (report['state'] != 'geometry_only' or projection_blocker(projection)
          or any(p['side']['threeColumn'] != 'in_range' for p in projection['pairs'])):
        outcome = 'not_recovered'
    elif not all(_progress(a, b, label) for a, b in product(before, after)):
        outcome = 'motion_unverified'
    else:
        outcome = 'recovered'
    return before, after, outcome


def _nearby(before, current):
    return all(np.max(np.abs(_vector(a, OBSERVED)-_vector(f, OBSERVED))) <= 2*JITTER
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
    profile = rows[-1]['profile']
    label, reason, result['candidates'] = _rank(policy, profile, current, menu, references)
    if label != 'hold':
        result['pairChoices'] = [_rank(policy, profile, [f], menu, references)[0] for f in current]
        if result['pairChoices'] != [label, label]:
            return dict(result, reason='visibility_vote_disagreement')
    return dict(result, selected=label, reason=reason)

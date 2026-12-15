"""저장한 두 카메라의 정지 특징으로 접근 시작과 구동 중 후보 선택을 비교한다.

두 관측 각각에서 이동량을 0으로 두어 후보 제한의 영향만 본다.
실제 명령 수신, 이동 후 영상, 전송 가능 여부는 판정하지 않는다.
"""
from collections import Counter
from itertools import pairwise

from learning.dual_view_policy import DispatchObservationExpired, VisualControl, usable
from learning.relative_response_policy import OPEN_START_ACTIONS


def _in_motion(row):
    return any(row.get(k) is not None for k in ('activeCommandId', 'activeAcknowledgedAt',
                                                 'supervisedMotor', 'closeCommandId'))


def _compare(plan, policy, first, last, excluded, last_motion):
    boundary = last.get('candidateVerifiedOffAt')
    menu = last.get('eligibleActions')
    if _in_motion(first) or _in_motion(last):
        return dict(skipped='active_or_postclose')
    if boundary is None or menu is None or first.get('candidateVerifiedOffAt') != boundary:
        return dict(skipped='no_common_off_observation')
    if last_motion is not None and boundary <= last_motion:
        return dict(skipped='await_new_off_confirmation')
    if first.get('eligibleActions') != menu:
        raise ValueError('inconsistent_candidate_menu')
    control = VisualControl(lambda: last, plan['maxAge'], plan['maxSkew'], clock=lambda: last['decidedAt'],
                            dispatch_reserve=plan.get('minDispatchVisualReserve', 0.))
    if first['decidedAt'] >= last['decidedAt'] or any(
            not usable(row, boundary, row['decidedAt'], control.age, control.skew) for row in (first, last)):
        return dict(skipped='invalid_observation_time')
    if any(not row.get('features') for row in (first, last)):
        return dict(skipped='missing_features')
    starts = []
    for row in (first, last):
        features = row['features']
        original = policy.decide(features, eligible=menu)
        if original['action'] != row['modelAction'] or row['modelAction'] != row['action']:
            raise ValueError('recorded_approach_changed')
        start = original if excluded is None else policy.decide(
            features, eligible=[a for a in menu if a != excluded])
        starts.append(dict(row, action=start['action']))
    before, current = starts
    if current['action'] != before['action']:
        return dict(skipped='start_changed')
    if current['action'] not in OPEN_START_ACTIONS:
        return dict(skipped='not_approach', action=current['action'])
    # Use the recorded decision time, never the wall clock of the replay.
    if not control.admission(dict(current, previousPair=before), boundary):
        return dict(skipped='ineligible_pair')
    try:
        control.require_dispatch_reserve(last, last['decidedAt'])
    except DispatchObservationExpired:
        return dict(skipped='insufficient_reserve')
    feedback = []
    for row in starts:
        features = row['features']
        active = dict(label=row['action'], startFeatures=features)
        vote = policy.decide(features, active_action=active)
        feedback.append(dict(action=vote['action'], reason=vote['reason']))
    return dict(start=current['action'], feedback=feedback,
                disagreements=sum(v['action'] != current['action'] for v in feedback))


def replay_approach(plan, policy, rows, *, session, excluded=None):
    """Compare adjacent decisions in one log. Never join across missing observations."""
    if excluded is not None and (excluded not in OPEN_START_ACTIONS or excluded not in plan['profiles']):
        raise ValueError('invalid_replay_exclusion')
    if not rows or rows[0]['previousPair'] is not None:
        raise ValueError('missing_observation_start')
    sources = {'frameId': session, 'nearFrameId': plan['gripperBootId']}
    previous_index = dict.fromkeys(sources, -1)
    for row in rows:
        for key, source in sources.items():
            prefix, _, index = row[key].rpartition(':')
            if prefix != source or not index.isdecimal() or int(index) <= previous_index[key]:
                raise ValueError('unordered_or_foreign_frame')
            previous_index[key] = int(index)
        menu = row.get('eligibleActions', [])
        if not isinstance(menu, list) or len(set(menu)) != len(menu) or not set(menu).issubset(plan['profiles']):
            raise ValueError('unregistered_candidate')
    windows = []
    last_motion = None
    required = ('frameId', 'nearFrameId', 'action', 'extClock', 'nearClock')
    context = ('activeCommandId', 'closeCommandId', 'candidateVerifiedOffAt',
               'nearObservationMode', 'sideObservationMode')
    for first, last in pairwise(rows):
        prior = last.get('previousPair')
        if (not prior or any(prior[k] != first[k] for k in required)
                or any(prior.get(k) != first.get(k) for k in context)):
            raise ValueError('broken_observation_history')
        # Clearing the command slot does not establish a new stationary pose.
        if _in_motion(first):
            last_motion = max(last_motion or 0, first['decidedAt'])
        result = _compare(plan, policy, first, last, excluded, last_motion)
        windows.append(dict(frames=[[r['frameId'], r['nearFrameId']] for r in (first, last)], **result))
    counts = Counter(str(w['disagreements']) for w in windows if 'disagreements' in w)
    skipped = Counter(w['skipped'] for w in windows if 'skipped' in w)
    return dict(scope='offline_stationary_features_only', excludedFromStart=excluded,
                observations=len(rows), compared=sum(counts.values()), disagreementCounts=counts,
                skipped=skipped, windows=windows)

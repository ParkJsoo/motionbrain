"""V2 접근 종단과 단독 닫기의 공통 영상 판정. 후보는 실행 허가가 아니다."""
from learning.action_execution import finite
from learning.close_gate import edge_hold, stationary, verified_window
from learning.close_observation import observe_close
from learning.dual_view_policy import DispatchObservationExpired, VisualControl, usable
from learning.open_grasp import projection_window
from learning.postclose_cycle import CLOCKS, DISPATCH_RESERVE
from learning.table_grip import CLOSE, stable


def assess_close_window(policy, rows, image_pairs, *, decision_at, max_age, max_skew,
                        dispatch_reserve, settled_after=None):
    report, _ = evaluate_window(policy, rows, image_pairs, decision_at=decision_at, max_age=max_age,
                                max_skew=max_skew, dispatch_reserve=dispatch_reserve, settled_after=settled_after)
    return report


def evaluate_window(policy, rows, image_pairs, *, decision_at, max_age, max_skew,
                    dispatch_reserve, settled_after=None):
    """같은 정책으로 판독한 연속 두 쌍만 비교한다. 출력 원장과 원본 연결은 호출자가 검증한다.

    미등록 접근 영상은 모든 형상 조건을 충족해도 닫기 후보가 될 수 없다.
    정착 전 관측도 오차 진단에 남기되 다음 단계의 근거로 쓰지 않는다.
    """
    control = VisualControl(None, max_age, max_skew, dispatch_reserve=dispatch_reserve)
    if len(rows) != 2 or len(image_pairs) != 2 or dispatch_reserve < DISPATCH_RESERVE:
        raise ValueError('invalid_close_window')
    first, last = rows
    boundary = last['candidateVerifiedOffAt']
    blockers = []
    if (not finite(decision_at) or not finite(boundary)
            or not all(finite(r['decidedAt']) for r in rows)
            or not first['decidedAt'] < last['decidedAt'] <= decision_at
            or not control._independent(first, last)
            or first.get('eligibleActions') != last.get('eligibleActions')
            or any(not stationary(r)
                or not usable(r, boundary, r['decidedAt'], max_age, max_skew)
                or not usable(r, boundary, decision_at, max_age, max_skew) for r in rows)
            or any(first[k]['sourceLatest'] >= last[k]['sourceEarliest'] for k in CLOCKS)):
        blockers.append('invalid_observation_window')
    else:
        try:
            control.require_dispatch_reserve(last, decision_at)
        except DispatchObservationExpired:
            blockers.append('insufficient_dispatch_reserve')
        if settled_after is not None and (not finite(settled_after) or boundary < settled_after or any(
                first[k]['sourceEarliest'] <= settled_after for k in CLOCKS)):
            blockers.append('not_settled')

    observations = [observe_close(policy, side, near, eligible=row['eligibleActions'])
                    for row, (side, near) in zip(rows, image_pairs)]
    bound = all(o['referenceBound'] is True for o in observations)
    if bound:
        earliest = min(first[k]['sourceEarliest'] for k in CLOCKS)
        if last['eligibleActions'] != [CLOSE] or any(
                r['lastDissent'].get(CLOSE, 0) > earliest or r['lastUnsafeHold'] > earliest for r in rows):
            blockers.append('close_not_admitted')
    if not bound and first.get('profile') != last.get('profile'):
        blockers.append('approach_profile_changed')

    measurements = []
    for row, observation in zip(rows, observations):
        vote, f = observation['vote'], observation['features']
        blockers.extend(observation['blockers'])
        if vote and (vote['action'] != row.get('modelAction') or
                     any(row.get(k) != vote.get(k) for k in ('action', 'reason', 'profile'))):
            blockers.append('vote_mismatch')
        if f is None:
            blockers.append('missing_geometry')
            measurements.append(None)
            continue
        # 이전 닫기 기록에는 nearBox가 없을 수 있다. 당시 보존된 모든 특징은 일치해야 한다.
        recorded, current = row['features'], vote['features']
        if bound and 'nearBox' not in recorded:
            current = {k: v for k, v in current.items() if k != 'nearBox'}
        if recorded != current:
            blockers.append('recorded_features_changed')
        left, right = f['contourDistances']
        measurements.append(dict(centerOffsetPx=f['nx'], contourImbalancePx=abs(left-right),
                                 sideClearancePx=f['width']/2-abs(f['sx']),
                                 directOverlapPx=f.get('edgeOverlapDepth')))
    features = [o['features'] for o in observations]
    if all(f and f.get('edgeOverlapDepth') for f in features) and not stable(*features):
        blockers.append('unstable_close_geometry')
    if not blockers and not verified_window(observations):
        blockers.append('close_projection_unverified')
    state = 'hold' if blockers else ('close_candidate' if bound else 'geometry_only')
    report = dict(state=state, blockers=list(dict.fromkeys(blockers)), measurements=measurements,
                  referenceBound=bound, controlEligible=False, trainingEligible=False)
    if not bound:
        visual = {'approach_not_ready', 'approach_profile_changed', 'direct_edge_overlap', 'side_edge_clearance'}
        if settled_after is None and set(blockers) <= visual and edge_hold(rows, observations):
            report['stationaryHold'] = 'side_edge_clearance'
        report['openProjection'] = projection_window(
            observations, set(blockers) - {'close_projection_unverified'})
    return report, features

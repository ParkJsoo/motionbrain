"""정지한 접근 종단에서 한 단계의 영상 변화만 비교한다. 명령이나 닫기 허가를 만들지 않는다."""
from itertools import product

import numpy as np

from learning.dual_view_policy import Catalog
from learning.open_grasp import supported_face
from learning.sequence_approach import (DIRECTIONS, JITTER, LATERAL, _depth_verified, _descent_room,
                                        observed_progress, side_progress)
from learning.table_grip import (MAX_CENTER_OFFSET_PX, MAX_CONTOUR_IMBALANCE_PX,
                                 close_geometry_blockers)
from learning.visual_servo import VisualServo

CORRECTABLE = {'center_offset', 'contour_imbalance', 'side_edge_clearance'}
SCALARS = ('sx', 'sy', 'nx', 'ny', 'gap', 'width', 'height', 'leftMargin', 'rightMargin',
           'nearTop', 'objectWidth', 'objectHeight')
GROUPS = {'distalDepth': 3, 'edgeOverlapDepth': 3, 'contourDistances': 2}


def _vector(f, groups=GROUPS):
    return np.array([f[k] for k in SCALARS] + [x for k in groups for x in f[k]], dtype=float)


def _project(f, change, groups=GROUPS):
    values = (_vector(f, groups) + change).tolist()
    predicted = dict(f, **dict(zip(SCALARS, values)))
    # 색상 코어는 해당 원본에서만 측정된다. 미래 영상의 높이를 이 값으로 대체하지 않는다.
    predicted.pop('shallowColorCoreHeight', None)
    pos = len(SCALARS)
    for k, n in groups.items():
        predicted[k] = values[pos:pos+n]
        pos += n
    return predicted


def _errors(f):
    left, right = f['contourDistances']
    return (abs(f['nx'])-MAX_CENTER_OFFSET_PX, abs(left-right)-MAX_CONTOUR_IMBALANCE_PX,
            JITTER-(f['width']/2-abs(f['sx'])))


def _deficits(f):
    center, imbalance, side = _errors(f)
    # 측면은 정확히 2px도 미달이다. 경계에 닿으면 다음 0.5px까지 비용을 남긴다.
    return (max(0., center), max(0., imbalance), 0. if side < 0 else side+.5)


def measurable_gain(start, end):
    """미달한 항목 자체가 흔들림 범위를 넘어 개선돼야 한다."""
    return any(cost > 0 and a-b > JITTER
               for cost, a, b in zip(_deficits(start), _errors(start), _errors(end)))


def feedback_accepts_stop(policy, label, start, end):
    active = dict(label=label, startFeatures=start)
    if isinstance(policy, VisualServo):
        active['descentLimits'] = policy.descent_limits
    return policy.decide(end, active_action=active).get('motionDecision') == 'planned_stop'


def _forecast(policy, profile, label, current, changes):
    gains, costs, failures = [], [], set()
    for f, delta in product(current, changes):
        before = _deficits(f)
        future = _project(f, delta)
        after = _deficits(future)
        costs.append(after)
        gains.append(sum(before)-sum(after))
        # 시야 밖의 예측이나 한 조건의 악화를 다른 조건의 개선으로 덮지 않는다.
        # 같은 턱의 겹침은 말단의 마지막 행(0부터 시작)을 포함한 깊이를 넘을 수 없다.
        if (not _depth_verified(future) or set(close_geometry_blockers(future)) - CORRECTABLE
                or any(edge > tip+1 for edge, tip in zip(future['edgeOverlapDepth'], future['distalDepth']))):
            failures.add('projected_geometry_lost')
            continue
        vote = policy.decide(future, eligible=[])
        if vote['reason'] != 'preclose_ready' or vote.get('profile') != profile:
            failures.add('projected_profile_lost')
        elif not feedback_accepts_stop(policy, label, f, future):
            failures.add('projected_feedback_rejected')
        if any(b > a for a, b in zip(before, after)):
            failures.add('deficit_increased')
        if abs(future['gap']-f['gap']) > JITTER:
            failures.add('projected_gap_changed')
        # 같은 중심 이동이 윤곽 차이에도 나타난다. 합산 점수로 흔들림을 넘지 않는다.
        if not measurable_gain(f, future):
            failures.add('insufficient_gain')
    return dict(minGainPx=min(gains), worstDeficitsPx=_worst(costs), blockers=sorted(failures))


def _worst(costs):
    center, imbalance, side = map(max, zip(*costs))
    return dict(center=center, imbalance=imbalance, side=side)


def candidate_exclusion(policy, current, menu, label):
    if label in LATERAL:
        return 'lateral_excluded'
    if label.startswith('shoulder/'):
        return 'dynamic_target_excluded'
    if label not in policy.responses or policy._direction(label) is None:
        return 'direction_unverified'
    if isinstance(policy, VisualServo) and any(policy.select_stopped(f, menu)['action'] != label for f in current):
        return 'servo_context_unverified'
    if label.endswith('/down') and not all(_depth_verified(f) and abs(f['nx']) <= policy.center_band
                                          and _descent_room(f, policy.goals) for f in current):
        return 'descent_room_unverified'
    if any((room := policy.descent_side_room(f, label)) is not None and room <= 0 for f in current):
        return 'descent_side_room_unverified'
    return None


def correction_supported(after):
    """정지한 두 관측 모두에서 우측·좌측 여유와 실제 3열 연속 면을 확인한다."""
    return len(after) == 2 and all(f and f['width']/2-abs(f['sx']) > JITTER and supported_face(f)
                                   for f in after)


def _candidate(policy, profile, current, menu, label, samples):
    result = dict(referenceCount=len(samples), nearbyCount=0, supportedEndCount=0)
    excluded = candidate_exclusion(policy, current, menu, label)
    if excluded:
        return dict(result, reason=excluded)
    if not samples:
        return dict(result, reason='no_reference')

    # 명령만 보는 기준은 거리 필터 없이 배치마다 같은 가중치로 변위를 평균한다.
    means, changes = [], []
    needs_side = any(_deficits(f)[2] > 0 for f in current)
    for before, after in samples:
        pairs = list(product(before, after))
        deltas = [_vector(b)-_vector(a) for a, b in pairs]
        means.append(np.mean(deltas, axis=0))
        if any(np.max(np.abs(_vector(a)-_vector(f))) > 2*JITTER for a, f in product(before, current)):
            continue
        result['nearbyCount'] += 1
        if correction_supported(after):
            result['supportedEndCount'] += 1
        if not all(observed_progress(a, b, label) for a, b in pairs):
            result['reason'] = 'observed_direction_unverified'
        elif needs_side and not all(side_progress(a, b) for a, b in pairs):
            result['reason'] = 'side_progress_unverified'
        changes.extend(deltas)
    result['commandOnly'] = _forecast(policy, profile, label, current, [np.mean(means, axis=0)])
    if 'reason' in result:
        return result
    if result['nearbyCount'] < 2:
        return dict(result, reason='insufficient_support')
    forecast = _forecast(policy, profile, label, current, changes)
    return dict(result, forecast=forecast, reason='rejected' if forecast['blockers'] else 'improves')


def approach_menu(profiles, row):
    menu = row['eligibleActions']
    catalog = Catalog(profiles)
    if (not isinstance(menu, list) or not all(isinstance(label, str) for label in menu)
            or len(set(menu)) != len(menu) or not set(menu) <= set(DIRECTIONS) & catalog.profiles.keys()):
        raise ValueError('invalid_approach_menu')
    return menu


def compare_goal(policy, profiles, row, report, current, references):
    """검증된 같은 정책·명령의 배치별 전후 두 쌍을 입력받는다. 정지의 개선량은 0이다."""
    hold = dict(selected='hold', candidates={}, controlEligible=False, trainingEligible=False,
                evaluationEligible=False, setupVerified=False)
    if report['referenceBound']:
        return dict(hold, reason='standalone_close')
    if set(report['blockers']) - CORRECTABLE:
        return dict(hold, reason='window_blocked')
    menu = approach_menu(profiles, row)
    if not report['blockers']:
        return dict(hold, reason='geometry_satisfied')
    hold['stopDeficitsPx'] = _worst([_deficits(f) for f in current])
    scores = {}
    for label in menu:
        result = _candidate(policy, row['profile'], current, menu, label, references.get(label, []))
        hold['candidates'][label] = result
        if result['reason'] == 'improves':
            scores[label] = result['forecast']['minGainPx']
    if not scores:
        return dict(hold, reason='no_supported_improvement')
    best = max(scores.values())
    winners = [label for label, score in scores.items() if score == best]
    if len(winners) > 1:
        return dict(hold, reason='tie')
    # 기하 예측이 좋아도 주변 실측 중 한 번이라도 면을 놓쳤다면 보류한다.
    # 실패 자료를 제거하거나 차순위 동작을 새로 선택하지 않는다.
    winner = hold['candidates'][winners[0]]
    if winner['supportedEndCount'] != winner['nearbyCount']:
        return dict(hold, reason='correction_side_support_unverified')
    return dict(hold, selected=winners[0], reason='predicted_improvement')


def projection_blocker(projection):
    """여유가 부족해도 2열이 직접 관측되면 비교한다. 3열이 보이면 두 쌍에서 일치해야 한다."""
    if projection['state'] not in ('two_view_projection', 'side_out_of_range'):
        return projection['state']
    pairs = projection['pairs']
    if not all(p['side']['twoColumn'] == 'in_range' for p in pairs):
        return 'side_out_of_range'
    a, b = (p['side'] for p in pairs)
    if a['threeColumn'] != b['threeColumn']:
        return 'inconsistent_projection'
    if a['threeColumn'] == 'out_of_range':
        return 'side_out_of_range'
    if a['threeColumn'] == 'in_range' and any(
            abs(x-y) > JITTER for x, y in zip(a['threeColumnPx'], b['threeColumnPx'])):
        return 'inconsistent_projection'
    return None


def select_after_approach(policy, profiles, rows, report, current, references, *, corrected=False):
    """evaluate_window의 동일한 두 쌍에서 다음 단계를 고른다. 닫기 심사와 제출은 별개다."""
    comparison = compare_goal(policy, profiles, rows[-1], report, current, references)
    individual = []

    def result(action, reason, label=None):
        choice = dict(action=action, reason=reason, label=label, controlEligible=False,
                      trainingEligible=False, evaluationEligible=False)
        return dict(comparison, nextChoice=choice, pairChoices=[v['selected'] for v in individual])

    if report['referenceBound']:
        return result('hold', 'standalone_close')
    if report.get('stationaryHold') == 'side_edge_clearance':
        return result('hold', 'side_edge_clearance')
    projection = report['openProjection']
    blocker = projection_blocker(projection)
    if blocker:
        return result('hold', blocker)
    if set(report['blockers']) - CORRECTABLE:
        return result('hold', 'window_blocked')
    if report['state'] == 'geometry_only':
        if (projection['state'] != 'two_view_projection'
                or not all(p['near']['centered'] and p['side']['threeColumn'] == 'in_range'
                           for p in projection['pairs'])):
            return result('hold', 'close_projection_unverified')
        return result('review_close', 'aligned_projection')
    if corrected:
        return result('hold', 'correction_budget_spent')
    label = comparison['selected']
    if label == 'hold':
        return result('hold', comparison['reason'])
    # 공동 최악값의 승자가 어느 한 쌍에서 동률이거나 밀려도 보정하지 않는다.
    individual = [compare_goal(policy, profiles, row, report, [f], references)
                  for row, f in zip(rows, current)]
    if any(v['selected'] != label for v in individual):
        return result('hold', 'correction_vote_disagreement')
    # 보정은 한 번뿐이다. 일부 개선만 예측된 경우 재시도를 전제로 움직이지 않는다.
    if any(any(v['candidates'][label]['forecast']['worstDeficitsPx'].values())
           for v in [comparison, *individual]):
        return result('hold', 'predicted_residual')
    return result('correct', 'predicted_alignment', label)

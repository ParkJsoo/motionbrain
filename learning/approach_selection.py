"""정지 상태에서만 쓸 V2 접근 후보. 명령 전송·원장 변경·프로필 변경 권한은 없다."""
from learning.action_execution import SEQUENCE_V2, checked_record
from learning.action_journal import validate_row
from learning.dual_view_policy import ACTIONS
from learning.joint_timing import ONSET_MS, SIDE_PROFILE


def interrupted_directions(rows):
    """방향별 마지막 실제 V2 펄스를 확인한다. 새 ID·부팅·PWM·미전송으로 취소를 지우지 않는다."""
    directions = {ACTIONS[label]: label for label in ONSET_MS}
    latest = {}
    for row in reversed(rows):
        if row['request'].get('sequenceProfile') != SEQUENCE_V2:
            continue
        command = validate_row(row)
        if command['kind'] != 'pulse':
            continue
        label = directions.get((command['motor'], 1 if command['pwm'] > 0 else -1))
        if not label or label in latest:
            continue
        result = row['result']
        if row['phase'] == 'not_sent' and result.get('dispatchAttempted') is False:
            continue
        if row['phase'] == 'known_terminal' and result.get('dispatchAttempted') is True:
            record = checked_record(result['action']['record'], command)
            latest[label] = record['state'] != 'completed'
        elif row['phase'] == 'outcome_unknown':
            latest[label] = True
        else:
            raise ValueError('approach_history_unverified')
    return sorted(k for k, interrupted in latest.items() if interrupted)


def exclusions(plan):
    """일반 접근에서만 사용한다. 특수 시험의 방향을 일반 후보로 바꾸지 않는다."""
    if 'approachSelection' not in plan:
        return frozenset()
    selection = plan['approachSelection']
    if (not isinstance(selection, dict) or set(selection) != {'excluded', 'stopAtSideWindow'}
            or selection['stopAtSideWindow'] is not True):
        raise ValueError('invalid_approach_selection')
    labels = selection['excluded']
    if (plan.get('controllerProfile') != SEQUENCE_V2 or plan.get('jointTiming') != SIDE_PROFILE
            or set(plan['profiles']) != set(ONSET_MS) or not isinstance(labels, list)
            or not all(type(label) is str and label in ONSET_MS for label in labels)
            or labels != sorted(set(labels)) or any(k in plan for k in (
                'tableGrip', 'phase1M3Pilot', 'lateralOnlyTrial', 'm3Agreement', 'developmentPick'))):
        raise ValueError('invalid_approach_exclusions')
    return frozenset(labels)


def verify_history(plan, rows):
    """제출 전에 원장 잠금 안에서 재확인한다. 계획에 없던 차순위로 전환하지 않는다."""
    blocked = set(interrupted_directions(rows)).intersection(plan['profiles'])
    if blocked != exclusions(plan):
        raise ValueError('approach_exclusions_changed')


def general_approach(plan, rows):
    """동일한 명령표와 모델로 비교할 일반 접근 계획을 구성한다. 보정용 원본은 보존한다."""
    from learning.joint_timing import PREEMPTIVE_PROFILE
    if plan.get('jointTiming') not in (SIDE_PROFILE, PREEMPTIVE_PROFILE):
        raise ValueError('unsupported_approach_source')
    blocked = interrupted_directions(rows)
    if not exclusions(plan).issubset(blocked):
        raise ValueError('recorded_exclusions_changed')
    candidate = dict(plan, jointTiming=SIDE_PROFILE,
                     approachSelection=dict(excluded=blocked, stopAtSideWindow=True))
    candidate.pop('preemptiveReferences', None)
    exclusions(candidate)
    return candidate

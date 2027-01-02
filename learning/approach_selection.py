"""정지 상태에서만 쓸 V2 접근 후보. 명령 전송·원장 변경·프로필 변경 권한은 없다."""
from learning.action_execution import SEQUENCE_V2, checked_record
from learning.action_journal import validate_row
from learning.dual_view_policy import ACTIONS
from learning.joint_timing import APPROACH_LIMITS, CENTER_PROFILE, ONSET_MS, PREEMPTIVE_PROFILE, SIDE_PROFILE


def interrupted_directions(rows):
    """방향별 마지막 실제 V2 펄스를 확인한다. 새 ID·부팅·PWM·미전송으로 취소를 지우지 않는다."""
    directions = {ACTIONS[label]: label for label in ONSET_MS}
    latest = {}
    for row in reversed(rows):
        if row['request'].get('sequenceProfile') != SEQUENCE_V2:
            continue
        command = validate_row(row)
        if command['motor'] == 4:
            # 미결 목표의 시작각·방향을 추정하지 않는다. 접근용 M4 전체를 막는다.
            label = 'shoulder/down'
        else:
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


def approach_mode(plan):
    """명시된 수집 시험과 예측 실행을 구분한다. 검증 실패로 모드가 바뀌지 않는다."""
    predicted = 'motionReferences' in plan
    collection = 'referenceCollection' in plan
    if not (predicted or collection):
        return None
    profile = plan.get('jointTiming')
    if (profile not in APPROACH_LIMITS or plan.get('useDevicePoseLimits') is not True
            or plan.get('poseAwareCandidates') is not True or 'approachSelection' not in plan
            or predicted and (collection or not isinstance(plan['motionReferences'], list))):
        raise ValueError('invalid_motion_approach')
    if collection:
        # 별도 승인할 기준 시험. V4 왕복과 V9의 두 단계 외에는 단발이다.
        budget = 3 if profile == CENTER_PROFILE else 2 if profile == SIDE_PROFILE else 1
        if (plan['referenceCollection'] is not True or type(plan.get('maxActions')) is not int
                or not 1 <= plan['maxActions'] <= budget or plan.get('captureStorage') != 'local'
                or 'gripperSerial' in plan or plan.get('overlapPoseWithCapture') is not True):
            raise ValueError('invalid_reference_collection')
        return 'collection'
    return 'prediction'


def exclusions(plan):
    """일반 접근에서만 사용한다. 특수 시험의 방향을 일반 후보로 바꾸지 않는다."""
    mode = approach_mode(plan)
    if 'approachSelection' not in plan:
        return frozenset()
    selection = plan['approachSelection']
    if (not isinstance(selection, dict) or set(selection) != {'excluded', 'stopAtSideWindow'}
            or selection['stopAtSideWindow'] is not True):
        raise ValueError('invalid_approach_selection')
    labels = selection['excluded']
    if (plan.get('controllerProfile') != SEQUENCE_V2 or not isinstance(labels, list)
            or not mode and (plan.get('jointTiming') != SIDE_PROFILE or set(plan['profiles']) != set(ONSET_MS))
            or not all(type(label) is str and label in plan['profiles'] for label in labels)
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
    if approach_mode(plan) or plan.get('jointTiming') not in (SIDE_PROFILE, PREEMPTIVE_PROFILE):
        raise ValueError('unsupported_approach_source')
    blocked = sorted(set(interrupted_directions(rows)).intersection(plan['profiles']))
    if not exclusions(plan).issubset(blocked):
        raise ValueError('recorded_exclusions_changed')
    candidate = dict(plan, jointTiming=SIDE_PROFILE,
                     approachSelection=dict(excluded=blocked, stopAtSideWindow=True))
    candidate.pop('preemptiveReferences', None)
    exclusions(candidate)
    return candidate


def prepare_approach(plan, rows, *, references=None, round_trips=None, collection=False):
    """입력 명령표와 횟수를 유지한다. 수집과 예측은 서로 변환할 수 없는 별도 계획이다."""
    if approach_mode(plan) or collection == (references is not None):
        raise ValueError('approach_mode_conflict')
    blocked = sorted(set(interrupted_directions(rows)).intersection(plan['profiles']))
    if not exclusions(plan).issubset(blocked):
        raise ValueError('recorded_exclusions_changed')
    candidate = dict(plan, approachSelection=dict(excluded=blocked, stopAtSideWindow=True))
    if round_trips is not None:
        if (plan.get('jointTiming') != PREEMPTIVE_PROFILE or not isinstance(round_trips, list)
                or plan.get('preemptiveReferences') and plan['preemptiveReferences'] != round_trips):
            raise ValueError('prediction_round_trip_changed')
        candidate['preemptiveReferences'] = round_trips
    if collection:
        candidate['referenceCollection'] = True
    else:
        candidate['motionReferences'] = references
    exclusions(candidate)
    return candidate

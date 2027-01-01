"""V2의 등록된 한국어 지시와 후보 방향 대조. 일치해도 동작을 승인하지 않는다."""

RETURN = '열린 빈 집게를 10차 시작 자세로 복귀'
UP = ('wrist/up', 'elbow/up', 'shoulder/up')
APPROACH = '열린 빈 집게로 분홍 기둥에 접근하고 닫기 전에 멈추기'
PARTIAL_RELEASE = '닫기 취소 후 분리 정비와 양안 확인을 거쳐 집게만 한 번 열고 멈추기. 재닫기와 들기 금지.'
WRIST_CLEAR = ('열린 집게의 측면 여유를 손목 상승으로 회복하고 두 영상으로 중심과 깊이를 확인하며 '
               '어깨로 접근한다. 조건 충족 시 한 번만 닫는다. 팔꿈치 재하강·열기·들기 금지.')

# 부분 문자열로 부정문이나 예외를 해석하지 않는다. 각 값은 허용 방향의 상한이다.
_MENUS = {
    APPROACH: ('base/left', 'base/right', 'wrist/up', 'wrist/down', 'elbow/up', 'elbow/down', 'shoulder/down'),
    WRIST_CLEAR: ('wrist/up', 'shoulder/down', 'gripper/close'),
    '탁상에 서 있는 분홍 기둥에 열린 턱이 정렬된 경우에만 집게를 한 번 닫고 멈추기. 들지 않기.':
        ('gripper/close',),
    '탁상 기둥을 확인하고 집게를 연 뒤 M2와 M3로 정렬해 한 번 닫고 정지. 들지 않기.':
        ('gripper/open', 'wrist/up', 'elbow/down', 'gripper/close'),
    '양쪽 턱과 기둥을 확인하고 실제 이동 결과에 따라 이격과 재진입을 선택해 정렬 후 한 번만 닫기. 열기와 들기 금지.':
        ('wrist/up', 'elbow/down', 'gripper/close'),
    '열린 집게와 기둥을 확인하고 손목으로 이격한 뒤 정렬해 한 번만 닫고 정지. 다시 열거나 들지 않기.':
        ('wrist/up', 'elbow/down', 'gripper/close'),
    '정렬과 하강 여유를 확인하면서 어깨로 깊이를 확보하고 필요하면 손목과 팔꿈치로 정렬한 뒤 한 번만 닫기. 열기와 들기 금지.':
        ('wrist/up', 'elbow/down', 'shoulder/down', 'gripper/close'),
}


def instruction_hold(instruction, labels, *, offline_return=False, partial_release=False):
    """충돌한 후보만 빼고 진행하지 않는다. 복귀는 별도 오프라인 비교에서만 지원한다."""
    if not isinstance(instruction, str) or not instruction.strip():
        return 'instruction_missing'
    if not isinstance(labels, (dict, list, tuple)) or not labels or not all(isinstance(k, str) for k in labels):
        return 'instruction_menu_invalid'
    text = instruction.strip()
    if partial_release:
        allowed = ('gripper/open',) if text == PARTIAL_RELEASE and not offline_return else None
    elif offline_return:
        allowed = UP if text == RETURN else None
    else:
        allowed = _MENUS.get(text)
    if allowed is None:
        return 'instruction_unsupported'
    if not set(labels).issubset(allowed):
        return 'instruction_action_conflict'
    return None

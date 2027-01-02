"""정지 원본 한 쌍에서 V2 접근 투표와 닫기 전 직접 관측 조건을 대조한다.

기준이 없는 접근에는 새 기준을 만들지 않는다. 빈 차단 목록도 구동 허가가 아니다.
시각, 정착, 연속 관측과 출력 이력은 회차 단위에서 따로 확인한다.
"""
import cv2

from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.open_grasp import open_projection
from learning.sequence_approach import SequenceApproachPolicy
from learning.table_grip import (CLOSE, MAX_CENTER_OFFSET_PX, TableGripPolicy, balanced_contours,
                                 close_geometry_blockers, stable, table_scene)
from learning.visual_servo import VisualServo


class _ApproachObservation(SequenceApproachPolicy):
    """접근의 observe_open_side와 근접 판독기에 직접 기하 측정만 덧붙인다."""

    def grip_geometry(self, rgb, encoded, near, f, tip, near_image):
        TableGripPolicy.grip_geometry(self, rgb, encoded, near, f, tip, near_image)
        self.detection = near

    def __init__(self, policy):
        self.view_id = policy.view_id
        self.near = policy.near
        self.open_start_approach = policy.open_start_approach
        self.check_shallow_color_core = policy.check_shallow_color_core


def observe_close(policy, side, near, *, eligible):
    """등록된 일반 접근 또는 탁상 단독 닫기의 정지 관측만 재생한다."""
    bound = (type(policy) is TableGripPolicy and getattr(policy, 'label', None) == CLOSE
             and isinstance(getattr(policy, 'anchor', None), dict))
    if ((not bound and type(policy) not in (SequenceApproachPolicy, VisualServo))
            or policy.view_id != LEGACY_SIDE_VIEW or policy.calibrated_view != policy.view_id):
        return dict(vote=None, features=None, blockers=['unsupported_policy'], referenceBound=False)

    blockers = []
    result = dict(vote=None, features=None, blockers=blockers, referenceBound=bound)
    try:
        vote = policy.predict(side, near, eligible=eligible)
        result['vote'] = vote
        original = vote['features']
        if not original:
            blockers.append('reference_scene_mismatch' if vote.get('detail') == 'table_prism_moved'
                            else 'observation_unavailable')
            return result
        approach = SequenceApproachPolicy.decide(policy, original, eligible=[]) if bound else vote
        if approach['action'] != 'hold' or approach['reason'] != 'preclose_ready':
            blockers.append('approach_not_ready')
        if bound:
            f = original
            if not table_scene(policy.anchor, f):
                blockers.append('reference_scene_mismatch')
            if not stable(policy.anchor, f):
                blockers.append('reference_unstable')
            if vote['action'] != CLOSE or vote['reason'] != 'table_close_trial':
                blockers.append('close_not_selected')
        else:
            try:
                observer = _ApproachObservation(policy)
                f = observer.observe(side, near)
            except (ValueError, cv2.error):
                blockers.append('direct_geometry_unavailable')
                return result
            if any(k not in f or f[k] != v for k, v in original.items()):
                blockers.append('observation_mismatch')
                return result
        blockers.extend(close_geometry_blockers(f))
        if not abs(f['nx']) <= MAX_CENTER_OFFSET_PX:
            blockers.append('center_offset')
        if not balanced_contours(f):
            blockers.append('contour_imbalance')
        result['features'] = f
        if not bound:
            # 단면 진단이 실패해도 원래 정책·형상 판정은 변경하지 않는다.
            try:
                result['projection'] = open_projection(f, observer.detection, near)
            except (AttributeError, IndexError, KeyError, TypeError, ValueError, cv2.error):
                result['projection'] = None
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, cv2.error):
        blockers.append('observation_unavailable')
    return result

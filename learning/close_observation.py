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
        if self.preemptive:
            profile = open_projection(f, near, near_image)['near']
            f['preemptiveBracket'] = (profile['bracketFromObjectTopPx'] if profile['bracketed'] else None)

    def __init__(self, policy):
        self.preemptive = getattr(policy, 'timings', {}).get('elbow/up', {}).get('preemptiveClearance')
        self.view_id = policy.view_id
        self.near = policy.near
        self.open_start_approach = policy.open_start_approach
        self.check_shallow_color_core = policy.check_shallow_color_core


def observe_close(policy, side, near, *, eligible):
    return measure_vote(policy, side, near, eligible=eligible)


def measure_vote(policy, side, near, *, eligible, vote=None):
    """정지 투표를 유지한 채 같은 두 원본의 직접 측정을 추가한다."""
    bound = (type(policy) is TableGripPolicy and getattr(policy, 'label', None) == CLOSE
             and isinstance(getattr(policy, 'anchor', None), dict))
    if ((not bound and type(policy) not in (SequenceApproachPolicy, VisualServo))
            or policy.view_id != LEGACY_SIDE_VIEW or policy.calibrated_view != policy.view_id):
        return dict(vote=None, features=None, blockers=['unsupported_policy'], referenceBound=False)

    blockers = []
    result = dict(vote=None, features=None, blockers=blockers, referenceBound=bound)
    try:
        if vote is None:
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
            evidence = vote.get('closeEvidence', {})
            f = original
            if 'sideProjectionProfile' in evidence.get('features', {}):
                f = dict(original, sideProjectionProfile=evidence['features']['sideProjectionProfile'])
            result['projection'] = evidence.get('projection')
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
            # 원래 접근 투표는 보존한다. 단면이 없으면 전이는 보류한다.
            try:
                result['projection'] = open_projection(f, observer.detection, near)
            except (AttributeError, IndexError, KeyError, TypeError, ValueError, cv2.error):
                result['projection'] = None
    except (AttributeError, IndexError, KeyError, TypeError, ValueError, cv2.error):
        blockers.append('observation_unavailable')
    return result

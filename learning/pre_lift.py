"""닫기 전 탁상과 닫기 후 정지한 두 영상의 공통 파지 안정성 검사."""
from itertools import combinations
import math

from learning.action_execution import finite
from learning.limited_scene_cycle_assessment import POLICY, final_table_stability

MAX_STOP_DRIFT_DEG = .18


def stability(base, objects, states):
    """원본 좌표만 비교한다. 실제 턱 판독·시간·동일 명령·정지 증명은 호출자가 검사한다."""
    if len(states) != len(objects) or len(states) < 2:
        raise ValueError('two_new_pairs_required')
    if not all(len(s) == 3 and all(finite(v) for v in s) and s[2] > 0 for s in states):
        raise ValueError('invalid_gripper_state')
    shift = max(math.dist(a[:2], b[:2]) for a, b in combinations(states, 2))
    gap = max(s[2] for s in states)-min(s[2] for s in states)
    if shift > POLICY['maximumGripperRelativeDistancePx'] or gap > POLICY['maximumRetentionGapChangePx']:
        raise ValueError('object_slipped')
    if not final_table_stability(objects[0], objects)['accepted']:
        raise ValueError('unstable_grasp')
    if not all(abs(o['bottom']-base['bottom']) <= POLICY['maximumTableBottomDifferencePx']
               and 2*abs(o['center'][0]-base['center'][0]) < min(o['bbox'][2], base['bbox'][2])
               for o in objects):
        raise ValueError('close_object_displaced')
    return dict(relativeShiftPx=shift, gapChangePx=gap)

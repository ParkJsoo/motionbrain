"""집게 위 영상 하단에 접근한 기둥에서, 재진입 전에 이격 한 번만 검토한다."""
import cv2
import numpy as np

from learning.sequence_approach import (
    JITTER, SequenceApproachPolicy, _depth_verified, _jaw, alignment_stable, observed_progress,
    side_progress,
)

MODE = 'edge_clearance_v1'
UP = 'elbow/up'


def tracked_depth(rgb, tip, object_top):
    """전완 표식으로 찾은 턱의 왼쪽 끝과 같은 암부에서만 아랫단을 읽는다."""
    x, y = map(round, tip)
    if not (10 <= x <= rgb.shape[1]-64 and 60 <= y <= rgb.shape[0]-44):
        return None
    patch = rgb[y-60:y+44, x-10:x+64].max(axis=2)
    depths = []
    for threshold in (65, 80, 95):
        _, labels, stats, _ = cv2.connectedComponentsWithStats(np.uint8(patch < threshold))
        candidates = np.flatnonzero(stats[1:, 4] >= 200) + 1
        if len(candidates) != 1:
            return None
        label = candidates[0]
        left, top, _, height, _ = stats[label]
        bottom = int(top+height-1)
        # 같은 윤곽의 첫 5개 열로 끝점을 재확인한다. 아랫단을 자르는 창은 쓰지 않는다.
        edge = np.nonzero(labels[:, left:left+5] == label)[0]
        if (abs(left-10) > JITTER or len(edge) < 4 or abs(np.median(edge)+y-60-tip[1]) > JITTER
                or not 8 <= bottom+y-60-tip[1] <= 35
                or np.any(labels[bottom-1:bottom+1, -2:] == label)):
            return None
        depths.append(y-60+bottom-object_top)
    return depths if max(depths)-min(depths) <= 4 else None


def visible(f):
    return (f and f.get('sideTracking') == 'paired_markers' and _depth_verified(f)
            and f['sx'] > f['width']/2 + JITTER and -60 <= f['sy'] < 0
            and 110 <= f['gap'] <= 145 and min(f['leftMargin'], f['rightMargin']) >= 12
            and abs(f['nx']) <= 8 and f['ny'] > 44 and f['nearBottomMargin'] > JITTER)


def start_window(f):
    # 직전 하강에서 하단 여유가 14px 줄었다. 흔들림까지 고려해 이 구간의 하강을 보류한다.
    return (visible(f) and max(f['distalDepth'])-min(f['distalDepth']) <= JITTER
            and f['sy'] > -35 and f['nearBottomMargin'] <= 14 + JITTER
            and 38 <= f['objectWidth'] <= 52 and 38 <= f['objectHeight'] <= 50)


def stable(a, b):
    return (visible(a) and visible(b) and alignment_stable(a, b)
            and abs(a['nearBottomMargin']-b['nearBottomMargin']) <= JITTER)


def cleared(a, b):
    return (visible(b) and observed_progress(a, b, UP) and side_progress(a, b)
            and min(a['distalDepth'])-max(b['distalDepth']) > JITTER
            and a['ny']-b['ny'] > JITTER and b['nearBottomMargin']-a['nearBottomMargin'] > JITTER)


class EdgeClearancePolicy(SequenceApproachPolicy):
    def grip_geometry(self, rgb, raw, near, f, tip, image):
        _, y, _, h = near['object']['bbox']
        f['nearBottomMargin'] = self.near.policy['objectRoi'][3]-y-h
        f['distalDepth'] = tracked_depth(rgb, tip, f['sideBox'][1])

    def decide(self, f, *, close_receipt=None, active_action=None, eligible=None, compare_goal_set=False):
        if not visible(f):
            return self.result('hold', 'edge_geometry_unverified', f)
        vote = super().decide(f, close_receipt=close_receipt, active_action=active_action,
                              eligible=eligible, compare_goal_set=compare_goal_set)
        # 일반 접근의 하강 여유 부족은 이격 실패가 아니다. 이 경로는 아래에서
        # 독립적으로 검증한 M3 상승만 반환하며 하강이나 다른 보류는 허용하지 않는다.
        if active_action is not None or (vote['action'] == 'hold'
                                         and vote['reason'] != 'descent_side_room_unverified'):
            return vote
        if not start_window(f):
            return self.result('hold', 'edge_reobserve', f)
        # 시연에서 이격 방향과 재진입 방향의 기울기를 비교한다. 방향을 강제하지 않는다.
        path = self._side_direction(f, eligible)
        if path['action'] != UP or path['reason'] != 'clear_before_descent':
            return self.result('hold', 'edge_clearance_unavailable', f)
        return path

    def _clearance_start(self, start, retreat, wrist_mode):
        return start_window(start)

    def _during(self, f, active, matched):
        start = active['startFeatures']
        if (active['label'] != UP or not start_window(start)
                or f['sx']-start['sx'] > JITTER or _jaw(f)[0]-_jaw(start)[0] > JITTER
                or f['ny']-start['ny'] > JITTER or start['nearBottomMargin']-f['nearBottomMargin'] > JITTER
                or max(f['distalDepth'])-min(start['distalDepth']) > JITTER):
            return self.result('hold', 'edge_motion_unverified', f)
        vote = super()._during(f, active, matched)
        if vote.get('motionDecision') == 'continue' and not alignment_stable(start, f):
            return self.result('hold', 'visual_brake', f, motionDecision='planned_stop')
        return vote

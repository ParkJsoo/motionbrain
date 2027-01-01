"""같은 가상 100대에서 직접 접근과 반전 후 재진입을 비교한다. 장치 명령은 만들지 않는다."""
from collections import Counter

import numpy as np

from learning.pick_descent import COUNT, LOWER, LOWER_WRIST, LIFT_WRIST, Descent, accepted, progress
from learning.pick_reach import Projection
from learning.sequence_approach import JITTER

UP, DOWN, ELBOW = 'wrist/up', 'wrist/down', 'elbow/down'
PITCH = {UP: LIFT_WRIST, DOWN: LOWER_WRIST, ELBOW: LOWER}
# M5는 가상 각도 증분이다. 양수는 가까운 영상에서 물체가 오른쪽으로 이동하는 방향이다.
YAW = {'left': 2., 'right': -2., 'left_long': 2.5, 'right_long': -2.5}
ROUTES = {
    'elbow_first': (ELBOW, DOWN),
    'wrist_first': (DOWN, ELBOW),
    'wrist_reverse': (UP, DOWN, DOWN, ELBOW),
    'cross_return': (UP, ELBOW, DOWN),
    'lift_twice': (UP, UP, ELBOW, DOWN, DOWN),
    'lift_three': (UP, UP, UP, ELBOW, DOWN, ELBOW),
    'left_right': ('left', 'right_long', ELBOW, DOWN),
    'right_left': ('right', 'left_long', ELBOW, DOWN),
    'clear_left_right': (UP, UP, UP, 'left', 'right_long', ELBOW, DOWN, ELBOW),
    'clear_right_left': (UP, UP, UP, 'right', 'left_long', ELBOW, DOWN, ELBOW),
}


class Detour(Descent):
    def project(self, path):
        # Descent의 실측 M2·M3 반응에 투영 모델의 M5 회전 효과만 더한다.
        sx, sy, turned, _, depth = Projection.project(self, path[..., :4])
        # 링크의 섭동을 포함한 회전 반경을 써야 하므로 원래 모델로 yaw 차분을 구한다.
        pitch = path[..., :4].copy()
        pitch[..., 0] = 0.
        straight = Projection.project(self, pitch)[2]
        nx, ny = self.scene.near[:2]
        return sx, sy, nx+path[..., 4]+(turned-straight), ny+path[..., 5], depth

    def increment(self, label):
        if label in PITCH:
            return self.steps[PITCH[label]]
        if label not in YAW:
            raise ValueError('unsupported_detour')
        step = np.zeros((COUNT, 6))
        step[:, 0] = self.gain[:, 0]*YAW[label]
        return step


def audit(p, query, route):
    """예정 경로의 각 정지점에서 진입과 광학 종점을 구분한다. 실물 정책의 선택은 별도다."""
    if not isinstance(route, (list, tuple)) or not route or any(
            not isinstance(a, str) or a not in PITCH and a not in YAW for a in route):
        raise ValueError('unsupported_detour')
    q = np.zeros((COUNT, 6))
    reason = np.full(COUNT, 'incomplete', dtype='U24')
    live = np.ones(COUNT, bool)
    entered = np.zeros(COUNT, bool)
    trace = []

    def stop(mask, why):
        reason[live & mask] = why
        live[mask] = False

    def record(obs, ready, label):
        sx, sy, nx, ny, depth, _ = obs.T
        centered = np.abs(nx) <= p.band
        # 현재 깊은 목표의 하강 여유에 해당하는 좌표만 센다. 위로 이격한 상태는 제외한다.
        room = ((sx >= -6) & (sx < 35) & (sy >= 0) & (sy < 82) & (ny < 44)
                & (depth < 97) & (depth-sy >= 8) & (depth-sy <= 35))
        entered[live & centered & (room | ready)] = True
        trace.append(dict(label=label, reached=int(live.sum()),
                          aligned=int((live & centered & (room | ready)).sum()),
                          optical=int((live & centered & ready).sum())))
        stop(ready & centered, 'optical')

    def check_contact(end):
        for i in np.flatnonzero(live):
            if not accepted(query, q[i], end[i]):
                reason[i], live[i] = 'contact_or_limit', False

    obs, bad, ready = p.state(q)
    stop(bad, 'invalid_start')
    check_contact(q)
    record(obs, ready, 'start')
    for label in route:
        if not live.any():
            break
        lateral = label in YAW
        motion = p.increment(label)
        end = q+motion
        # 기둥보다 높은 구간에서만 횡이동과 복귀를 비교한다.
        path = q+np.linspace(0, 1, 21)[:, None, None]*motion
        _, sy, nx, _, depth = p.project(path)
        if lateral:
            stop(((sy > -35) | (depth >= 0)).any(0), 'sweep_blocked')
            stop((np.abs(path[..., 0]) > 3).any(0), 'yaw_limit')
        else:
            stop((np.abs(nx) > p.band).any(0), 'outside_center')
        last, lost, miss = p.score(path)
        stop(lost, 'outside_view')
        check_contact(end)
        after = np.column_stack([last, end[:, 1]+p.scene.shoulder])
        if lateral:
            moved = np.sign(YAW[label])*(after[:, 2]-obs[:, 2]) > JITTER
        else:
            moved = progress(p, obs, after, PITCH[label])
        stop(~moved, 'short')
        record(after, miss == 0, label)
        q, obs = end, after
    return dict(controlEligible=False, entered=int(entered.sum()), trace=trace,
                counts=dict(Counter(reason.tolist())))

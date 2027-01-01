"""탁상 파지 후보의 양안 시야와 가상 접촉을 함께 비교한다. 실물 제어에는 사용하지 않는다."""
import numpy as np

from learning.pick_descent import COUNT, Descent, LABELS, MOVES
from learning.pick_transfer import OFFSETS, SERVO_MAX, SERVO_MIN
from learning.sequence_approach import JITTER
from learning.stationary_pick_policy import UNRESOLVED_PX
from learning.table_grip import centered, overlap

SHOULDER = 'shoulder/down'


def witness(masks, box, mark):
    """실제 닫기 영상의 세 밝기에서 마지막으로 나란히 보인 두 열의 범위. 첫 열린 표식 기준."""
    x, y, w, h = box
    depths, pairs = [], []
    for mask in masks:
        if mask.ndim != 2 or mask.dtype != bool or mask.shape[1] != w or mask.shape[0] > h:
            raise ValueError('invalid_jaw_mask')
        rows, cols = np.nonzero(mask[:, :-1] & mask[:, 1:])
        if not len(rows):
            raise ValueError('missing_edge_pair')
        depths.append(int(rows[-1])+1)
        # 두 열의 좌우 바깥 경계와 겹침 깊이를 보존한다.
        pairs.append([[x+cols[-1], y+depths[-1]], [x+cols[-1]+2, y+depths[-1]]])
    if not overlap(depths, h):
        raise ValueError('unverified_edge')
    if np.shape(mark) != (2,) or not np.isfinite(mark).all():
        raise ValueError('invalid_reference_mark')
    return np.asarray(pairs, float)-mark


def visible(scene, end, q, mark, trace, margin):
    """열린 표식과 과거 닫기 중 보였던 부분만 함께 회전한다. 가려졌던 영역을 채우지 않는다."""
    trace = np.asarray(trace, float)
    if (trace.ndim != 4 or trace.shape[1:] != (3, 2, 2) or len(trace) < 2
            or np.shape(mark) != (2,) or not np.isfinite(mark).all()
            or not np.allclose(trace[..., 1, :]-trace[..., 0, :], [2., 0.])
            or not np.isfinite(trace).all() or not np.isfinite(margin) or margin < 0):
        raise ValueError('invalid_visibility_trace')
    _, _, width, height = scene.box
    angle = np.deg2rad(q[:, 1:4].sum(axis=1))[:, None, None, None]
    c, s = np.cos(angle), np.sin(angle)
    dx, dy = (trace+(np.asarray(mark)-scene.chain[-1])).transpose(3, 0, 1, 2)
    x = end[:, 0, None, None, None]+dx*c-dy*s
    depth = end[:, 1, None, None, None]+dx*s+dy*c
    return ((np.abs(x) <= width/2-margin) & (depth >= .2*height+margin)
            & (depth < min(135, height-4)-margin)).all(axis=(1, 2, 3)) & (
                np.ptp(depth, axis=(2, 3)) <= 4).all(axis=1)


class Visibility(Descent):
    """같은 난수와 실측 반응을 경로별로 재사용한다. 기둥 이동은 별도 정지 배치 가설이다."""

    def __init__(self, scene, samples, seed, *, shift_px=0., near_delta=None):
        super().__init__(scene, samples, seed, 4.25)
        self.shift = float(shift_px)
        if near_delta is None and self.shift == 0:
            near_delta = np.zeros((COUNT, 2))
        self.delta = np.asarray(near_delta, float)
        if (not np.isfinite(self.shift) or self.delta.shape != (COUNT, 2)
                or not np.isfinite(self.delta).all()):
            raise ValueError('invalid_placement')
        self.moves = {LABELS[a]: self.steps[a] for a in MOVES}
        if SHOULDER in samples:
            data = np.asarray(samples[SHOULDER], float)
            if (data.ndim != 2 or data.shape[1] != 3 or not len(data) or not np.isfinite(data).all()
                    or np.any(data[:, 0] >= 0) or np.any(data[:, 0] < -5)):
                raise ValueError('invalid_shoulder_sample')
            rng = np.random.default_rng([seed, 51, 5])
            step = np.zeros((COUNT, 6))
            step[:, [1, 4, 5]] = data[rng.integers(len(data), size=COUNT)]
            self.moves[SHOULDER] = step

    def project(self, path):
        sx, sy, nx, ny, depth = super().project(path)
        return sx, sy, nx+self.delta[:, 0], ny+self.delta[:, 1], depth

    def audit(self, route, query, policy, mark, trace, anchor, near_trace, *, margin=JITTER):
        """경로 통과, 광학 종점, 앞 턱 시야, 접촉을 같은 가상 팔별로 교차한다."""
        if not isinstance(route, (list, tuple)) or any(label not in self.moves for label in route):
            raise ValueError('unsupported_visibility_route')
        contours = np.asarray(anchor['contourDistances'], float)
        history = np.asarray(near_trace, float)
        if (anchor.get('bothVisible') is not True or anchor.get('sideTracking') != 'paired_markers'
                or contours.shape != (2,) or not np.isfinite(contours).all()
                or history.shape != (len(trace), 2) or not np.isfinite(history).all()
                or np.any(history < 0) or np.any(history[:-1] <= UNRESOLVED_PX)
                or np.any(history > np.minimum.accumulate(history, axis=0)+JITTER)
                or not np.all(history[0]-history[-1] > JITTER)):
            raise ValueError('invalid_contour_history')
        sc = self.scene
        x0, _, gap, left, right, _ = sc.near
        x, y, w, h = sc.box
        shift = self.shift/w
        q = np.zeros((COUNT, 6))
        valid = np.full(COUNT, 25 <= x+self.shift <= 1920-130 and 60 <= y <= 1080-135
                        and w <= 130, dtype=bool)

        def contact(i, end, closing):
            state = query(shift, tuple(q[i, :4]), tuple(end[i, :4]), closing)
            return state == ('close_bilateral' if closing else 'optical_hold',)*len(OFFSETS)

        for label in (None, *route):
            step = self.moves[label] if label else np.zeros_like(q)
            path = q+np.linspace(0., 1., 21)[:, None, None]*step
            end, lost, miss = self.score(path)
            theta = path[..., 1]+sc.shoulder
            valid &= ~lost & ((theta >= SERVO_MIN) & (theta <= SERVO_MAX)).all(0)
            valid &= (np.abs(self.project(path)[2]) <= self.band).all(0)
            for i in np.flatnonzero(valid):
                valid[i] = contact(i, path[-1], False)
            q = path[-1]

        optical = valid & (miss == 0)
        for i in np.flatnonzero(optical):
            sx, sy, nx, ny, depth = end[i]
            dx = nx-x0
            f = dict(objectHeight=anchor['objectHeight'], objectWidth=anchor['objectWidth'],
                     sx=sx, sy=sy, nx=nx, ny=ny,
                     gap=gap, width=w, height=h, sideTracking=anchor['sideTracking'],
                     distalDepth=[depth]*3, leftMargin=left+dx, rightMargin=right-dx,
                     contourDistances=[contours[0]+dx, contours[1]-dx])
            optical[i] = (min(f['contourDistances']) >= 12 and centered(f)
                          and policy.decide(f, eligible=())['reason'] == 'preclose_ready')
        sight = visible(sc, end, q, mark, trace, margin)
        sight &= (w/2-np.abs(end[:, 0]) > JITTER) & (end[:, 4]+margin < 135)
        # 실측 수축량을 옮겨 마지막 관측 전 조기 제동 또는 윤곽 교차가 예상되는 경우를 뺀다.
        # 종점에서 실제 제동·지지 여부를 추정하지 않는다.
        start = contours+(end[:, 2:3]-x0)*[1., -1.]
        projected = start[:, None, :]+(history-history[0])
        tracked = ((projected[:, :-1] > UNRESOLVED_PX).all(axis=(1, 2))
                   & (projected[:, -1] >= 0).all(axis=1))
        both = optical & sight & tracked
        passed = both.copy()
        for i in np.flatnonzero(both):
            passed[i] = contact(i, q, True)
        return dict(controlEligible=False, trainingEligible=False, count=COUNT,
                    path=int(valid.sum()), optical=int(optical.sum()), visible=int((valid & sight).sum()),
                    joint=int(both.sum()), bilateral=int(passed.sum()),
                    lanes=np.flatnonzero(passed).tolist())

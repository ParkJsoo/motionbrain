"""정지 장면의 허용 후보를 같은 명령의 정착 후 변위로 비교한다."""
from copy import deepcopy
from math import dist

from learning.action_execution import finite
from learning.action_journal import digest
from learning.approach_prediction import AXES, ApproachPredictor
from learning.autonomous_output import LiveApproachCatalog, PoseRejected
from learning.sequence_approach import JITTER, LATERAL


def _gain(policy, vote, estimate):
    """관측 오차까지 포함한 구간에서 가장 불리한 진행량. 실제 정지 검사는 별도다."""
    if estimate['status'] != 'predicted':
        return None
    f, label = vote['features'], vote['action']
    low, high = estimate['lowerPx'], estimate['upperPx']
    direction = policy._direction(label)
    if direction is None:
        return None
    for i in policy.responses[label]['progressChannels']:
        if i >= len(AXES):
            return None
        axis = AXES[i]
        if direction[i] > 0 and low[axis] < -JITTER or direction[i] < 0 and high[axis] > JITTER:
            return None
    if (f['sy'] + high['sy'] >= .45*f['height'] or f['leftMargin'] + low['nx'] < 3
            or f['rightMargin'] - high['nx'] < 3):
        return None
    worst_center = max(abs(f['nx'] + x['nx']) for x in (low, high))
    if label in LATERAL:
        return abs(f['nx']) - worst_center
    if label.endswith('/down'):
        if low['sy'] <= JITTER or worst_center > policy.center_band:
            return None
        if policy.descent_side_room(f, label) is not None and f['sx'] + high['sx'] + JITTER >= f['width']/2:
            return None
    elif high['sy'] >= -JITTER:
        return None
    if vote['reason'] == 'clear_before_centering':
        return -high['sy']
    if vote['reason'] == 'clear_before_descent':
        if high['ny'] >= -JITTER:
            return None
        slope = vote['directionSlopes']['wrist/down']
        return -high['sx'] - slope * max(0., -low['sy'])
    if vote['reason'] in ('shoulder_reentry', 'wrist_reentry'):
        if high['sx'] > vote['sideRoomPx'] - JITTER or low['ny'] < -JITTER:
            return None
        return low['sy']
    # 처음 선택한 광학 창까지의 잔차만 비교한다. 예측 좌표로 깊이나 접촉을 만들지 않는다.
    target = vote['residualPx'][:len(AXES)]
    error = [max(abs(t-low[k]), abs(t-high[k])) for k, t in zip(AXES, target)]
    return dist(target, [0.]*len(target)) - dist(error, [0.]*len(error))


class MotionPolicy:
    """정지 후보와 전송 직전 모두 같은 명령·자세를 요구한다. 구동 중에는 호출하지 않는다."""

    def __init__(self, plan, policy, *, calibration=False):
        from learning.approach_references import load_rows
        self.plan = deepcopy(plan)
        self.predictor = ApproachPredictor(load_rows(plan, calibration=policy if calibration else None))
        profiles = {k: {field: v for field, v in profile.items() if field != 'shoulderRangeDeg'}
                    for k, profile in plan['profiles'].items()}
        self.catalog = LiveApproachCatalog(profiles, excluded=policy.excluded)
        self.catalog.sequence_v2 = True
        self.catalog.timings = policy.timings

    def select(self, policy, candidates, pose):
        from learning.approach_references import context_key
        f = candidates[0]['features']
        if (not isinstance(pose, dict) or not finite(pose.get('angle')) or not 0 < pose['angle'] < 360
                or not isinstance(pose.get('session'), str) or not pose['session']):
            return policy.result('hold', 'prediction_pose_unverified', f)
        angle = pose['angle']
        scores, reasons, estimates = {}, {}, {}
        for vote in candidates:
            label = vote['action']
            try:
                command = self.catalog._command_at(label, angle)
            except PoseRejected:
                reasons[label] = 'prediction_pose_unverified'
                continue
            context = context_key(self.plan, label, angle)
            estimate = self.predictor.predict([f], command, trajectory=pose['session'], context=context)
            gain = _gain(policy, vote, estimate)
            if gain is None or not finite(gain) or gain <= JITTER:
                reasons[label] = (estimate['reason'] if estimate['status'] != 'predicted'
                                  else 'predicted_gain_unverified')
                continue
            scores[label] = gain
            estimates[label] = dict(command=command, context=context, pose=pose, gainPx=gain,
                                    **estimate)
        if not scores:
            return policy.result('hold', 'motion_prediction_unverified', f, predictionHolds=reasons)
        best = max(scores.values())
        winners = [v for v in candidates if scores.get(v['action']) == best]
        if len(winners) != 1:
            return policy.result('hold', 'motion_prediction_tied', f, predictedGainsPx=scores)
        winner, = winners
        return dict(winner, predictedGainsPx=scores, predictionHolds=reasons,
                    motionEstimate=estimates[winner['action']])


def same_prediction(first, second):
    """두 정지 쌍에서 같은 예측 조건을 확인한다. 출력 명령은 제출 때 별도 대조한다."""
    estimates = [p.get('motionEstimate') for p in (first, second)]
    return (first['action'] == second['action']
            and all(isinstance(e, dict) and e.get('status') == 'predicted'
                    and finite(e.get('gainPx')) and e['gainPx'] > JITTER for e in estimates)
            and all(estimates[0].get(k) is not None and digest(estimates[0][k]) == digest(estimates[1].get(k))
                    for k in ('command', 'context', 'pose')))


def preflight(catalog):
    """실행 전 비교할 수 있는 정확한 명령만 남긴다. 현재 자세·영상은 매번 다시 검사한다."""
    motion = getattr(catalog, 'motion', None)
    if motion is None:
        return None, dict.fromkeys(catalog.profiles, 'prediction_policy_required')
    validation = motion.predictor.evaluate()
    commands = [g['command'] for g in validation['groups'] if g['improved']]
    blocked = {label: 'motion_prediction_unverified' for label, (cmd, _, _) in catalog.profiles.items()
               if cmd not in commands}
    return validation, blocked

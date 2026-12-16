"""무하중 M4 목표각 계측의 개발용 회귀. 실행기와 독립적으로 원본을 재검증한다."""
import hashlib
import statistics
from pathlib import Path

import numpy as np

from learning.action_execution import finite
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json, _read
from learning.dual_view_policy import usable
from learning.shoulder_route_data import _verified_output, require

FEATURES = ('sx', 'sy', 'nx', 'ny', 'gap')
SCHEMA = 'motionbrain.empty_shoulder_error.v1'


def read_leg(folder):
    folder = Path(folder)
    hashes = {}

    def read(name):
        raw = _read(folder, name)
        hashes[name] = hashlib.sha256(raw).hexdigest()
        return _decode_json(raw)

    before, after = read('before.json'), read('after.json')
    measurement, plan = read('measurement.json'), read('plan.json')
    result = measurement['actionResult']
    require(result.get('executionState') != 'not_sent', 'not_sent')
    require(read('seal.json')['planSha256'] == hashes['plan.json'], 'plan_changed')
    for snap in (before, after):
        BoundedActionHTTP.verify_off_cursor(snap['state'], snap['cap']['bootId'], snap['cursor'], state='IDLE')
    verified = _verified_output(before, result, after, allow_rolled=True)
    action = result['action']
    req = action['request']
    require(result['selectionRole'] == 'supervised_empty_m4_calibration'
            and measurement['request'] == req and measurement['direction'] == result['actionLabel'].split('/')[1]
            and plan['controllerBootId'] == req['bootId']
            and plan['controllerProfile'] == before['cap']['profile'] == 'dual_view_sequence_v1'
            and plan['maxActions'] == 1, 'measurement_contract')
    # 실행기의 일반 결과는 그대로 두고, 확인된 무하중 계측에만 별도 자료를 만든다.
    vote = measurement['admission']['pairs'][-1]
    session = vote['session']
    require(isinstance(session, str) and len(session) == 32
            and all(c in '0123456789abcdef' for c in session), 'invalid_session')
    require(read(f'captures/{session}/actions.jsonl') == result, 'capture_action_changed')
    log = f'captures/{session}/decisions.jsonl'
    raw = _read(folder, log)
    hashes[log] = hashlib.sha256(raw).hexdigest()
    matches = [item for item in map(_decode_json, raw.splitlines()) if item['frameId'] == vote['frameId']]
    require(len(matches) == 1 and dict(matches[0], session=session) == vote
            and vote['frameId'].startswith(session+':')
            and vote['nearFrameId'].startswith(plan['gripperBootId']+':'), 'capture_vote_changed')
    row = _transition(before, result, measurement, plan, verified, hashes)
    row['campaign'] = str(folder.resolve().parent)
    return row


def _transition(before, result, measurement, plan, verified, hashes):
    action = result['action']
    req = action['request']
    start = result['startPoseChecks'][-1]
    angle, target = start['shoulderDeg'], verified['target']
    admitted = measurement['admission']
    vote = admitted['pairs'][-1]
    dispatched = action['startHostBounds']['earliest']
    off = action['outputOffHostBounds']['latest']
    first, last = measurement['postSensorStart'], measurement['postSensorEnd']
    require(all(finite(t) for t in (angle, start['offConfirmedAt'], admitted['acceptedAt'],
                                    dispatched, off, first['offConfirmedAt'], last['offConfirmedAt'],
                                    first['shoulderDeg'], last['shoulderDeg']))
            and 0 <= dispatched-start['offConfirmedAt'] <= .69
            and start['offConfirmedAt'] <= admitted['acceptedAt'] <= dispatched < off
            < first['offConfirmedAt'] < last['offConfirmedAt']
            and abs(verified['start']-angle) <= .18
            and (target-angle)*(target-verified['start']) > 0
            and abs(last['shoulderDeg']-verified['end']) <= .18, 'pose_time_or_identity')
    require(usable(vote, result['offConfirmedAt'], vote['decidedAt'], .69, .69)
            and vote['decidedAt'] <= admitted['acceptedAt']
            and vote['candidateVerifiedOffAt'] == result['offConfirmedAt']
            and usable(vote, result['offConfirmedAt'], dispatched, .69, .69)
            and not vote.get('fault') and all(vote.get(k) is None for k in (
                'activeCommandId', 'activeAcknowledgedAt', 'closeCommandId', 'supervisedMotor'))
            and all(finite(vote['features'][k]) for k in FEATURES), 'invalid_start_view')
    angles = (first['shoulderDeg'], last['shoulderDeg'], verified['end'])
    end = verified['end']
    command = {k:req[k] for k in ('percent', 'targetDegrees', 'durationMs')}
    inputs = dict(startDeg=angle, command=command, view={k:vote['features'][k] for k in FEATURES})
    targets = dict(endDeg=end, deltaDeg=end-angle, errorDeg=end-target,
                   firstOffDeg=angles[0], settledDeg=angles[1], postRangeDeg=max(angles)-min(angles))
    return dict(schemaVersion=SCHEMA, commandId=req['commandId'], bootId=req['bootId'],
                ordinal=action['record']['ordinal'], inputs=inputs, targets=targets,
                outputWindow=[action['outputSequenceBounds'][k] for k in ('first','last')],
                frames=[vote['frameId'],vote['nearFrameId']],
                context=dict(profile=before['cap']['profile'], scene=plan['scene'], external=plan['external'],
                             cameraBoot=plan['gripperBootId'], sideMode=vote.get('sideObservationMode'),
                             nearMode=vote.get('nearObservationMode')),
                sourceHashes=hashes, sourceTrainingEligible=result['trainingEligible'],
                role='offline_empty_shoulder_calibration', controlEligible=False)


def matrix(rows, mode):
    vectors = []
    for row in rows:
        x = row['inputs']
        cmd = x['command']
        vector = [cmd['targetDegrees'], cmd['percent']/100, cmd['durationMs']/1000]
        if mode != 'command':
            vector += [x['startDeg'], cmd['targetDegrees']-x['startDeg']]
        if mode == 'poseView':
            vector += [x['view'][k]/100 for k in FEATURES]
        vectors.append(vector)
    return np.asarray(vectors, dtype=float)


def fit(rows):
    """예정 명령, 실제 시작 자세, 영상만으로 최종 각도 오차를 예측한다."""
    require(bool(rows), 'no_verified_samples')
    require(all(r['context'] == rows[0]['context'] and r['schemaVersion'] == SCHEMA
                and r['role'] == 'offline_empty_shoulder_calibration' for r in rows), 'mixed_contract')
    for key in ('ordinal', 'commandId'):
        require(len({(r['bootId'], r[key]) for r in rows}) == len(rows), 'duplicate_command')
    y = np.array([r['targets']['errorDeg'] for r in rows])
    require(np.isfinite(y).all(), 'invalid_targets')
    models = {}
    for mode in ('command', 'pose', 'poseView'):
        x = matrix(rows, mode)
        require(np.isfinite(x).all(), 'invalid_inputs')
        z = x-x.mean(axis=0)
        w = np.linalg.solve(z.T@z+np.eye(x.shape[1]), z.T@(y-y.mean()))
        models[mode] = dict(center=x.mean(axis=0).tolist(), weights=w.tolist(), intercept=float(y.mean()))
    return models


def train(rows):
    models = fit(rows)
    starts = [r['inputs']['startDeg'] for r in rows]
    ends = [r['targets']['endDeg'] for r in rows]
    boots = sorted({r['bootId'] for r in rows})
    errors = []
    if len(boots) >= 2:
        for boot in boots:
            held = [r for r in rows if r['bootId'] == boot]
            fold = fit([r for r in rows if r['bootId'] != boot])
            for row in held:
                actual = row['targets']['errorDeg']
                e = dict(targetOnly=abs(actual))
                for mode, model in fold.items():
                    x = matrix([row], mode)[0]
                    predicted = model['intercept']+(x-model['center'])@model['weights']
                    e[mode] = abs(float(predicted)-actual)
                errors.append(e)
    return dict(schemaVersion=SCHEMA, n=len(rows), bootGroups=len(boots), models=models,
                context=rows[0]['context'], observedRangeDeg=[min(starts+ends), max(starts+ends)],
                target='endDeg - targetDegrees',
                evaluationRows=len(errors), independentTest=False, controlEligible=False,
                heldOutBootMAE={k:statistics.mean(e[k] for e in errors) for k in errors[0]} if errors else None)


def return_errors(rows):
    """같은 수집의 연속된 상승·하강만 연결한다. 원점 편차는 다음 동작 허가가 아니다."""
    ordered = sorted(rows, key=lambda r: (r['bootId'], r['ordinal']))
    results = []
    for up, down in zip(ordered, ordered[1:]):
        if (up['campaign'] != down['campaign'] or up['context'] != down['context'] or up['bootId'] != down['bootId']
                or down['ordinal'] != up['ordinal']+1
                or up['outputWindow'][1]+1 != down['outputWindow'][0]
                or up['inputs']['command']['targetDegrees'] <= up['inputs']['startDeg']
                or down['inputs']['command']['targetDegrees'] >= down['inputs']['startDeg']):
            continue
        results.append(dict(bootId=up['bootId'], commands=[up['commandId'], down['commandId']],
                            driftBeforeReturnDeg=down['inputs']['startDeg']-up['targets']['endDeg'],
                            returnErrorDeg=down['targets']['endDeg']-up['inputs']['startDeg'],
                            controlEligible=False))
    return results

"""Audit saved V2 observations using the original detection clocks, without fitting a model."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.artifacts import _decode_json, _read
from learning.dual_view_capture import (effective_vote, gripper_image, load_policy, response_vote,
                                        side_image)
from learning.gripper_camera_dataset import read_frame
from learning.robot_yolo_stream import Recorder, data, require
from learning.sequence_approach import SequenceApproachPolicy
from learning.yolo_advice import advise
from tools.observe_policy_yolo import compare


def verified_near(folder, root, plan, vote):
    binding = _decode_json(_read(folder, 'source-binding.json'))
    frame, meta, boot = read_frame(folder, 'frame', root.name)
    require(frame, frameId=vote['nearFrameId'], imageSha256=binding['imageSha256'])
    require(meta, retry=False, requestStartedAt=vote['nearClock']['sourceEarliest'],
            receivedAt=vote['nearClock']['sourceLatest'], persistedAt=vote['nearClock']['availableAt'])
    if boot != plan['gripperBootId'] or data.sha(_read(folder, 'esp32-frame.json')) != binding['metadataSha256']:
        raise ValueError('gripper evidence changed')
    return gripper_image(folder, binding)


def replay(root):
    root = root.resolve(strict=True)
    output = root/'yolo-observer'
    summary = _decode_json(_read(output, 'evaluation.json'))
    predictions = _read(output, 'predictions.jsonl')
    comparison = _read(output, 'comparison.json')
    require(summary, mode='follow', controlEligible=False, trainingEligible=False,
            predictionsSha256=data.sha(predictions), comparisonSha256=data.sha(comparison))
    plan = _decode_json(_read(root, 'plan.json'))
    policy = load_policy(plan)
    if type(policy) is not SequenceApproachPolicy or (root/'actions.jsonl').exists():
        raise ValueError('stationary V2 approach observation required')
    reader = Recorder(root/'external-stream')
    while reader.receipt() is not None:
        pass
    reader.verify(reader.terminal())
    original = compare(root, reader, predictions, 'follow')
    votes = _read(root, 'decisions.jsonl')
    if (_decode_json(comparison) != original or original['decisionsSha256'] != data.sha(votes)
            or original['planSha256'] != data.sha(_read(root, 'plan.json'))):
        raise ValueError('recording and comparison disagree')
    require(summary, recorded=len(reader.files), decisions=len(original['pairs']))
    near = {}
    for path in root.glob('gripper*/capture-*/source-binding.json'):
        binding = _decode_json(_read(path.parent, path.name))
        near[binding['record']['frame']['frameId']] = path.parent
    rows = {r['frameId']: r for r in map(_decode_json, predictions.splitlines())}
    results, dissent = [], {}
    historical = all('yoloAdvice' not in pair for pair in original['pairs'])
    for vote in map(_decode_json, votes.splitlines()):
        row = rows[vote['frameId']]
        frame = reader.files[row['index']]
        if row['status'] == 'processed':
            require(row, cropSha256=data.sha(reader.image(frame).tobytes()))
        side = side_image(reader.root, frame, plan['external'])
        grip = verified_near(near[vote['nearFrameId']], root, plan, vote)
        if (vote['activeCommandId'] is not None or vote['closeCommandId'] is not None
                or not set(vote['eligibleActions']) <= set(plan['profiles'])):
            raise ValueError('unexpected command or candidate')
        earliest = min(vote[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
        candidates = dict(labels=vote['eligibleActions'], after=vote['candidateVerifiedOffAt'])
        baseline = response_vote(policy, side, grip, earliest, None, None, candidates=candidates,
                                 require_candidates=True)
        baseline.update({k: vote[k] for k in ('extClock', 'nearClock', 'decidedAt', 'frameId')})
        effective_vote(baseline, dissent, plan['maxAge'], plan['maxSkew'], sequence_v2=True)
        require(vote, **{k: baseline[k] for k in ('features', 'modelAction', 'action', 'reason')})
        # Older sessions record completion only. New sessions also prove whether
        # the capture process actually received the result before its decision.
        live = vote.get('yoloAdvice')
        if not historical:
            if not isinstance(live, dict):
                raise ValueError('missing live advice')
            row = dict(row, delivery=live['delivery']) if live['delivery'] is not None else None
        advice = advise(policy, baseline, frame, row, side, plan, historical=historical)
        if not historical and live != advice:
            raise ValueError('live advice changed')
        results.append(dict(frameId=vote['frameId'], nearFrameId=vote['nearFrameId'],
                            original=baseline['action'], advice=advice))
    return dict(controlEligible=False, trainingEligible=False, comparisonSha256=data.sha(comparison),
                counts=dict(Counter(r['advice']['status'] for r in results)), pairs=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(replay(args.session), allow_nan=False))

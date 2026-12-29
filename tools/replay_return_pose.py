"""저장된 연속 양안 원본으로 시작 자세를 등록하고 복귀 방향을 비교한다. 장치 접근 없음."""
import argparse
from collections import Counter
import hashlib
from itertools import pairwise
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.action_execution import SEQUENCE_V2
from learning.artifacts import _decode_json
from learning.dual_view_capture import load_policy
from learning.dual_view_policy import usable
from learning.instruction_guard import RETURN, UP, instruction_hold
from learning.perception_replay import images, read, require
from learning.relative_response_policy import COORDS
from learning.return_pose import compare, register
from learning.sequence_approach import SequenceApproachPolicy, stable_pair
from learning.stationary_pick_policy import _near_evidence


def digest(data):
    return hashlib.sha256(data).hexdigest()


def observations(folder, first=1, count=None):
    raw = (folder/'plan.json').read_bytes()
    plan = _decode_json(raw)
    policy = load_policy(plan)
    require(plan['controllerProfile'] == SEQUENCE_V2 and type(policy) is SequenceApproachPolicy
            and 0 < plan['maxAge'] <= .69 and 0 < plan['maxSkew'] <= .69
            and plan['minDispatchVisualReserve'] >= .4, 'unsupported_recording')
    data = (folder/'decisions.jsonl').read_bytes()
    require(data.endswith(b'\n'), 'truncated_decisions')
    lines = data.splitlines()
    count = len(lines) if count is None else count
    require(first > 0 and count >= 2 and first - 1 + count <= len(lines), 'invalid_pair_range')
    votes = [_decode_json(line) for line in lines[first-1:first-1+count]]
    bindings = {}
    for path in folder.glob('gripper*/capture-*/source-binding.json'):
        binding = read(path)
        frame = binding['record']['frame']['frameId']
        require(frame not in bindings, 'duplicate_binding')
        bindings[frame] = path.parent, binding
    boundary = votes[0]['candidateVerifiedOffAt']
    require(type(boundary) in (int, float) and boundary > 0, 'missing_idle_boundary')
    require(all(len({v[k] for v in votes}) == count for k in ('frameId', 'nearFrameId')), 'repeated_image')
    for a, b in pairwise(votes):
        require(a['decidedAt'] < b['decidedAt'] and isinstance(b['previousPair'], dict)
                and all(b['previousPair'][k] == a[k] for k in ('frameId', 'nearFrameId', 'extClock', 'nearClock'))
                and all(a[k]['sourceEarliest'] < b[k]['sourceEarliest'] for k in ('extClock', 'nearClock')),
                'broken_pair_history')
    samples = []
    for v in votes:
        require(not v.get('fault') and all(v.get(k) is None for k in
                ('activeCommandId', 'activeAcknowledgedAt', 'unsafeMotionCommandId', 'closeCommandId', 'supervisedMotor'))
                and v['candidateVerifiedOffAt'] == boundary and v.get('lastUnsafeHold', 0) <= boundary
                and usable(v, boundary, v['decidedAt'], plan['maxAge'], plan['maxSkew'])
                and all(v['decidedAt'] - v[k]['sourceEarliest'] <= plan['maxAge'] - plan['minDispatchVisualReserve']
                        for k in ('extClock', 'nearClock')), 'invalid_idle_interval')
        menu = v['eligibleActions']
        require(menu and set(menu) <= plan['profiles'].keys(), 'unregistered_candidate')
    for v in votes:
        menu = v['eligibleActions']
        side, near, hashes = images(folder, plan, bindings, v)
        f = policy.observe(side, near)
        require(f == v['features'] and policy.decide(f, eligible=menu)['action'] == v['action'] == v['modelAction'],
                'recorded_pose_or_vote_changed')
        rgb = np.asarray(near.convert('RGB'))
        ok, encoded = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        require(ok, 'invalid_near_image')
        buf = encoded.tobytes()
        g = policy.near.observe(buf)
        evidence = _near_evidence({}, buf, g)
        require(evidence.get('nearContourDistancesPx'), 'missing_contours')
        f.update(contourDistances=evidence['nearContourDistancesPx'],
                 bothVisible=g['nearClosingVisibilityGate']['passed'])
        samples.append(dict(frameId=v['frameId'], nearFrameId=v['nearFrameId'], hashes=hashes, features=f,
                            recordedAction=v['action']))
    require(all(stable_pair(a, b, check_depth=True) for a, b in pairwise(samples)), 'unstable_recording')
    record = dict(session=folder.name, firstPair=first, planSha256=digest(raw), decisionsSha256=digest(data),
                  responseSha256=plan['responsePolicy']['sha256'], samples=samples,
                  instructionHold=instruction_hold(plan.get('taskInstruction'), plan['profiles']))
    return record, plan, policy


def replay(reference, current, first, count):
    goal, original, _ = observations(reference, first, count)
    require(goal['instructionHold'] is None, 'conflicting_reference')
    goal['medianPx'] = register(goal['samples'])
    require(not (current/'actions.jsonl').exists(), 'expected_observation_only')
    scene, plan, policy = observations(current)
    require(all(compare(goal['medianPx'], s['features'], policy.responses, RETURN, UP)['reason']
                == 'reference_match' for s in goal['samples']), 'goal_self_check_failed')
    require(goal['session'] != scene['session'] and plan['scene'] == original['scene']
            and plan['external'] == original['external'], 'different_camera_contract_or_same_recording')
    for sample in scene['samples']:
        # 원래 계획은 과거 기록으로만 대조한다. 복귀 비교에 그 후보·명령을 가져오지 않는다.
        sample['comparison'] = compare(goal['medianPx'], sample['features'], policy.responses, RETURN, UP)
    counts = Counter(s['comparison']['reason'] for s in scene['samples'])
    return dict(schema='motionbrain.offline_return_pose.v1', controlEligible=False, trainingEligible=False,
                coordinates=COORDS, reference=goal, current=scene, instruction=RETURN, counts=dict(counts),
                action='hold', reason=scene['instructionHold'] or 'offline_only')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('current', type=Path)
    parser.add_argument('--first', type=int, required=True, help='기준 구간 첫 쌍 번호 (1부터)')
    parser.add_argument('--count', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = replay(args.reference, args.current, args.first, args.count)
    payload = json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)
    with args.output.open('x', encoding='utf-8') as output:
        output.write(payload+'\n')
    print(json.dumps({k: result[k] for k in ('counts', 'action', 'reason', 'controlEligible')}))


if __name__ == '__main__':
    main()

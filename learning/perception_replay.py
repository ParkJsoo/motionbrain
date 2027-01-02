"""한 탁상 촬영의 원본·판단·출력 근거를 대조한다. 제어기와 통신하지 않는다."""
from collections import Counter
import hashlib

import cv2
import numpy as np

from learning import table_decision_replay as decisions
from learning.action_execution import finite, output_snapshot_cursor
from learning.action_journal import validate_row
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json
from learning.dual_view_capture import gripper_image, load_policy, side_image, verified
from learning.dual_view_policy import ACTIONS, transition_output, usable
from learning.gripper_camera_dataset import _validate_frame
from learning.perception_geometry import measure, score
from learning.perception_motion import compare_views
from learning.relative_response_policy import optical_profile
from learning.table_calibration import verify_fixed_fingers
from learning.table_depth import SHOULDER, _estimate
from learning.table_grip import CLOSE, TableGripPolicy, centered, overlap
from learning.visual_servo import reserves


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(file):
    return _decode_json(file.read_bytes())


def key(row):
    return row['frameId'], row['nearFrameId']


def bind_action(action, journal, votes, boot):
    """사후 기록만 검증. ID가 같은 원장의 원행을 재생 중 수정하거나 해소하지 않는다."""
    cid = action['commandId']
    row = journal[cid]
    state = row['phase']
    request = validate_row(row)
    require(min(votes[0][k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
            <= row['request']['createdMonotonic'] <= votes[-1]['decidedAt'], 'command_outside_capture')
    motor, sign = ACTIONS[action['actionLabel']]
    require(request['bootId'] == boot and request['commandId'] == cid and request['motor'] == motor
            and (motor == 4 or request['pwm']*sign > 0) and state == action['executionState']
            and all(k in action and action[k] == v for k, v in row['result'].items()),
            'journal_mismatch')
    pairs = list(map(tuple, action['admissionPairs']))
    selected = [v for v in votes if key(v) in pairs]
    require([key(v) for v in selected] == pairs and len(set(pairs)) == len(pairs)
            and all(v['action'] == action['actionLabel'] for v in selected), 'admission_mismatch')
    evidence = dict(commandId=cid, label=action['actionLabel'], phase=state, admissionPairs=pairs,
                    dispatched=action['dispatchAttempted'], preflightShoulderDeg=[
                        p['shoulderDeg'] for p in action.get('startPoseChecks', [])])
    if state == 'known_terminal':
        transition_output(action, action['actionLabel'], request, action['transitionOffSequence'], None)
        a = action['action']
        start, end = a['startHostBounds'], a['outputOffHostBounds']
        require(len(selected) == 2 and evidence['dispatched'] is True and a['record']['outputOff'] is True
                and a['request'] == request and a['record']['commandId'] == cid
                and start['clockId'] == end['clockId'] and start['earliest'] <= end['latest']
                and all(0 <= t['earliest'] <= t['latest'] for t in (start, end))
                and all(v['decidedAt'] <= start['earliest'] for v in selected), 'terminal_mismatch')
        evidence.update(startEarliest=start['earliest'], offLatest=end['latest'],
                        elapsedMs=a['record']['elapsedMs'], termination=a['record']['reason'])
    elif state == 'not_sent':
        require(evidence['dispatched'] is False and 'action' not in action, 'dispatch_mismatch')
    else:
        raise ValueError('unresolved_action')
    return evidence


def endpoints(before, after, boot, votes, action):
    """검증된 경계에서만 M4 실측과 출력 이력을 사후 대조한다. 기계 정지를 추론하지 않는다."""
    require(before['at'] < min(votes[0][k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
            and votes[-1]['decidedAt'] < after['at'], 'capture_outside_boundaries')
    angles = []
    for sample in (before, after):
        state, ring = sample['state'], sample['ring']
        cursor = output_snapshot_cursor(ring)
        require(sample['boot'] == ring['bootId'] == boot and sample['cursor'] == cursor
                and ring['evidence'] == 'driver_write', 'wrong_output_binding')
        BoundedActionHTTP.verify_off_cursor(state, boot, cursor, state='IDLE')
        m4 = state['shoulderAngle']
        require(all(m4[k] is True for k in ('available', 'sensorConnected', 'sensorFresh', 'sensorReady'))
                and finite(m4['angleDeg']), 'missing_m4')
        angles.append(m4['angleDeg'])
    writes = []
    if action and action['dispatchAttempted']:
        require(action['transitionOffSequence'] == before['cursor'], 'different_output_start')
        writes = action['action']['outputLog']['entries']
    require(before['ring']['dropped'] == after['ring']['dropped']
            and before['ring']['entries'] + writes == after['ring']['entries'], 'output_history_mismatch')
    return dict(shoulderDeg=angles, outputWrites=len(writes))


def interval(v, evidence):
    if not evidence:
        return 'no_action_record'
    if not evidence['dispatched']:
        return 'no_dispatch'
    if v['decidedAt'] < evidence['startEarliest']:
        return 'before'
    if min(v[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) > evidence['offLatest']:
        return 'after_off'
    return 'motion_or_boundary'


def images(folder, plan, bindings, v):
    frame, near_id = key(v)
    session, number = frame.rsplit(':', 1)
    require(session == folder.name and number.isdecimal() and near_id.split(':')[0] == plan['gripperBootId'],
            'different_capture')
    c = folder/'external-stream'
    meta = read(c/'host-ingress'/f'{int(number):04d}.json')
    require(meta['frameId'] == frame and meta['metadataFile'] == f'frame-{int(number):04d}.json'
            and meta['imageFile'] == f'frame-{int(number):04d}.bgra.lzbitmap', 'external_frame_mismatch')
    path, binding = bindings[near_id]
    record = binding['record']
    # 선택 행에 뒤 단계의 영상 ID가 섞여도 원본 디코드 전에 시각 대조를 끝낸다.
    require(record['hostClockId'] == session and record['frame']['frameId'] == near_id
            and all(record['context'].get(k) == val for k, val in plan['scene'].items()), 'near_frame_mismatch')
    for clock, source, received in ((v['extClock'], meta, 'stdoutReadAt'),
                                    (v['nearClock'], record, 'persistedAt')):
        require(all(clock[k] == source[k] for k in ('sourceEarliest', 'sourceLatest'))
                and clock['availableAt'] == source[received]
                and 0 <= clock['sourceEarliest'] <= clock['sourceLatest']
                <= clock['availableAt'] <= v['decidedAt'], 'clock_mismatch')
    jpeg = _decode_json(verified(path/'esp32-frame.json', binding['metadataSha256']))
    require(jpeg['sessionId'] == jpeg['hostClockId'] == session and jpeg['persistedAt'] == record['persistedAt']
            and jpeg['requestStartedAt'] <= record['sourceEarliest'] <= record['sourceLatest']
            <= jpeg['receivedAt'] <= jpeg['persistedAt'], 'jpeg_binding_changed')
    frame_info, _, _ = _validate_frame(path, jpeg, verified(path/'esp32-frame.jpg', binding['imageSha256']),
                                       session, persisted=True)
    require(frame_info['frameId'] == near_id, 'jpeg_binding_changed')
    side = side_image(c, meta, plan['external'])
    near = gripper_image(path, binding)
    return side, near, dict(side=meta['imageSha256'], near=binding['imageSha256'])


def fixed(anchors, current):
    """고정 위치·배율 대조. 실제 정책의 기준 사진과 촬영 내 진단 기준을 구별한다."""
    # 기존 검사가 첫 실패에서 반환하는 경우에도 양 턱의 원점 점수를 모두 보존한다.
    scores = [[float(cv2.matchTemplate(current[:120, x:x+w], a[:120, x:x+w],
                                       cv2.TM_CCOEFF_NORMED)[0, 0])
               for x, w in ((32, 75), (205, 80))] for a in anchors]
    try:
        return dict(passed=True, minimum=verify_fixed_fingers(anchors, current), scores=scores)
    except ValueError as exc:
        return dict(passed=False, reason=str(exc), scores=scores)


def comparison(first, current, registered=None):
    require(len(first) == 2, 'two_anchors_required')
    comparisons = [compare_views(anchor, current) for anchor in first]
    states = {item['state'] for item in comparisons}
    state = 'changed' if 'changed' in states else 'unknown' if 'unknown' in states else 'stable'
    # 등록 사진은 기존 정책의 JPEG 회색 디코더를 그대로 쓴다. RGB 변환 후 회색과 값이 다를 수 있다.
    originals = registered if registered is not None else [a['nearGray'] for a in first]
    return dict(fixed=fixed(originals, current['nearGray']),
                geometry=dict(state=state, anchors=comparisons))


def candidates(policy, f, v):
    """판단 시점에 있던 특징과 메뉴만 쓴다. 동작 후 정답·모터 명령은 생성하지 않는다."""
    menu = v.get('eligibleActions') or []
    decision = dict(close=dict(inMenu=CLOSE in menu), approach=dict(inMenu=SHOULDER in menu),
                    hold=dict(recorded=v['action'] == 'hold', reason=v['reason']))
    if not f or not f.get('distalDepth'):
        decision['unmeasured'] = True
        return decision
    edges = f.get('edgeOverlapDepth')
    decision['close'].update(centered=bool(centered(f)), overlap=bool(overlap(edges, f['height'])),
                             overlapSpreadPx=max(edges)-min(edges) if edges else None,
                             profile=optical_profile(f), readyShape=bool(policy._ready(f)))
    decision['close']['geometryMatch'] = all(decision['close'][k] for k in ('centered', 'readyShape'))
    route = getattr(policy, 'contract', {}).get('depthRoute')
    if route:
        samples = list(route['samples'])
        if 'settledDescent' in route:
            samples.append(route['settledDescent'])
        # 과거 한 번의 전후 관측 범위다. 현재 명령의 도달량이나 신뢰구간이 아니다.
        gains = [min(b['distalDepth'])-max(a['distalDepth']) for s in samples
                 for a in s['before'] for b in s['after']]
        cost = _estimate(policy, [], f)
        decision['approach'].update(cost, progressSamplesPx=[min(gains), max(gains)],
                                    headroomTo97Px=97-max(f['distalDepth']),
                                    reservesPx=list(map(float, reserves(f, policy.descent_limits))))
        if 'settledOnset' in route:
            # 이전 무진전 결과를 성공한 참조의 이동량으로 덮지 않는다.
            step = route['settledOnset']
            decision['approach']['priorOnsetGainPx'] = min(
                min(b['features']['distalDepth'])-max(a['features']['distalDepth'])
                for a in step['before'] for b in step['after'])
    else:
        decision['approach']['unsupported'] = True
    return decision


def _labels(labels, v, hashes, geometry, mask):
    scores = {}
    for view, frame in zip(('side', 'near'), key(v)):
        label = labels.get((view, frame))
        if label is not None:
            require(label['sha256'] == hashes[view], 'wrong_annotation_image')
            scores[view] = score(geometry, mask, label, view)
    return scores


def endpoint_comparison(labels, votes, last):
    """촬영 첫·끝의 별도 표기를 비교한다. 중간 프레임에 같은 정답을 전파하지 않는다."""
    differences = []
    same_polygon = False
    for view, pos, fields in (('side', 0, ('tip', 'box')), ('near', 1, ('left', 'right', 'inner', 'polygon'))):
        a, b = (labels.get((view, key(v)[pos])) for v in (votes[0], votes[-1]))
        if not a or not b or 'unknown' in (a['visibility'], b['visibility']):
            return None
        for field in fields:
            if a[field] is None or b[field] is None:
                return None
            if field == 'polygon':
                same_polygon = a[field] == b[field]
            else:
                differences.append(float(np.max(np.abs(np.subtract(a[field], b[field])))))
    # 다각형 꼭짓점 순서나 표기 몇 픽셀 차이만으로 변화를 확정하지 않는다.
    kind = 'different' if max(differences) > 4 else 'uncertain'
    if max(differences) == 0 and same_polygon:
        kind = 'same'
    return dict(labelRelation=kind, maxCoordinateDeltaPx=max(differences),
                geometry=last['geometry']['anchors'][0]['state'], fixedPassed=last['fixed']['passed'])


def analyze(policy, side, near, v, eligible):
    g, mask = measure(policy, side, near)
    view = dict(g, nearMask=mask, sideGray=np.asarray(side.convert('L')), nearGray=np.asarray(near.convert('L')))
    try:
        f = policy.observe(side, near)
        error = None
    except ValueError as exc:
        f, error = None, str(exc)
    verdict = candidates(policy, f, v)
    if hasattr(policy, 'onset_anchors'):
        verdict['registeredFingers'] = fixed(policy.onset_anchors, view['nearGray'])
    if f and eligible:
        # 원래 후보를 제한한 상태에서 정합 직전의 형상 판단만 재생한다.
        vote = policy.decide(f, eligible=list(v['eligibleActions']))
        verdict['beforeRegistration'] = dict(proposal=vote['action'], reason=vote['reason'])
    return g, mask, view, f, error, verdict


def replay(folder, journal, labels, seen, emit, before, after, reference=None, anchor_indices=(0, 1),
           *, compare_actions=False):
    """한 명령 이하의 탁상 구간. 처음 두 쌍은 같은 촬영 내 비교 점수에서 뺀다."""
    plan = read(folder/'plan.json')
    policy = load_policy(plan)
    require(isinstance(policy, TableGripPolicy), 'table_capture_required')
    raw = (folder/'decisions.jsonl').read_bytes()
    votes = [_decode_json(line) for line in raw.splitlines()]
    require(len(votes) >= 3 and all(finite(v['decidedAt']) for v in votes)
            and all(a['decidedAt'] < b['decidedAt'] for a, b in zip(votes, votes[1:])),
            'insufficient_or_unordered_pairs')
    require(votes[0]['previousPair'] is None, 'missing_first_pair')
    require(len(anchor_indices) == 2 and all(type(n) is int for n in anchor_indices)
            and 0 <= anchor_indices[0] < anchor_indices[1] < len(votes), 'invalid_anchor_indices')
    for a, b in zip(votes, votes[1:]):
        prev = b['previousPair']
        require(isinstance(prev, dict) and key(prev) == key(a)
                and all(prev[k] == a.get(k) for k in ('extClock', 'nearClock', 'action', 'features'))
                and all(a[k]['sourceEarliest'] < b[k]['sourceEarliest'] for k in ('nearClock', 'extClock')),
                'pair_discontinuity')
    if reference:
        require(reference['lastDecision'] < min(votes[0][k]['sourceEarliest'] for k in ('extClock', 'nearClock')),
                'reference_time_overlap')
    if hasattr(policy, 'onset_anchors'):
        samples = policy.contract['depthRoute']['calibration']['samples']
        require(reference and [a['nearSha256'] for a in reference['anchors']] ==
                [sample['source'] for sample in samples], 'registered_anchors_changed')
    bindings = {}
    for p in folder.glob('gripper*/capture-*/source-binding.json'):
        binding = read(p)
        frame = binding['record']['frame']['frameId']
        require(frame not in bindings, 'duplicate_binding')
        bindings[frame] = p.parent, binding
    evidence = None
    action = None
    log = folder/'actions.jsonl'
    if log.exists():
        actions = [_decode_json(l) for l in log.read_bytes().splitlines()]
        require(len(actions) == 1, 'single_action_required')
        action = actions[0]
        evidence = bind_action(action, journal, votes, plan['controllerBootId'])
    boundary = endpoints(before, after, plan['controllerBootId'], votes, action)
    if compare_actions:
        decisions.check_history(policy, journal, min(votes[0][k]['sourceEarliest'] for k in ('extClock', 'nearClock')))
        comparisons, outcomes, admission = [], [], []
        previous = None
        previous_view = None
    counts = Counter()
    first = []
    anchors = []
    last = None
    changes = Counter()
    for i, v in enumerate(votes):
        for name, frame in zip(('side', 'near'), key(v)):
            require((name, frame) not in seen, 'reused_frame')
            seen.add((name, frame))
        cid = evidence['commandId'] if evidence else None
        require(all(v.get(k) in (None, cid) for k in ('activeCommandId', 'closeCommandId', 'unsafeMotionCommandId')),
                'unknown_command_context')
        side, near, hashes = images(folder, plan, bindings, v)
        fresh = usable(v, v.get('candidateVerifiedOffAt'), v['decidedAt'], plan['maxAge'], plan['maxSkew'])
        stage = interval(v, evidence)
        pre = stage in ('before', 'no_dispatch', 'no_action_record')
        clear = not any(v.get(k) for k in ('activeCommandId', 'closeCommandId', 'unsafeMotionCommandId', 'fault'))
        eligible = bool(fresh and pre and clear and v.get('eligibleActions'))
        g, mask, view, f, error, verdict = analyze(policy, side, near, v, eligible)
        record = dict(index=i, frameId=v['frameId'], nearFrameId=v['nearFrameId'], sha256=hashes,
                      extClock=v['extClock'], nearClock=v['nearClock'], decidedAt=v['decidedAt'],
                      freshAtDecision=fresh, interval=stage, original=dict(action=v['action'], reason=v['reason'],
                      menu=v.get('eligibleActions'), detail=v.get('detail'), features=v.get('features')),
                      diagnostics=verdict,
                      geometry=g, features=f, observationError=error,
                      annotations=_labels(labels, v, hashes, g, mask), controlEligible=False)
        counts['pairs'] += 1
        counts[stage] += 1
        if f is None:
            counts['policyObservationMissing'] += 1
        if i < 2:
            first.append(view)
        else:
            record['within'] = comparison(first, view)
        if i in anchor_indices:
            anchors.append(dict(view, nearSha256=hashes['near']))
        if reference is not None:
            record['cross'] = comparison(reference['anchors'], view, getattr(policy, 'onset_anchors', None))
        if compare_actions and pre:
            state = record['cross']['geometry']['state'] if reference else None
            inputs = {k: verdict[k] for k in ('close', 'approach', 'beforeRegistration', 'registeredFingers',
                                               'unmeasured') if k in verdict}
            result = decisions.compare(policy, f, inputs, v.get('eligibleActions'), fresh=fresh,
                                       context_clear=clear, registration_state=state,
                                       within_state=record['within']['geometry']['state'] if i >= 2 else None)
            current = (v, f, result)
            adjacent = compare_views(previous_view, view)['state'] if previous_view is not None else None
            result['pair'] = decisions.consensus(previous, current, plan, adjacent_state=adjacent)
            previous, previous_view = current, view
            record['comparison'] = result
            comparisons.append(result)
            if evidence and key(v) in evidence['admissionPairs']:
                admission.append(dict(index=i, pair=result['pair'], depthPx=f['distalDepth'] if f else None,
                                      gapPx=f['gap'] if f else None))
        elif compare_actions and stage == 'after_off':
            record['postObservation'] = decisions.after_output(policy, f, v, evidence, plan)
            outcomes.append(record['postObservation'])
        for k in ('within', 'cross'):
            if k in record:
                counts[k+'_fixed_pass'] += int(record[k]['fixed']['passed'])
                counts[k+'_'+record[k]['geometry']['state']] += 1
                counts[k+'_'+stage+'_'+record[k]['geometry']['state']] += 1
        # 중간 결측·동작 도중·다른 촬영을 건너뛰어 반전으로 세지 않는다.
        now = {k: verdict['close'][k] for k in ('centered', 'overlap', 'readyShape')} if eligible and (
            'readyShape' in verdict['close']) else None
        if now and last:
            changes['adjacent'] += 1
            for k in now:
                changes[k] += int(now[k] != last[k])
        last = now
        emit(record, side, near, mask)
    summary = dict(counts=dict(counts), flips=dict(changes), execution=evidence, endpoints=boundary,
                   anchorIndices=anchor_indices, registeredReference=hasattr(policy, 'onset_anchors'),
                   annotatedEndpoints=endpoint_comparison(labels, votes, record['within']),
                   decisionsSha256=hashlib.sha256(raw).hexdigest())
    if compare_actions:
        sent = evidence['label'] if evidence and evidence['dispatched'] else None
        require(not sent or len(admission) == 2, 'admission_outside_pre_observations')
        summary['comparison'] = decisions.summarize(comparisons, outcomes, admission, sent)
    return dict(anchors=anchors, lastDecision=votes[-1]['decidedAt']), summary

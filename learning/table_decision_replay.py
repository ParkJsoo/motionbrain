"""저장된 사전 관측에서 세 후보를 대조한다. 실행기·학습 데이터와 연결하지 않는다."""
from collections import Counter

import numpy as np

from learning.action_journal import digest, validate_row
from learning.dual_view_policy import VisualControl, transition_output, usable
from learning.relative_response_policy import normalized, optical_profile
from learning.sequence_approach import JITTER
from learning.table_calibration import other_scale
from learning.table_depth import SHOULDER
from learning.table_grip import CLOSE, UNRESOLVED_PX, centered, overlap, stable, stationary_object
from learning.table_onset import room as onset_room
from learning.visual_servo import reserves


def _scenarios(route):
    """과거 한 동작의 두 관측씩을 한 묶음으로 유지한다. 무진전을 다른 자세와 평균내지 않는다."""
    for index, row in enumerate(route.get('samples', [])):
        yield f'prior_{index}', row['source'], row['before'], row['after']
    if 'settledDescent' in route:
        row = route['settledDescent']
        yield 'settledDescent', row['source'], row['before'], row['after']
    if 'settledOnset' in route:
        row = route['settledOnset']
        yield ('settledOnset', row['commandId'], [v['features'] for v in row['before']],
               [v['features'] for v in row['after']])


def check_history(policy, journal, first_time):
    """촬영 계획에 있던 참조만 사용한다. 현재와 이후의 동작을 사전 비교에 넣지 않는다."""
    contract = getattr(policy, 'contract', {})
    route = contract.get('depthRoute', {})
    sources = [(f'prior_{n}', row['source'], SHOULDER) for n, row in enumerate(route.get('samples', []))]
    if 'closedReference' in contract:
        sources.append(('close', contract['closeId'], CLOSE))
    if 'settledDescent' in route:
        sources.append(('settledDescent', route['settledDescent']['source'], SHOULDER))
    if 'settledOnset' in route:
        sources.append(('settledOnset', route['settledOnset']['commandId'], SHOULDER))
    if len({cid for _, cid, _ in sources}) != len(sources):
        raise ValueError('duplicate_response')
    previous_off, previous_step = -1, None
    for name, cid, label in sources:
        row = journal.get(cid)
        if not row or row['phase'] != 'known_terminal' or row['commandId'] != cid:
            raise ValueError('response_not_verified')
        request = validate_row(row)
        prior = name.startswith('prior_')
        evidence = transition_output(row['result'], label, request, None, previous_step if prior else None)
        if not previous_off < row['request']['createdMonotonic'] < evidence['off'] < first_time:
            raise ValueError('response_not_prior')
        previous_off, previous_step = evidence['off'], evidence
        if (name == 'close' and request['bootId'] != contract['priorBoot']
                or name == 'settledDescent' and request['bootId'] in (policy.boot, route['releaseBoot'])
                or name == 'settledOnset' and request['bootId'] != policy.boot):
            raise ValueError('response_boot_changed')
    if sources:
        # journal_snapshot의 삽입 순서를 유지한다. 미전송 등 그 뒤에 추가된 행은 소급 반영하지 않는다.
        history = list(journal.values())
        positions = {cid: i for i, cid in enumerate(journal)}
        last = max(positions[cid] for _, cid, _ in sources)
        if not any(digest(history[:n]) == contract['historySha256'] for n in range(len(history), last, -1)):
            raise ValueError('response_history_changed')
    if 'settledOnset' in route:
        step = route['settledOnset']
        action = journal[step['commandId']]['result']['action']
        if (any(p['decidedAt'] >= first_time for p in step['after'])
                or any(p['decidedAt'] > action['startHostBounds']['earliest'] for p in step['before'])
                or any(not usable(p, action['outputOffHostBounds']['latest'] + 1.2,
                                  p['decidedAt'], .69, .69) for p in step['after'])):
            raise ValueError('onset_response_time_changed')


def _shape(policy, f):
    # 기존 정책의 정규화 거리와 광학 창을 각각 표시한다. 거리만으로는 닫기 근거가 부족하다.
    q = normalized(f)
    distances = [float(np.linalg.norm((q-goal['point'])/[.65, .22, .10, .24]))
                 for goal in policy.goals if goal['profile'] == 'observed_deep']
    return dict(deepDistance=min(distances, default=None), profile=optical_profile(f),
                gapPx=f['gap'], widthPx=f['objectWidth'], heightPx=f['objectHeight'],
                marginsPx=[f['leftMargin'], f['rightMargin']], nxPx=f['nx'],
                contourDistancesPx=f['contourDistances'])


def _close(policy, f, facts):
    failures = []
    edges = f.get('edgeOverlapDepth')
    scales = {'current': _shape(policy, f)}
    if 'rawNear' in f:
        scales['opposite'] = _shape(policy, other_scale(policy, f))
        scales['raw'] = _shape(policy, dict(f, **f['rawNear']))
    if not f['bothVisible']:
        failures.append('not_both_visible')
    if not centered(f) or not centered(f.get('rawNear', f)):
        failures.append('off_center')
    if not edges:
        failures.append('overlap_unmeasured')
    elif not overlap(edges, f['height']):
        failures.append('overlap_failed')
    if any(v['profile'] is None for k, v in scales.items() if k != 'raw'):
        failures.append('outside_profile')
    if not facts['readyShape']:
        failures.append('shape_not_ready')
    result = dict(measured=bool(edges), scales=scales, blockers=failures,
                  contourImbalancePx=abs(f['contourDistances'][0]-f['contourDistances'][1]),
                  overlapSpreadPx=facts['overlapSpreadPx'], overlap=facts['overlap'] if edges else None,
                  centered=facts['centered'], geometryMatch=not failures,
                  physicalResult='unknown')
    # 유일한 이전 닫기 예시에서 간격 변화만 옮겨 본다. 접촉이나 물체 이동은 예측하지 않는다.
    contract = getattr(policy, 'contract', {})
    if 'closedReference' in contract:
        start, end = contract['openReference'], contract['closedReference']
        change = end['gap']-start['gap']
        result['priorClose'] = dict(gapChangePx=change, hypotheticalGapPx=f['gap']+change,
                                    referenceContoursPx=end['contourDistances'],
                                    referenceDepthPx=start['distalDepth'],
                                    referenceBothNear=max(end['contourDistances']) <= UNRESOLVED_PX)
    return result


def _step(f, limits, before, after):
    """같은 동작의 전후 영상 조합에서 나온 깊이 변화와 수평·중심 여유를 분리한다."""
    low = min(min(y['distalDepth'])-max(x['distalDepth']) for x in before for y in after)
    high = max(max(y['distalDepth'])-min(x['distalDepth']) for x in before for y in after)
    floor, ceiling = min(f['distalDepth'])+low, max(f['distalDepth'])+high
    slope, drift, loss = limits
    side = f['width']/2-JITTER-f['sx']-slope*max(0, high)
    center = 4.25-abs(f.get('rawNear', f)['nx'])-drift
    jaw = min(f['leftMargin'], f['rightMargin'])-12-loss
    vertical = 82-f['sy']-high
    clear = (side > 0 and min(center, jaw, vertical, 97-ceiling) >= 0 and ceiling+4 < f['height'])
    return dict(gainPx=[low, high], depthPx=[floor, ceiling], reachesDeepBand=70 <= floor <= ceiling <= 97,
                residualTo70Px=max(0, 70-floor), depthRoomPx=97-ceiling, verticalRoomPx=vertical,
                sideRoomPx=side, centerRoomPx=center, jawRoomPx=jaw, fits=bool(clear))


def _approach(policy, f, facts):
    route = getattr(policy, 'contract', {}).get('depthRoute')
    if not route:
        return dict(blockers=['no_depth_route'], scenarios={}, physicalResult='unknown')
    cases = {name: _step(f, policy.descent_limits, a, b) for name, _, a, b in _scenarios(route)}
    failures = []
    if not facts['depthRemainingPx']:
        failures.append('depth_already_reached')
    if not f['bothVisible'] or not centered(f) or not centered(f.get('rawNear', f)):
        failures.append('alignment_unverified')
    if min(reserves(f, policy.descent_limits)) < 0 or facts['sideRoomPx'] <= 0 or not policy._room(f):
        failures.append('insufficient_room')
    if 'settledOnset' in route and not onset_room(policy, f):
        failures.append('onset_room_failed')
    if not cases or not all(s['fits'] for s in cases.values()):
        failures.append('step_room_unverified')
    return dict(blockers=failures, remainingPx=facts['depthRemainingPx'],
                remainingSideRoomPx=facts['sideRoomPx'], scenarios=cases,
                possibleNoProgress=any(x['gainPx'][0] <= JITTER for x in cases.values()),
                physicalResult='unknown')


def compare(policy, f, diagnostics, menu, *, fresh, context_clear, registration_state=None,
            within_state=None):
    """한 쌍의 특징과 당시 메뉴만 사용한다. 사후 결과·표기·원래 표결은 입력으로 받지 않는다."""
    base = []
    if not fresh:
        base.append('observation_not_fresh')
    if not context_clear:
        base.append('command_context')
    if within_state not in (None, 'stable'):
        base.append('scene_change_or_occlusion')
    if not f or diagnostics.get('unmeasured'):
        base.append('observation_missing')
        close = dict(blockers=['unmeasured'], measured=False, physicalResult='unknown')
        approach = dict(blockers=['unmeasured'], scenarios={}, physicalResult='unknown')
    else:
        close = _close(policy, f, diagnostics['close'])
        approach = _approach(policy, f, diagnostics['approach'])
    registration = diagnostics.get('registeredFingers')
    if hasattr(policy, 'onset_anchors') and (registration is None or registration_state != 'stable'):
        base.append('registration_geometry_unverified')
    proposal = diagnostics.get('beforeRegistration', {}).get('proposal')
    for label, candidate in ((CLOSE, close), (SHOULDER, approach)):
        candidate['inMenu'] = label in (menu or [])
        blocks = base + candidate['blockers']
        if not candidate['inMenu']:
            blocks.append('not_in_menu' if menu else 'menu_unavailable')
        if proposal != label:
            blocks.append('not_proposed')
        candidate['ifRegistered'] = not blocks
        if registration is not None and not registration['passed'] and proposal == label:
            blocks.append('fixed_registration_failed')
        candidate.update(blockers=blocks, supported=not blocks)
    return dict(close=close, approach=approach, fresh=fresh,
                hold=dict(proposedOutput=False, progressFromCommandPx=0,
                          requiredByFrame=not (close['supported'] or approach['supported'])),
                otherProposal=proposal if proposal not in (None, 'hold', CLOSE, SHOULDER) else None,
                controlEligible=False)


def consensus(previous, current, plan, *, adjacent_state):
    """두 시점 모두 지지한 후보만 남긴다. 보류 시에도 그 원인과 정합 가정을 분리한다."""
    v, f, result = current
    reason = 'first_observation'
    if previous:
        old, start, prior = previous
        reason = 'pair_discontinuity'
        if (start and f and VisualControl._independent(old, v)
                and old.get('eligibleActions') == v.get('eligibleActions')
                and all(usable(q, v.get('candidateVerifiedOffAt'), v['decidedAt'], plan['maxAge'],
                               plan['maxSkew']) for q in (old, v))):
            reason = None if adjacent_state == 'stable' else 'adjacent_scene_unverified'

    def choose(field):
        if reason:
            return 'hold'
        for key, mode in (('close', 'table_close_trial'), ('approach', 'shoulder_reentry')):
            if (prior[key][field] and result[key][field] and stable(start, f, mode)
                    and stationary_object(start, f)):
                return key
        return 'hold'

    comparable = not reason
    choice = choose('supported')
    assumed = choose('ifRegistered')
    if choice == 'hold' and not reason:
        if assumed != 'hold':
            reason = 'fixed_registration_failed'
        elif result['otherProposal']:
            reason = 'outside_three_candidates'
        elif any(result[k]['supported'] for k in ('close', 'approach')):
            reason = 'no_stable_agreement'
        else:
            reason = 'no_supported_action'
    both = None
    if comparable and all(item['close'].get('overlap') is not None for item in (prior, result)):
        both = prior['close']['overlap'] and result['close']['overlap']
    return dict(choice=choice, ifRegistered=assumed, reason=reason, adjacentState=adjacent_state,
                comparable=comparable, bothOverlap=both)


def after_output(policy, f, v, evidence, plan):
    """사후 판독은 출력 구간과 분리한다. 관성 대기 시간이 지나도 기계 정지는 미확인이다."""
    elapsed = min(v[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) - evidence['offLatest']
    valid = usable(v, evidence['offLatest'], v['decidedAt'], plan['maxAge'], plan['maxSkew'])
    result = dict(secondsAfterOff=elapsed, delayMet=elapsed > (1.2 if evidence['label'] == SHOULDER else .6),
                  freshAfterOff=valid, measured=valid and f is not None)
    if valid and f:
        result.update(depthPx=f['distalDepth'], gapPx=f['gap'])
        if evidence['label'] == CLOSE:
            distances = f['contourDistances']
            both = bool(f['bothVisible'] and max(distances) <= UNRESOLVED_PX)
            result.update(contoursPx=distances, bothNear=both,
                          oneNear=bool(f['bothVisible'] and min(distances) <= UNRESOLVED_PX and not both),
                          heldShape=bool(both and policy._held(f)))
    return result


def _response(comparisons, outcomes, admitted, label):
    """전송 직전의 사전 비교를 고정하고 시간 조건을 만족한 후속 관측 범위만 대조한다."""
    if not admitted or label not in (CLOSE, SHOULDER):
        return None
    start = admitted[-1]
    samples = [o for o in outcomes if o['delayMet'] and o['measured']]
    result = dict(label=label, delayedSamples=len(samples), physicalSuccess='unknown')
    if not samples or start['depthPx'] is None:
        return result
    if label == CLOSE:
        result['gapChangePx'] = [op(o['gapPx']-start['gapPx'] for o in samples) for op in (min, max)]
    else:
        result['depthChangePx'] = [min(min(o['depthPx']) for o in samples)-max(start['depthPx']),
                                   max(max(o['depthPx']) for o in samples)-min(start['depthPx'])]
        cases = comparisons[start['index']]['approach']['scenarios'].values()
        if cases:
            result['priorGainBoundsPx'] = [min(c['gainPx'][0] for c in cases), max(c['gainPx'][1] for c in cases)]
    return result


def summarize(comparisons, outcomes, admitted, dispatched_label=None):
    # JSON으로 저장한 뒤에도 미선택 0건과 사후 표본 부족을 각각의 분모와 함께 읽을 수 있게 한다.
    counts = Counter(pre=0, fresh=0, comparable=0, afterOff=0, freshAfterOff=0, delayMet=0,
                     delayed_measured=0, delayed_oneNear=0, delayed_bothNear=0, delayed_heldShape=0)
    for field in ('choice', 'ifRegistered'):
        for name in ('close', 'approach', 'hold'):
            counts[field+'_'+name] = 0
    for item in comparisons:
        counts['pre'] += 1
        counts['fresh'] += int(item['fresh'])
        counts['comparable'] += int(item['pair']['comparable'])
        counts['adjacentOverlapMeasured'] += int(item['pair']['bothOverlap'] is not None)
        counts['bothOverlap'] += int(item['pair']['bothOverlap'] is True)
        for field in ('choice', 'ifRegistered'):
            counts[field+'_'+item['pair'][field]] += 1
        for k in ('close', 'approach'):
            counts[k+'Supported'] += int(item[k]['supported'])
            counts[k+'IfRegistered'] += int(item[k]['ifRegistered'])
        counts['otherProposal'] += int(item['otherProposal'] is not None)
        close = item['close']
        counts['missing'] += int('unmeasured' in close['blockers'])
        counts['overlapUnmeasured'] += int(close.get('overlap') is None)
        counts['overlap'] += int(close.get('overlap') is True)
        counts['outsideProfile'] += int('outside_profile' in close['blockers'])
    for outcome in outcomes:
        counts['afterOff'] += 1
        counts['freshAfterOff'] += int(outcome['freshAfterOff'])
        if outcome['delayMet']:
            counts['delayMet'] += 1
            for k in ('measured', 'oneNear', 'bothNear', 'heldShape'):
                counts['delayed_'+k] += int(outcome.get(k, False))
    return dict(counts=dict(counts), admission=admitted,
                observedResponse=_response(comparisons, outcomes, admitted, dispatched_label), firstVerdict=next((
        i['pair'] for i in comparisons if i['pair']['comparable']
    ), None), controlEligible=False, trainingEligible=False)

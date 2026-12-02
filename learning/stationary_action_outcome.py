"""정지한 양안 영상에서 관측한 겹침 변화로 같은 고정 손목·팔꿈치 접근 명령의 결과를 추정한다."""
from math import isfinite
from statistics import mean, median

from learning import stationary_pick_policy as pick

SCHEMA = 'motionbrain.stationary_action_outcome.v1'
APPROACH = ('wrist/down', 'wrist/up', 'elbow/up')
# 같은 고정 구도에서의 국소 비교 허용 차이. 영상 픽셀과 정규화된 좌표 단위를 구분한다.
TOLERANCES = (.35, .25, .12, .18, 20., 1., 1.)
DEADBAND = .05


def approach_command(action):
    joint, direction = action.split('/')
    return dict(joint=joint, direction=direction, percent=47 if joint=='wrist' else 37,
                durationMs=800 if joint=='wrist' else 550)


def _command_key(command):
    if not isinstance(command, dict):
        return None
    for action in APPROACH:
        candidate = approach_command(action)
        if (all(command.get(k) == v for k, v in candidate.items())
                and type(command.get('percent')) is int and type(command.get('durationMs')) is int):
            return action
    return None


def _finite(x):
    return type(x) in (float, int) and isfinite(x)


def _two(values):
    return isinstance(values, (tuple, list)) and len(values) == 2 and all(map(_finite, values))


def _eligibility(row):
    near = row.get('nearObject')
    if row.get('registeredBackground') is False or not isinstance(near,dict) or near.get('visibleComponents') != 'single_visible_component':
        return None
    gates = [row.get('upright'), row.get('atTableHeight'), near.get('centerBetweenJaws')]
    margins = row.get('nearHorizontalMarginsPx')
    if not all(type(v) is bool for v in gates) or not _two(margins):
        return None
    return all(gates) and min(margins) >= 0


def _quality(row):
    """측면 깊이·근접 양턱 세로 겹침을 기존 문턱에서 각각 1로 포화한다."""
    box = row.get('sideObjectBox')
    side, near = row.get('sideSignedOverlapPx'), row.get('nearSignedVerticalOverlapPx')
    if (_eligibility(row) is not True or not isinstance(box,(tuple,list)) or len(box)!=4
            or not all(map(_finite,box)) or box[2]<=0 or box[3]<=0 or not _finite(side) or not _two(near)):
        return None
    return [max(-1.,min(1.,side/(.20*box[3]))), max(-1.,min(1.,min(near)/3.))]


def _state(row):
    qualities = _quality(row)
    g = row.get('geometry')
    if qualities is None or not isinstance(g, dict) or not all(_finite(g.get(k)) for k in ('sx','sy','nx','ny','gap')):
        return None
    gap = g['gap']
    if gap <= 0:
        return None
    width, height = row['sideObjectBox'][2:]
    return [g['sx']/width, g['sy']/height, g['nx']/gap, g['ny']/gap, gap, *qualities]


def _vectors(rows, measure):
    if not isinstance(rows, (list, tuple)) or len(rows) != 2 or not all(isinstance(r, dict) for r in rows):
        return None
    raw = [measure(r) for r in rows]
    return raw if all(v is not None for v in raw) else None


def _partial_range(before, after):
    # 측정 실패한 채널은 전 범위 [-1,1]. 부분 관측으로 신뢰할 수 있는 개선 상한/하한만 구한다.
    def endpoint(row):
        eligible = _eligibility(row)
        if eligible is None:
            return (-1.,1.)
        if not eligible:
            return (-1.,-1.)
        side, near = row.get('sideSignedOverlapPx'), row.get('nearSignedVerticalOverlapPx')
        quality = []
        box = row.get('sideObjectBox')
        if isinstance(box,(tuple,list)) and len(box)==4 and _finite(box[3]) and box[3]>0 and _finite(side):
            quality.append(max(-1.,min(1.,side/(.20*box[3]))))
        if _two(near):
            quality.append(max(-1.,min(1.,min(near)/3.)))
        return ((sum(quality)-(2-len(quality)))/2,(sum(quality)+(2-len(quality)))/2)
    a = [endpoint(r) for r in before]
    b = [endpoint(r) for r in after]
    return [min(x[0] for x in b)-max(x[1] for x in a), max(x[1] for x in b)-min(x[0] for x in a)]


def _image_deltas(before,after):
    """한쪽 카메라만 유효해도 그 카메라의 원 관측 픽셀 변화를 독립적으로 보존한다."""
    result = {}
    for key in ('sideSignedOverlapPx','nearSignedVerticalOverlapPx'):
        def value(row):
            x = row.get(key)
            return min(x) if key=='nearSignedVerticalOverlapPx' and _two(x) else x
        a, b = [[value(r) for r in rows] for rows in (before,after)]
        result[key] = [min(b)-max(a),max(b)-min(a)] if all(_finite(v) for v in (*a,*b)) else None
    return result


def _label(before, after):
    before_quality = _vectors(before, _quality)
    # 가시 표적이 탁상 직립/열린 턱 사이를 벗어나면 목표 효용은 최저값이다.
    # 이 -1은 측정 깊이가 아니다. 관측 소실(None)은 별도 결측으로 남긴다.
    after_quality = _vectors(after, lambda r: [-1.,-1.] if _eligibility(r) is False else _quality(r))
    if before_quality is None or after_quality is None:
        return None
    changes = [[b[i]-a[i] for i in (0,1)] for a in before_quality for b in after_quality]
    return dict(visibleDomainLoss=any(_eligibility(r) is False for r in after),
                channels=[median(v[i] for v in changes) for i in (0,1)],
                bounds=[min(map(mean, changes)), max(map(mean, changes))])


def _compact(record):
    action = _command_key(record.get('command'))
    before, after = record.get('beforeRows'), record.get('afterRows')
    if not action:
        return None, 'unsupported_command_profile'
    if not pick._pair(before) or not pick._pair(after):
        return None, 'invalid_stationary_pairs'
    first, last = before[-1], after[0]
    if (first['controllerBootId'] != last['controllerBootId'] or first['controllerCursor'] >= last['controllerCursor']
            or first['decidedAt'] >= last['decidedAt']
            or first['frameIds'][0].rpartition(':')[0] == last['frameIds'][0].rpartition(':')[0]
            or first['frameIds'][1].rpartition(':')[0] != last['frameIds'][1].rpartition(':')[0]
            or int(first['frameIds'][1].rpartition(':')[2]) >= int(last['frameIds'][1].rpartition(':')[2])):
        return None, 'transition_order_or_boot'
    motor = 2 if action.startswith('wrist/') else 3
    pwm = {'wrist/down':-119,'wrist/up':119,'elbow/up':-94}[action]
    span, tail = record.get('outputRange'), record.get('quietTail')
    if (record.get('activeMotor') != motor or record.get('requestedPwm') != pwm
            or not isinstance(span,(tuple,list)) or len(span)!=2 or not all(type(i) is int for i in span)
            or type(tail) is not int or tail<0 or span[0]!=first['controllerCursor']+1
            or span[1]<=span[0] or span[1]+tail!=last['controllerCursor']):
        return None, 'unbound_actual_output_profile'
    states = _vectors(before, _state)
    label = _label(before, after)
    if states is None or not all(_finite(r.get('nearGapPx')) and pick._start(r) for r in before):
        return None, 'outside_measured_open_start'
    return dict(id=record['id'], episode=record['episode'], action=action, states=states,
                partialRange=_partial_range(before,after),imageDeltaPx=_image_deltas(before,after),
                **(label or dict(channels=None,bounds=None,visibleDomainLoss=None))), None


def _training_examples(transitions):
    """검증된 실제 단일 출력당 한 표본. 동일 에피소드·프레임의 그룹 분할을 검사한다."""
    examples, excluded, seen, owners = [], {}, set(), {}
    output_intervals = []
    for record in transitions:
        if (not isinstance(record, dict) or not all(isinstance(record.get(k), str) and record[k] for k in ('id','episode'))
                or record['id'] in seen):
            raise ValueError('invalid_or_duplicate_transition_identity')
        seen.add(record['id'])
        example, reason = _compact(record)
        if reason:
            excluded[record['id']] = reason
            continue
        for row in [*record['beforeRows'], *record['afterRows']]:
            for frame in row['frameIds']:
                if owners.setdefault(frame, record['episode']) != record['episode']:
                    raise ValueError('frame_shared_across_episodes')
        # 동작 이후 정지 출력까지 포함한 관측 구간은 같은 부트에서 다른 동작에 재사용할 수 없다.
        output_intervals.append((record['beforeRows'][0]['controllerBootId'],
                                 record['outputRange'][0], record['afterRows'][0]['controllerCursor']))
        examples.append(example)
    output_intervals.sort()
    for previous, current in zip(output_intervals, output_intervals[1:]):
        if current[0] == previous[0] and current[1] <= previous[2]:
            raise ValueError('overlapping_controller_output_ranges')
    return dict(schema=SCHEMA, examples=examples, excluded=excluded)


def _distance(first, second):
    return max(abs(a-b)/t for a,b,t in zip(first,second,TOLERANCES,strict=True))


def _estimate(model, states, action):
    """에피소드 안에서 거리 가중 평균을 낸 뒤 에피소드 평균을 동등하게 반영한다."""
    neighbors = {}
    censored = []
    for e in model['examples']:
        if states is None or e['action'] != action:
            continue
        distance = max(_distance(a,b) for a in states for b in e['states'])
        if e['channels'] is None:
            if distance<=1.:
                censored.append(e['id'])
            continue
        if distance <= 1.:
            neighbors.setdefault(e['episode'],[]).append((1./(1.+distance**2),e))
    support = sorted(neighbors)
    result = dict(action=action, command=approach_command(action), status='unsupported', supportEpisodes=support,
                  prediction=None, observedRange=None, decision='abstain')
    result['censoredNeighbors'] = sorted(censored)
    result['censoredProgressBounds'] = {e['id']:e['partialRange'] for e in model['examples'] if e['id'] in censored}
    all_measured = [e for e in model['examples'] if e['action']==action and e['channels'] is not None]
    groups = sorted({e['episode'] for e in all_measured})
    result['commandOnly'] = (mean(mean(mean(e['channels']) for e in all_measured if e['episode']==g) for g in groups)
                             if groups else None)
    result['commandOnlyEpisodes'] = groups
    if not support:
        return result
    # 한 에피소드의 반복 횟수는 다른 에피소드에 대한 가중치를 높이지 않는다.
    # 같은 구간에서 나온 상반된 결과는 동률 순서와 무관하게 전체 범위에 포함한다.
    estimates = []
    for group in support:
        local = neighbors[group]
        mass = sum(w for w,_ in local)
        estimates.append([sum(w*e['channels'][i] for w,e in local)/mass for i in (0,1)])
    channels = [mean(g[i] for g in estimates) for i in (0,1)]
    local_examples = [e for g in support for _,e in neighbors[g]]
    lo = min(e['bounds'][0] for e in local_examples)
    hi = max(e['bounds'][1] for e in local_examples)
    result.update(status='supported', prediction=mean(channels), observedRange=[lo,hi],channels=channels,
                  supportIds=sorted(e['id'] for e in local_examples))
    if censored or len(support)<2:
        result['status'] = 'locally_censored' if censored else 'descriptive_single_group'
        return result
    if lo > DEADBAND:
        result['decision']='progress'
    elif hi < -DEADBAND:
        result['decision']='regression'
    return result


def assess_action(model, before_rows, command):
    action = _command_key(command)
    states = _vectors(before_rows, _state) if pick._pair(before_rows) else None
    if not isinstance(model,dict) or model.get('schema') != SCHEMA or not isinstance(model.get('examples'),list) or not action:
        return dict(action=action,command=command,status='unsupported',supportEpisodes=[],commandOnly=None,
                    prediction=None,observedRange=None,decision='abstain',supportedForAutonomous=False)
    result = _estimate(model, states, action)
    result['supportedForAutonomous'] = (
        result['decision']=='progress' and model.get('enabled',{}).get(action) is True
        and all(pick._evidence(r) and pick._start(r) and isinstance(r.get('fixedApproachCandidates'),(list,tuple))
                and action in r['fixedApproachCandidates'] for r in before_rows))
    return result


def _pick(model, rows, history, candidates):
    def answer(action,reason,assessments=()):
        return dict(action=action, reason=reason, assessments=list(assessments))

    prior_close = any(h['action'] == pick.CLOSE for h in history)
    legacy = pick._choose(rows,history,candidates)
    # 닫기 및 들기의 영상 조건·검증된 명령 이력·단발 한도는 기존 검증기를 그대로 쓴다.
    if prior_close or legacy['action'] == pick.CLOSE:
        return answer(**legacy)
    if (len(history) >= 4 or not all(pick._evidence(r) and pick._start(r) for r in rows)
            or any(r.get('effectiveAction') != r.get('fixedPolicyAction') for r in rows)
            or rows[0].get('fixedPolicyAction') != rows[1].get('fixedPolicyAction')):
        return answer('hold','outside_stationary_open_approach')
    requested = rows[0].get('fixedPolicyAction')
    approach_vote = (requested in ('wrist/down','wrist/up','elbow/up','elbow/down','shoulder/down')
                     and all(r.get('fixedPolicyReason') == 'predicted_close_coordinate_gain' for r in rows))
    coordinate_hold = (requested == 'hold' and all(
        r.get('fixedPolicyReason') == 'no_predicted_close_coordinate_gain' for r in rows))
    if not (approach_vote or coordinate_hold):
        return answer('hold','unavailable_or_unsupported_approach')
    scores = [assess_action(model,rows,approach_command(a)) for a in APPROACH if a in candidates]
    choices = []
    for score in scores:
        if not score['supportedForAutonomous']:
            continue
        if history and history[-1]['action'] == score['action']:
            latest = _label(history[-1]['beforeRows'], rows)
            if latest is None or latest['bounds'][0] <= DEADBAND:
                continue
        choices.append(score)
    if not choices:
        return answer('hold','no_supported_two_view_progress',scores)
    selected = max(choices, key=lambda s:(s['observedRange'][0],s['prediction'],s['action']==requested))
    return answer(selected['action'],'measured_stationary_overlap_gain',scores)


def propose_outcome_pick(model, rows, history=(), *, enabled=False, start_candidates=pick.DEFAULT_START):
    """공통 영수증과 같은 모형으로 전체 이력을 재검증한다. 접근 출력은 선택 후보만 반환한다."""
    if (enabled is not True or not isinstance(model,dict) or model.get('schema') != SCHEMA
            or not isinstance(model.get('examples'),list) or not pick._pair(rows)
            or not isinstance(history,(tuple,list)) or len(history)>10 or not all(isinstance(h,dict) for h in history)
            or not isinstance(start_candidates,(tuple,list,set,frozenset)) or not start_candidates
            or not all(isinstance(a,str) and a in pick.DEFAULT_START for a in start_candidates)):
        return dict(action='hold',reason='invalid_or_disabled_outcome_episode',assessments=[])
    for i, event in enumerate(history):
        before = event.get('beforeRows')
        after = history[i+1].get('beforeRows') if i+1 < len(history) else rows
        if (not pick._receipt(event,before,after) or _pick(model,before,history[:i],start_candidates)['action'] != event['action']):
            return dict(action='hold',reason='unverified_outcome_policy_history',assessments=[])
        if event['action'] in APPROACH and _command_key(event['report']['trials'][0]['pulse']) != event['action']:
            return dict(action='hold',reason='untrained_approach_pulse_profile',assessments=[])
    return _pick(model,rows,history,start_candidates)


def _old_sy(record, action):
    before, after = record['beforeRows'], record['afterRows']
    direction = 1 if action=='wrist/down' else -1
    if not all(isinstance(r.get('geometry'),dict) and _finite(r['geometry'].get('sy')) for r in (*before,*after)):
        return None
    return min(direction*r['geometry']['sy'] for r in after)-max(direction*r['geometry']['sy'] for r in before) >= 4.


def _evaluate(model, records):
    examples = model['examples']
    by_id = {r['id']:r for r in records}
    rows = []
    for e in examples:
        train = [t for t in examples if t['episode'] != e['episode'] and t['action'] == e['action']]
        assessment = _estimate({'examples':train}, e['states'], e['action'])
        command = assessment['commandOnly']
        actual = mean(e['channels']) if e['channels'] is not None else None
        bounds = e['bounds'] if actual is not None else e['partialRange']
        progress = True if bounds[0]>DEADBAND else False if bounds[1]<=DEADBAND else None
        record = by_id[e['id']]
        rows.append(dict(id=e['id'],episode=e['episode'],action=e['action'],actual=actual,actualRange=bounds,
                         actualProgress=progress,imageDeltaPx=e['imageDeltaPx'],assessment=assessment,commandOnly=command,
                         oldRecommended=(all(r['fixedPolicyAction']==e['action'] for r in record['beforeRows'])
                                         if all(isinstance(r.get('fixedPolicyAction'),str) for r in record['beforeRows']) else None),
                         visibleDomainLoss=e['visibleDomainLoss'],
                         oldSyProgressAfterAction=_old_sy(record,e['action'])))
    summary = {}
    for action in APPROACH:
        all_rows = [r for r in rows if r['action']==action]
        scored = [r for r in all_rows if r['actual'] is not None]
        supported = [r for r in scored if r['assessment']['status']=='supported' and r['commandOnly'] is not None]
        descriptive = [r for r in all_rows if r['assessment']['prediction'] is not None]
        groups = sorted({r['episode'] for r in supported})
        positive = [r for r in all_rows if r['assessment']['decision']=='progress']
        positive_groups = {r['episode'] for r in positive}
        false_positive = sum(r['actualProgress'] is False for r in positive)
        inconclusive = sum(r['actualProgress'] is None for r in positive)
        errors = {}
        for name in ('stateAndCommand','commandOnly'):
            def error(r):
                estimate = r['assessment']['prediction'] if name=='stateAndCommand' else r['commandOnly']
                return abs(estimate-r['actual'])
            errors[name] = mean(mean(error(r) for r in supported if r['episode']==g) for g in groups) if groups else None
        good = (len(positive_groups)>=2 and false_positive==inconclusive==0 and bool(groups) and errors['stateAndCommand'] < errors['commandOnly'])
        def agreements(key):
            available = [r for r in all_rows if r[key] is not None and r['actualProgress'] is not None]
            return dict(n=len(available),agree=sum(r[key]==r['actualProgress'] for r in available),
                        falseProgress=sum(r[key] and not r['actualProgress'] for r in available))
        censored = [e['id'] for e in examples if e['action']==action and e['channels'] is None]
        partial = {e['id']:e['partialRange'] for e in examples if e['action']==action and e['channels'] is None}
        baseline = [r for r in scored if r['commandOnly'] is not None]
        baseline_groups = sorted({r['episode'] for r in baseline})
        baseline_mae = (mean(mean(abs(r['commandOnly']-r['actual']) for r in baseline if r['episode']==g)
                             for g in baseline_groups) if baseline_groups else None)
        summary[action] = dict(n=len(all_rows),scored=len(scored),censoredIds=censored,
                               partialImageDeltaPx={e['id']:e['imageDeltaPx'] for e in examples
                                                    if e['action']==action and e['channels'] is None},
                               heldoutDescriptiveN=len(descriptive),heldoutCommandOnlyN=sum(r['commandOnly'] is not None for r in all_rows),
                               heldoutCommandOnlyFalseProgress=sum(r['actualProgress'] is False and r['commandOnly'] is not None
                                                                   and r['commandOnly']>DEADBAND for r in all_rows),
                               heldoutCommandOnlyMAE=baseline_mae,
                               censoredProgressBounds=partial, supported=len(supported), testedEpisodes=groups,
                               positiveCalls=len(positive), positiveEpisodes=sorted(positive_groups),
                               falseProgress=false_positive, unknownProgress=inconclusive, matchedGroupMAE=errors,
                               oldRecommendation=agreements('oldRecommended'),
                               oldSyAfterAction=agreements('oldSyProgressAfterAction'),enableForNewTrial=good)
    return dict(rows=rows,byAction=summary,excluded=model['excluded'])


def evaluate_grouped(transitions):
    """매 측정이 속한 에피소드 전체를 제외한다. 명령 기준선의 MAE는 동일 표본에서 구한다."""
    records = list(transitions)
    return _evaluate(_training_examples(records), records)


def fit_outcome_model(transitions):
    """원본 실측을 적합하고 그룹 외 평가가 지지하는 접근 명령만 신규 시험 선택에 사용한다."""
    records = list(transitions)
    model = _training_examples(records)
    validation = _evaluate(model, records)
    model['validation'] = validation['byAction']
    model['enabled'] = {a:s['enableForNewTrial'] for a,s in validation['byAction'].items()}
    return model

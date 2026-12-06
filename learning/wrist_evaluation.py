"""손목 내림 자료의 연결 단위 분리, 사전 예측 고정 및 같은 표본 비교.

검증한 관측 묶음과 수집기 원본을 입력으로 받는다. 한 호스트의 단조 시계를 쓴다.
freeze와 seal의 반환값은 persist로 보관한다. 해시는 서명이나 시각 인증이 아니다.
"""
import math
from statistics import mean

from learning.artifacts import read_json_artifact
from learning.supervised_collection import number, plan_digest
from learning.wrist_observation import (
    BANDS, CELLS, DURATIONS, GROUPS, SLOTS, VERSION, check_plan, check_reference,
    coordinates, require, verify_output,
)

METHODS = ('noChange', 'commandMean', 'heightAndCommand')
TRAIN = GROUPS[1:4]
TEST = GROUPS[-2:]
TRAIN_END = next(i for i, (g, _) in enumerate(SLOTS) if g == 'V')
TEST_START = next(i for i, (g, _) in enumerate(SLOTS) if g == TEST[0])


def _index(reference, records, slots):
    """분할·원본 재사용은 전체 비교를 무효화한다. 실패한 시도도 중복 검사에 포함한다."""
    check_reference(reference)
    require([(r['group'], r['cell']) for r in records] == list(slots), 'missing_duplicate_or_reordered_slot')
    used, owners, connections = set(), {}, {}
    last_time, last_cursor, last_near = -1, {}, {}
    for r in records:
        group = r['group']
        if 'plan' in r:
            check_plan(group, r['cell'], r['plan'], reference)
        for side in ('before', 'after'):
            if side not in r:
                continue
            w = r[side]
            proof = w['proof']
            require('plan' in r and proof['boot'] == r['plan']['controllerBootId']
                    and w['referenceSha256'] == plan_digest(reference), 'changed_capture')
            connection = (proof['boot'], proof['cameraBoot'], r['episode'])
            require(connections.setdefault(group, connection) == connection, 'connection_changed')
            for i, key in enumerate(connection):
                require(isinstance(key, str) and key.strip() and owners.setdefault((i, key), group) == group,
                        'shared_connection_or_episode')
            start, end = proof['before'], proof['after']
            require(number(start['t']) and number(end['t']) and last_time < start['t'] < end['t']
                    and type(start['cursor']) is type(end['cursor']) is int
                    and start['cursor'] >= last_cursor.get(group, 0), 'overlapping_windows')
            last_time, last_cursor[group] = end['t'], end['cursor']
            for frame in w['rows']:
                camera, n = frame['frameIds'][1].rsplit(':', 1)
                require(camera == proof['cameraBoot'] and n.isdecimal()
                        and int(n) > last_near.get(camera, -1), 'near_frame_regression')
                last_near[camera] = int(n)
                for key in ('frameIds', 'hashes'):
                    for value in frame[key]:
                        require(isinstance(value, str) and value and (key, value) not in used, 'reused_frame')
                        used.add((key, value))
    return last_time


def _vector_mean(values):
    return [mean(v) for v in zip(*values, strict=True)]


def _delta(after, before):
    return [x-y for x, y in zip(after, before, strict=True)]


def _measure(reference, row):
    result = dict(group=row['group'], cell=row['cell'], readable=False)
    if 'excluded' in row and 'report' not in row:
        require(isinstance(row['excluded'], str) and row['excluded'].strip(), 'missing_exclusion_reason')
        return dict(result, reason=row['excluded'], stopped=row['excluded'] not in
                    ('not_started', 'not_dispatched', 'hold', 'unreadable'))
    try:
        before = coordinates(row['before'], reference, row['cell'][0])
        after = coordinates(row['after'], reference)
        result['readable'] = True
    except (KeyError, TypeError, ValueError, IndexError, AttributeError) as exc:
        result['reason'] = str(exc) if isinstance(exc, ValueError) else 'missing_or_invalid_evidence'
    # 관측이 없어도 출력 불명이나 정지 실패를 단순 결측으로 가리지 않는다.
    try:
        verify_output(row)
    except (KeyError, TypeError, ValueError, IndexError, AttributeError) as exc:
        reason = str(exc) if isinstance(exc, ValueError) else 'unverified_output'
        return dict(result, reason=reason, stopped=reason != 'intervention')
    if 'excluded' in row:
        return dict(result, reason=row['excluded'], stopped=True)
    if result['readable']:
        result['actual'] = _delta(after, before)
    return result


def _series(records, measure):
    """중단 이후 칸은 최초 배정과 원래 사유만 보존하며 사용하지 않는다."""
    rows = []
    stopped = False
    for r in records:
        if stopped:
            rows.append(dict(group=r['group'], cell=r['cell'], readable=False,
                             reason='after_stop', originalReason=r.get('excluded')))
        else:
            rows.append(measure(r))
            stopped = rows[-1].get('stopped', False)
    return rows


def check_pilot(reference, records):
    """T 자료 없이도 첫 두 칸의 배정·영상·출력 연결을 확인한다."""
    _index(reference, records, SLOTS[:2])
    rows = _series(records, lambda r: _measure(reference, r))
    return dict(controlEligible=False, complete=all('actual' in r for r in rows), rows=rows)


def persist(store, value):
    """같은 ArtifactStore에 모델 한 번, 각 칸의 사전 예측 한 번만 쓰고 대조한다."""
    name = 'model.json'
    if 'group' in value:
        slot = (value['group'], value['cell'])
        require(slot in SLOTS[TRAIN_END:], 'unknown_prediction_slot')
        name = 'predictions/%s-%s.json' % slot
    require(value['controlEligible'] is False, 'offline_only')
    binding = store.write_json(name, value)
    require(plan_digest(read_json_artifact(store.root, binding)) == plan_digest(value), 'seal_write_failed')
    return binding


def freeze(reference, records, *, at):
    """P와 T의 배정 전체를 받는다. 같은 명령의 짝이 깨진 연결은 양쪽에서 뺀다."""
    last = _index(reference, records, SLOTS[:TRAIN_END])
    require(number(at) and at > last, 'invalid_freeze_time')
    measured = _series(records, lambda r: _measure(reference, r))
    valid = {(r['group'], r['cell']): r['actual'] for r in measured if 'actual' in r}
    require(all(k in valid for k in SLOTS[:2]), 'pilot_incomplete')
    values, support = {}, {}
    for ms in DURATIONS:
        cells = [f'{h}{ms}' for h in BANDS]
        groups = [g for g in TRAIN if all((g, c) in valid for c in cells)]
        support[str(ms)] = groups
        if len(groups) < 2:
            continue
        command = _vector_mean([_vector_mean([valid[g, c] for c in cells]) for g in groups])
        for cell in cells:
            values[cell] = dict(noChange=[0.]*4, commandMean=command,
                                heightAndCommand=_vector_mean([valid[g, cell] for g in groups]))
    return dict(version=VERSION, controlEligible=False, frozenAt=at, referenceSha256=plan_digest(reference),
                inputsSha256=plan_digest(records), support=support, deltas=values,
                exclusions=[r for r in measured if 'reason' in r],
                ready=len(values) == len(CELLS) and not any(r.get('stopped') for r in measured))


def seal(reference, frozen, *, group, cell, plan, episode, before, at):
    """V/E 요청 전에만 호출한다. 사후 기록이나 실제 출력은 인수로 받지 않는다."""
    require(group in ('V', *TEST) and frozen['ready'] is True and frozen['version'] == VERSION
            and frozen['referenceSha256'] == plan_digest(reference), 'no_frozen_support')
    check_plan(group, cell, plan, reference)
    require(before['proof']['boot'] == plan['controllerBootId'] and number(at)
            and frozen['frozenAt'] < before['proof']['before']['t'] < before['proof']['after']['t'] < at,
            'prediction_time')
    proof = dict(controlEligible=False, group=group, cell=cell, episode=episode, at=at,
                 modelSha256=plan_digest(frozen), planSha256=plan_digest(plan), beforeSha256=plan_digest(before))
    try:
        start = coordinates(before, reference, cell[0])
    except ValueError as exc:
        return dict(proof, abstain=str(exc))
    return dict(proof, start=start, predictions={
        method: [x+y for x, y in zip(start, frozen['deltas'][cell][method], strict=True)]
        for method in METHODS})


def _score(reference, frozen, row):
    result = _measure(reference, row)
    if 'actual' not in result:
        return result
    try:
        proof = row['seal']
        expected = seal(reference, frozen, **{k: row[k] for k in
                        ('group', 'cell', 'plan', 'episode', 'before')}, at=proof['at'])
        require(proof['at'] < row['intent']['at'] and plan_digest(proof) == plan_digest(expected),
                'late_or_changed_prediction')
    except (KeyError, TypeError, ValueError, AttributeError):
        return dict(result, reason='invalid_prediction_proof')
    result['predicted'] = {k: _delta(v, expected['start']) for k, v in expected['predictions'].items()}
    return result


def _metrics(rows, offset, groups):
    """두 연결의 평균 오차는 동등 가중한다. 방향 적중은 칸별로 합산한다."""
    axis = slice(offset, offset+2)
    scores = {}
    for method in METHODS:
        errors = {g: [] for g in groups}
        hits = moving = small = 0
        for row in rows:
            actual, predicted = row['actual'][axis], row['predicted'][method][axis]
            errors[row['group']].append(math.dist(actual, predicted))
            magnitude = math.hypot(*actual)
            if magnitude > 0:
                moving += 1
                small += magnitude < 1
                hits += sum(a*b for a, b in zip(actual, predicted)) > 0
        error = mean(mean(v) for v in errors.values()) if all(errors.values()) else None
        scores[method] = dict(endpointErrorPx=error, directionHits=hits, moving=moving,
                              directionRate=hits/moving if moving else None,
                              stationary=len(rows)-moving, belowOnePx=small)
    baseline = scores['commandMean']['endpointErrorPx']
    scores['improvementPercent'] = (100*(1-scores['heightAndCommand']['endpointErrorPx']/baseline)
                                    if baseline else None)
    return scores


def _summary(rows, groups):
    return dict(count=len(rows), side=_metrics(rows, 0, groups), near=_metrics(rows, 2, groups))


def evaluate(reference, records, frozen):
    """미시도 칸도 excluded 사유와 함께 전달한다. 결과는 소프트웨어 비교 전용이다."""
    _index(reference, records, SLOTS)
    rebuilt = freeze(reference, records[:TRAIN_END], at=frozen['frozenAt'])
    require(rebuilt['ready'] and plan_digest(rebuilt) == plan_digest(frozen), 'changed_or_unsupported_model')
    validation = _series(records[TRAIN_END:TEST_START], lambda r: _score(reference, frozen, r))
    require(all('predicted' in r for r in validation), 'validation_incomplete')
    rows = _series(records[TEST_START:], lambda r: _score(reference, frozen, r))
    stopped = any(r.get('stopped') for r in rows)
    common = [r for r in rows if 'predicted' in r]
    metrics = _summary(common, TEST)
    cameras = [metrics[k] for k in ('side', 'near')]
    readable = sum(r['readable'] for r in rows)
    enough = (not stopped and readable >= 11 and len(common) >= 11
              and {r['cell'] for r in common} == set(CELLS)
              and all(c['heightAndCommand']['moving'] >= 11 and c['improvementPercent'] is not None
                      for c in cameras))
    passed = all(c['improvementPercent'] >= 20-1e-10 and c['heightAndCommand']['directionRate'] >= .85
                 for c in cameras) if enough else None
    return dict(controlEligible=False, stopped=stopped, assigned=len(rows), readable=readable, common=len(common),
                readableRate=readable/len(rows), commonRate=len(common)/len(rows), passed=passed,
                validation=validation, test=rows, metrics=metrics,
                byGroup={g: _summary([r for r in common if r['group'] == g], [g]) for g in TEST},
                byHeight={h: _summary([r for r in common if r['cell'][0] == h], TEST) for h in BANDS},
                byDuration={str(d): _summary([r for r in common if r['cell'][1:] == str(d)], TEST)
                            for d in DURATIONS})

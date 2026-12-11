"""A550 감독 수집 후의 B550 가상 판단. 모터·전송·촬영 API를 소유하지 않는다.

register는 첫 수집 전, observe_once는 같은 ArtifactStore의 수집 종료 후 호출한다.
기준 등록, 장치 프로필 확인, 첫 명령의 현장 승인과 이격 검사는 수집 호출자가 맡는다.
새 구도의 좌표로 고정 모델을 비교하는 개발 실험이며 실제 명령이나 V/E 성적이 아니다.
"""
from copy import deepcopy
import time

from learning.action_execution import output_snapshot_cursor
from learning.action_port import BoundedActionHTTP
from learning.artifacts import StorageError, describe_artifact, read_json_artifact
from learning.device_adapter import DeviceReadError
from learning.dual_view_policy import usable
from learning.relative_response_policy import close_coordinate_errors
from learning.supervised_collection import number, plan_digest, validate_plan
from learning import wrist_evaluation as ev, wrist_observation as wo
from learning.wrist_observation import require

SCHEMA = 'motionbrain.wrist_after_a550.v1'
METHODS = ('commandMean', 'heightAndCommand')
PULSE = dict(joint='wrist', direction='down', motor=2, percent=47, durationMs=550, expectedPwm=-119)
REGISTRATION = 'after-a550/registration.json'
CLAIM = 'after-a550/attempt.json'
RESULT = 'after-a550/decision.json'


def _identities(window):
    return [value for row in window['rows'] for key in ('frameIds', 'hashes') for value in row[key]]


def _validate_window(reg, window, cursor, start, received, report, intent, ring, initial):
    proof = window['proof']
    require(number(received) and start <= proof['before']['t'] < proof['after']['t'] <= received
            and proof['before']['cursor'] == cursor, 'wrong_observation_window')
    wo.coordinates(window, reg['reference'], 'B')
    ids = reg['used'] + _identities(window)
    require(len(set(ids)) == len(ids), 'reused_frame')
    wo.verify_output(dict(plan=reg['plan'], before=reg['before'], after=window, report=report, intent=intent,
                          ring=ring, sceneVerified=initial['sceneVerified'], intervention=initial['intervention']))


def register(store, *, plan, before, reference, episode, frozen, model_sha256,
             training_reference, training_records, clock=time):
    """고정 모델과 원래 P/T 연결을 대조한다. 새 등록의 배경·물체 위치만 별도로 허용한다."""
    wo.check_reference(reference)
    wo.check_reference(training_reference)
    validate_plan(plan)
    require(plan['split'] == 'development' and plan['pulses'] == [PULSE]
            and plan['poseContext'] == 'attended-open-jaw-approach'
            and plan['helperSha256'] == reference['helperSha256']
            and plan['camera']['deviceId'] == reference['external']['deviceUniqueId']
            and plan['camera']['viewId'] == reference['external']['viewConfigurationId']
            and isinstance(episode, str) and episode.strip(), 'development_a550_required')
    require(all(reference[k] == training_reference[k] for k in (
        'external', 'observerSha256', 'helperSha256', 'firmwareSha256', 'nearIdentitySha256')),
        'incompatible_observer_or_output')
    require(plan_digest(frozen) == model_sha256 and frozen['version'] == wo.VERSION
            and frozen['controlEligible'] is False and frozen['ready'] is True
            and frozen['referenceSha256'] == plan_digest(training_reference)
            and frozen['inputsSha256'] == plan_digest(training_records), 'unbound_frozen_model')
    ev._index(training_reference, training_records, ev.SLOTS[:ev.TRAIN_END])
    support = frozen['support']['550']
    require(len(set(support)) == len(support) >= 2 and set(support) <= set(ev.TRAIN), 'insufficient_support')
    for method in METHODS:
        d = frozen['deltas']['B550'][method]
        require(len(d) == 4 and all(map(number, d)), 'invalid_prediction')
    wo.coordinates(before, reference, 'A')
    stamp = clock.monotonic()
    proof = before['proof']
    require(proof['boot'] == plan['controllerBootId'] and proof['cameraBoot']
            and number(stamp) and proof['after']['t'] <= stamp, 'invalid_start')
    used = []
    for r in training_records:
        require(episode != r['episode'] and plan['captureGroup'] != r['plan']['captureGroup']
                and plan['sessionId'] != r['plan']['sessionId']
                and proof['boot'] != r['before']['proof']['boot']
                and proof['cameraBoot'] != r['before']['proof']['cameraBoot'], 'shared_training_context')
        for phase in ('before', 'after'):
            if phase in r:
                used.extend(_identities(r[phase]))
    used.extend(_identities(before))
    require(len(used) == len(set(used)), 'reused_frame')
    return store.write_json(REGISTRATION, dict(schema=SCHEMA, registeredAt=stamp, plan=plan, episode=episode,
        before=before, reference=reference, frozen=frozen, modelSha256=model_sha256, used=used))


def _idle(snapshot, boot, camera, cursor, since):
    BoundedActionHTTP.verify_off_cursor(snapshot['status'], boot, cursor, state='IDLE')
    require(number(snapshot['sampledAt']) and snapshot['sampledAt'] >= since, 'stale_idle_check')
    require(snapshot['cameraBoot'] == camera and snapshot['sceneVerified'] is True
            and snapshot['intervention'] is False, 'unverified_scene_or_camera')


def _predict(window, model):
    # 기존 두 방식의 예측을 각 프레임에 적용한다. 간격·폭은 관측값을 유지한다.
    def distance(f):
        errors = close_coordinate_errors(dict(f, width=f['sideBox'][2]))
        return min(sum(pair) for pair in errors.values())

    votes = {}
    for method in METHODS:
        delta = model['deltas']['B550'][method]
        gains, ys = [], []
        for row in window['rows']:
            f = row['features']
            end = dict(f, **{k: f[k]+v for k, v in zip(wo.COORDS, delta, strict=True)})
            gains.append(distance(f)-distance(end))
            ys.append(end['ny'])
        require(all(map(number, gains+ys)), 'invalid_forecast')
        votes[method] = dict(minGain=min(gains), upperNy=max(ys),
                             candidate=min(gains) > 1 and max(ys) <= 44)
    return votes


def window_freshness(window, at):
    """마지막 OFF 응답 뒤, 두 쌍 모두에 보수적인 호스트 시간 경계를 적용한다."""
    rows = window['rows']
    require(len(rows) == 2, 'wrong_frame_pair')
    ages, skews = [], []
    for row in rows:
        a, b = row['extClock'], row['nearClock']
        ages.append(at-min(a['sourceEarliest'], b['sourceEarliest']))
        skews.append(max(a['sourceLatest']-b['sourceEarliest'], b['sourceLatest']-a['sourceEarliest']))
    return dict(ageSeconds=ages, skewSeconds=skews, fresh=all(
        usable(row, window['proof']['before']['t'], at, .69, .69) for row in rows))


def _evaluate(reg, fetch):
    """최초 판정과 재검산이 같은 순서로 근거를 소비한다. 저장 시각과 판정 시각은 별개다."""
    result = dict(decision='hold', controlEligible=False, trainingEligible=False, evaluationEligible=False,
                  proposedCell='B550', modelSha256=reg['modelSha256'])
    try:
        plan, before = reg['plan'], reg['before']
        report = fetch('report')
        require(report['status'] == 'completed' and report['finalIdleOffVerified'] is True
                and report['errors'] == [] and plan_digest(report['plan']) == plan_digest(plan)
                and report['trainingPerformed'] is False, 'failed_or_changed_collection')
        trial, = report['trials']
        require('monitorTimingPolicy' not in trial and 'deviceGoalGuard' not in trial
                and trial['status'] == 'executed' and trial['offVerified'] is True
                and trial['measurementReady'] is True, 'not_default_host_trial')
        intent = fetch('intent')
        require(reg['registeredAt'] <= intent['at'], 'late_registration')
        ring = fetch('ring')
        cursor = output_snapshot_cursor(ring)
        require(ring['bootId'] == plan['controllerBootId']
                and ring['dropped'] <= before['proof']['after']['cursor'], 'incomplete_output_interval')
        tail = ring['entries'][-5:]
        require([(e['motor'], e['pwm']) for e in tail] == [(n, 0) for n in range(1, 6)], 'missing_five_off')
        boot, camera = plan['controllerBootId'], before['proof']['cameraBoot']
        initial = fetch('initial')
        _idle(initial, boot, camera, cursor, trial['quietVerifiedUntil'])
        start = fetch('requestedAt')
        require(number(start) and start >= initial['sampledAt'] and start > trial['quietVerifiedUntil'],
                'quiet_window_incomplete')
        try:
            window = fetch('window')
            received = fetch('receivedAt')
            _validate_window(reg, window, cursor, start, received, report, intent, ring, initial)
            votes = _predict(window, reg['frozen'])
        finally:
            check_at = fetch('checkAt')
            final = fetch('final')
            _idle(final, boot, camera, cursor, check_at)
        at = fetch('decidedAt')
        require(number(at) and number(check_at) and received <= check_at <= final['sampledAt'] <= at,
                'clock_regressed')
        timing = window_freshness(window, at)
        result.update(decidedAt=at, cursor=cursor, ageSeconds=timing['ageSeconds'])
        require(timing['fresh'], 'expired_at_decision')
        result['votes'] = votes
        if all(v['candidate'] for v in votes.values()):
            result.update(decision='candidate', reason='both_methods_agree')
        else:
            result['reason'] = 'gain_or_upper_limit'
    except (DeviceReadError, ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError) as exc:
        result['reason'] = str(exc) if isinstance(exc, (DeviceReadError, ValueError)) else 'invalid_evidence'
    return result


def observe_once(store, registration, *, ring, read_state, capture_window, clock=time):
    """기본 수집기와 같은 저장소·단조 시계로 한 번만 판정한다.

    ring은 보존 원장 또는 시도 선점 후에만 호출할 읽기 전용 원장 조회 함수다.
    read_state()는 새 IDLE 원본 status, 같은 호스트의 확인 시각 sampledAt,
    cameraBoot, sceneVerified, intervention을 반환한다.
    capture_window()는 observe_window로 원본을 판독한 새 정지 구간을 반환한다.
    두 콜백 모두 읽기 전용이다. 이 모듈에는 명령 실행기나 재시도 경로가 없다.
    """
    require(registration['artifactRef'] == REGISTRATION, 'missing_registration')
    reg = read_json_artifact(store.root, registration)
    claim = store.write_json(CLAIM, dict(schema=SCHEMA, registration=registration))
    inputs = {}
    files = {'report': 'report.json', 'intent': 'trial-001-intent.json'}
    sources = dict(initial=read_state, final=read_state, window=capture_window,
                   ring=ring if callable(ring) else lambda: ring)

    def fetch(name):
        if name in files:
            try:
                inputs[name] = describe_artifact(store.root, files[name])
                return read_json_artifact(store.root, inputs[name])
            except StorageError:
                inputs[name] = None
                return None
        try:
            value = deepcopy(sources.get(name, clock.monotonic)())
            plan_digest(value)
        except Exception:
            value = None
        inputs[name] = value
        return value

    result = _evaluate(reg, fetch)
    return store.write_json(RESULT, dict(schema=SCHEMA, claim=claim, inputs=inputs, result=result))


def replay(root, binding):
    """호출자가 보관한 결과 해시부터 원래 수집 근거와 결정까지 대조한다."""
    require(binding['artifactRef'] == RESULT, 'wrong_result')
    record = read_json_artifact(root, binding)
    claim = read_json_artifact(root, record['claim'])
    reg = read_json_artifact(root, claim['registration'])
    require(record['schema'] == claim['schema'] == reg['schema'] == SCHEMA, 'wrong_schema')

    def fetch(name):
        value = record['inputs'][name]
        return read_json_artifact(root, value) if value is not None and name in ('report', 'intent') else value

    actual = _evaluate(reg, fetch)
    require(plan_digest(actual) == plan_digest(record['result']), 'decision_mismatch')
    return actual

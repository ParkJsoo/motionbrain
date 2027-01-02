"""현장 전용 무구동 비교 API. 모듈을 직접 실행하거나 가져와도 장치를 열지 않는다.

기존 V2 HTTP 접근 관측 계획 하나와 별도 물리 포트 설정을 쓴다. 현장 감독자가
장치·촬영·개방 시 리셋 가능성을 확인한 뒤에만 compare를 호출한다. reader는
ResolutionReader, journal은 비공개 원장 경로, status와 relay는 retain_camera의 콜백이다.
각 시험은 독립된 비공개 ArtifactStore에 기록한다. 다음 시험은 first를 바꿔
시작 순서 효과도 비교한다. 시험 중 자동 재개방·촬영 재시도는 없다.
"""
from contextlib import ExitStack, closing, contextmanager
import math
from pathlib import Path
import sqlite3
import time
import uuid

from learning.action_execution import SEQUENCE_V2, output_snapshot_cursor
from learning.action_journal import digest, journal_snapshot
from learning.action_recorder import ActionRecorder
from learning.artifacts import ArtifactStore, _decode_json, _read
from learning.dual_view_capture import (
    _side_for_gripper, gripper_image, load_policy, response_vote, side_image,
    side_sample_fps, verified,
)
from learning.dual_view_policy import usable
from learning.grasp_observation import GripperObservationSource
from learning.gripper_uart import GripperUart, TRANSPORT, _open, check_config, identity_fields
from learning.m3_maintenance import _idle
from learning.m3_sequence_maintenance import _idle_capability, _review
from learning.manual_collection_dataset import require
from learning.retained_gripper import retain_camera
from learning.supervised_transport import SequencePort
from learning.v2_read_stream import check_owners
from tools.manage_action_journal import private_existing
from tools.run_dual_view_policy import execution_profiles, live_catalog


# V2 M3의 500ms 검토 시점까지 새 두 영상으로 판단하는 시간만 모의한다. 제어기 조회의
# 160ms 기한이나 실물 실행기의 승인·취소 판정을 대신하지 않는다.
WINDOW = .500
MODES = ('http', TRANSPORT)


def _distribution(rows, field):
    values = sorted(r[field] for r in rows if field in r)
    n = len(values)
    return dict(n=n, p95Ms=values[math.ceil(.95*n)-1] if n else None)


def _summary(rows, rounds):
    n = len(rows)
    received = sum('receiveMs' in r for r in rows)
    paired = sum('frameId' in r for r in rows)
    decisions = sum('decisionMs' in r for r in rows)
    cancelled = sum(r.get('timely') is not True for r in rows)
    return dict(planned=rounds, started=n, notStarted=rounds-n, received=received,
                missingNear=n-received, missingPair=received-paired, paired=paired,
                decisions=decisions, decisionFailures=paired-decisions,
                fresh=sum(r.get('fresh') is True for r in rows),
                modelHolds=sum(r.get('proposal') == 'hold' for r in rows),
                simulatedTimingCancels=cancelled, simulatedTimingCancelRate=cancelled/n if n else None,
                receive=_distribution(rows, 'receiveMs'), decision=_distribution(rows, 'decisionMs'),
                ageUpperBound=_distribution(rows, 'ageMs'), skewUpperBound=_distribution(rows, 'skewMs'))


def _active(stopping):
    if stopping.is_set():
        raise InterruptedError('transport_study_stopped')


def _observe(row, source, camera, plan, policy, labels, stopping, until):
    # 같은 집게 카메라의 요청이므로 직전 전송 방식과 무관하게 시각이 증가해야 한다.
    start = row['startedAt'] = time.monotonic()
    deadline = min(until, start + WINDOW)
    _active(stopping)
    item = source.capture(deadline=min(until, start+2), check_active=lambda: _active(stopping))
    row.update(nearFrameId=item['frame']['frameId'],
               receiveMs=(item['receivedAt']-item['sourceEarliest'])*1000)
    source.verify(item)
    binding = source._bindings[row['nearFrameId']]
    near = gripper_image(source.store.root/binding['folder'], binding)
    _active(stopping)
    camera.check()
    frame = _side_for_gripper(camera, stopping, start, deadline)
    _active(stopping)
    if frame['sourceEarliest'] <= start:
        row['reason'] = 'no_new_side_frame'
        return
    side = side_image(camera.root, frame, plan['external'])
    clocks = dict(extClock=dict(sourceEarliest=frame['sourceEarliest'], sourceLatest=frame['sourceLatest'],
                                availableAt=frame['stdoutReadAt']),
                  nearClock=dict(sourceEarliest=item['sourceEarliest'], sourceLatest=item['sourceLatest'],
                                 availableAt=item['persistedAt']))
    row.update(clocks, frameId=frame['frameId'])
    earliest = min(frame['sourceEarliest'], item['sourceEarliest'])
    vote = response_vote(policy, side, near, earliest, None, None,
                         candidates=dict(labels=labels, after=start), require_candidates=True)
    decision = time.monotonic()
    fresh = usable(clocks, start, decision, plan['maxAge'], plan['maxSkew'])
    skew = max(frame['sourceLatest']-item['sourceEarliest'], item['sourceLatest']-frame['sourceEarliest'])
    row.update(proposal=vote['action'], reason=vote.get('reason'),
               decidedAt=decision, decisionMs=(decision-start)*1000, ageMs=(decision-earliest)*1000,
               skewMs=skew*1000, fresh=fresh, timely=fresh and decision < deadline)


def _run(plan, study, policy, helper, fps, binding, link, idle, stopping, report):
    session = report['session']
    boot = binding['gripperBootId']
    config = plan['external']
    count = fps*plan['seconds']+20
    camera = ActionRecorder(study.root/'external-stream', helper, dict(
        deviceId=config['deviceUniqueId'], viewId=config['viewConfigurationId'], sessionId=session,
        maxFrames=count, seconds=plan['seconds'], sampleFps=fps, maxBytes=count*(1920*1080*4+65536)))
    wire = GripperUart(binding['gripperSerial'], boot)
    previous = link.last_capture
    until = time.monotonic()+plan['seconds']
    try:
        _active(stopping)
        camera.start()
        camera.wait_ready()
        _active(stopping)
        with ExitStack() as stack:
            sources = {}
            for mode in MODES:
                source = sources[mode] = GripperObservationSource(
                    plan['gripperUrl'] if mode == 'http' else None, session, boot, plan['scene'],
                    ArtifactStore(study.root/mode), timeout=2., max_captures=report['rounds'],
                    uart=wire if mode == TRANSPORT else None)
                stack.callback(source.close)
                source.start(deadline=min(until, time.monotonic()+2))
            require(int(identity_fields(wire.identity)[1], 16) > link.last_epoch, 'retained_camera_epoch_reused')
            for index, mode in enumerate(report['order']):
                _active(stopping)
                labels = idle(f'before-{index:03}', slot=True)
                _active(stopping)
                camera.check()
                require(time.monotonic() < until, 'transport_study_expired')
                source = sources[mode]
                source.previous_capture_us = previous
                row = dict(index=index, transport=mode, action='hold', controlEligible=False, trainingEligible=False)
                report['attempts'].append(row)
                try:
                    _observe(row, source, camera, plan, policy, labels, stopping, until)
                    previous = source.previous_capture_us
                except BaseException as exc:
                    row.update(error=type(exc).__name__, timely=False)
                    raise
                finally:
                    study.write_json(f'attempt-{index:03}.json', row)
            camera.check()
            _active(stopping)
    finally:
        closure = camera.close()
        require(closure['status'] != 'failed' and closure['clockBridge'], 'external_capture_closure_unverified')


@contextmanager
def _registered(journal, boot):
    path = private_existing(journal)
    with journal_snapshot(path) as (rows, resolutions, _), closing(
            sqlite3.connect(path.as_uri()+'?mode=ro', uri=True)) as db:
        _, cursor, ordinal = _review(db, rows, resolutions, boot)
        yield cursor, ordinal-1


def compare(plan, serial_config, study, *, reader, journal, status, relay, stopping, rounds, first):
    """물리 USB 한 번, 점검 JPEG 한 장, 이후 HTTP와 MB1을 rounds장씩 교대한다.

    실패나 중단은 예외로 전파한다. summary.json이 없거나 completed가 거짓인
    시험은 비교 완료로 세지 않는다. 포트 개방, 리셋, 미시작은 프레임과 별도 분모다.
    """
    require(type(rounds) is int and 1 <= rounds <= 100 and first in MODES
            and plan['controllerProfile'] == SEQUENCE_V2 and 'responsePolicy' in plan
            and not any(k in plan for k in ('gripperSerial', 'tableGrip', 'm3Agreement', 'vlmStart',
                                            'm3BrakeObserver', 'phaseObserver'))
            and type(plan['seconds']) is int and 2 <= plan['seconds'] <= 120,
            'invalid_transport_study')
    check_config(serial_config)
    fps = side_sample_fps(plan)
    report = dict(session=uuid.uuid4().hex, planSha256=digest(plan), rounds=rounds, windowMs=WINDOW*1000,
                  order=list(MODES if first == 'http' else reversed(MODES))*rounds,
                  controlEligible=False, trainingEligible=False, automaticCaptureRetry=False, automaticReopen=False,
                  openAttempts=0, openFailures=0, startupResetMarkers=None, bootChangedOnOpen=None,
                  attempts=[], completed=False)
    study.write_json('intent.json', report)
    boot = plan['controllerBootId']
    prior = None

    def idle(name, *, slot=False):
        nonlocal prior
        # 매 촬영 직전에도 같은 부팅과 5축 OFF를 확인한다. 이 GET은 촬영 지연과 구분한다.
        started = time.monotonic()
        record = {}
        if not slot:
            cap = record['capability'] = reader.capability()
            _idle_capability(cap, boot, count)
            owners = record['owners'] = reader.idle_owners()
            check_owners(owners, boot)
            ring = record['outputs'] = reader.outputs()
            require(ring['bootId'] == boot and output_snapshot_cursor(ring) == cursor, 'output_changed')
        state = record['status'] = reader.output_status()
        uptime = _idle(state, boot, cursor)
        labels = catalog.eligible_at(SequencePort._shoulder_angle(state))
        require(time.monotonic()-started <= 4, 'transport_study_idle_expired')
        study.write_json(name+'.json', dict(record, labels=labels))
        if prior:
            require(prior[0] == labels and uptime > prior[1], 'transport_study_idle_changed')
        prior = labels, uptime
        return labels

    def open_once(port, *, baud):
        _active(stopping)
        study.write_json('open-intent.json', dict(attempt=1))
        _active(stopping)
        report['openAttempts'] += 1
        try:
            return _open(port, baud=baud)
        except BaseException:
            report['openFailures'] += 1
            raise

    def checked_status(store, name):
        _active(stopping)
        value = status(store, name)
        _active(stopping)
        if name == 'before-open':
            require(value['cameraBootId'] == plan['gripperBootId'], 'transport_study_wrong_camera')
        elif report['bootChangedOnOpen'] is None:
            report['bootChangedOnOpen'] = value['cameraBootId'] != plan['gripperBootId']
        return value

    try:
        helper = Path(plan['helper'])
        verified(helper, plan['helperSha256'])
        policy = load_policy(plan)
        catalog = live_catalog(plan, execution_profiles(plan), policy=policy)
        with _registered(journal, boot) as (cursor, count):
            _active(stopping)
            idle('initial')
            try:
                with retain_camera(serial_config, study, checked_status, relay, open_device=open_once) as link:
                    _active(stopping)
                    idle('after-open')
                    _active(stopping)
                    with link.session(ArtifactStore(study.root/'channel'), plan['scene'],
                                      check_active=lambda: _active(stopping)) as binding:
                        _active(stopping)
                        _run(plan, study, policy, helper, fps, binding, link, idle, stopping, report)
            finally:
                idle('end')
        _active(stopping)
        report['completed'] = True
    except BaseException as exc:
        report.update(error=type(exc).__name__)
        raise
    finally:
        if report['openAttempts'] and (study.root/'camera-open.json').exists():
            report['startupResetMarkers'] = _decode_json(_read(study.root, 'camera-open.json'))['resets']
        report['results'] = {m: _summary([r for r in report['attempts'] if r['transport'] == m], rounds)
                             for m in MODES}
        study.write_json('summary.json', report)
    return report

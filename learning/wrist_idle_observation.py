"""A550 뒤의 읽기 전용 관측기와 별도의 정지 시간 시험.

현장 승인과 펌웨어 배포 확인은 호출자 책임이다. 보존 바이너리의 해시는 장치의
플래시를 읽은 증거가 아니다. 정지 시험은 A 시도나 B 후보를 만들지 않는다.
"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from ctypes import c_char
from hashlib import sha256
from multiprocessing import Array, Event
from pathlib import Path
import re
import time
import uuid

from learning import dual_view_capture as capture, wrist_after_a550 as shadow, wrist_observation as wo
from learning.action_execution import output_snapshot_cursor
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json, _read, read_json_artifact
from learning.device_adapter import DeviceReadAdapter, ReadOnlyHTTP, _object
from learning.dual_view_policy import usable
from learning.gripper_camera_dataset import read_frame
from learning.supervised_collection import number, plan_digest
from learning.wrist_observation import require
from learning.wrist_timer_collection import PROFILE

SCHEMA = 'motionbrain.wrist_idle_timing.v1'
CLAIM = 'idle-timing/attempt.json'
RESULT = 'idle-timing/result.json'
SELECTION = 'first_consecutive_fresh_pair_window'


def _decode(info, row):
    folder = info['folder']
    sid, nid = row['frameId'], row['nearFrameId']
    stream = folder/'external-stream'
    index = int(sid.rsplit(':', 1)[1])
    stem = f'frame-{index:04d}'
    frame = info['frames'][index]
    require(sid == f'{folder.name}:{index}' and frame['frameId'] == sid
            and frame['frameIndex'] == index
            and frame['imageFile'] == stem+'.bgra.lzbitmap' and frame['metadataFile'] == stem+'.json',
            'unbound_side_frame')
    root, binding = info['bindings'][nid]
    near = binding['record']
    raw, meta, boot = read_frame(root, 'frame', folder.name)
    require(boot == info['proof']['cameraBoot'] and raw['frameId'] == nid
            and binding['imageSha256'] == raw['imageSha256']
            and sha256(_read(root, 'esp32-frame.json')).hexdigest() == binding['metadataSha256']
            and near['hostClockId'] == folder.name and near['frame']['pixelSha256'] == raw['pixelSha256']
            and all(near['context'][k] == v for k, v in info['plan']['scene'].items())
            and (near['sourceEarliest'], near['sourceLatest'], near['persistedAt']) ==
                (meta['requestStartedAt'], meta['receivedAt'], meta['persistedAt']), 'unbound_near_frame')
    for stamp, source, key in ((row['extClock'], frame, 'stdoutReadAt'), (row['nearClock'], near, 'persistedAt')):
        require(stamp == dict(sourceEarliest=source['sourceEarliest'], sourceLatest=source['sourceLatest'],
                              availableAt=source[key]), 'unbound_frame_clock')
    if info['decoded'] is None:
        side = capture.side_image(stream, frame, info['plan']['external'])
    else:
        # 이 촬영의 side_image가 이미 검증한 화면만 사용한다. 저장 파일과 픽셀은
        # 여기에서 검증하고, 별도 재검산에서는 원본을 처음부터 해독한다.
        side, digest = info['decoded'][sid]
        require(digest == frame['imageSha256'] and side.mode == 'RGBA'
                and side.size == (frame['width'], frame['height']) == (1920, 1080)
                and frame['rawByteLength'] == 1920*1080*4, 'unbound_decoded_side')
        meta = _decode_json(capture.verified(stream/frame['metadataFile'], frame['metadataSha256']))
        require(meta['sourceFrameId'] == sid and meta['sessionId'] == folder.name
                and meta['imageSha256'] == digest and meta['pixelSha256'] == frame['pixelSha256']
                and all(meta[k] == info['plan']['external'][k] for k in (
                    'deviceUniqueId', 'viewConfigurationId', 'configurationSha256',
                    'width', 'height', 'videoRotationAngle', 'videoMirrored')), 'external_view_changed')
        capture.verified(stream/frame['imageFile'], digest)
        require(sha256(side.tobytes('raw', 'BGRA')).hexdigest() == frame['pixelSha256'],
                'decoded_side_changed')
    return side, capture.gripper_image(root, binding), None


def _ready(previous, row, start):
    at = row['decidedAt']
    return (previous is not None and usable(previous, start, previous['decidedAt'], .69, .69)
            and usable(previous, start, at, .69, .69) and usable(row, start, at, .69, .69))


def _sources(folder, proof):
    require(re.fullmatch('[a-f0-9]{32}', folder.name) and not folder.is_symlink(), 'wrong_capture_session')
    bindings = {}
    for path in folder.glob('gripper*/capture-*/source-binding.json'):
        binding = _decode_json(_read(folder, path.relative_to(folder).as_posix()))
        nid = binding['record']['frame']['frameId']
        require(nid not in bindings and path.parent.name == binding['folder'], 'duplicate_near_source')
        bindings[nid] = (path.parent, binding)
    rows, previous = [], None
    log = _read(folder, 'decisions.jsonl')
    lines = log.splitlines()
    for i, line in enumerate(lines):
        row = _decode_json(line)
        require(row.get('activeCommandId') is None and row.get('closeCommandId') is None,
                'command_in_stationary_window')
        if 'selection' in proof:
            require(proof['selection'] == SELECTION and
                    _ready(previous, row, proof['before']['t']) == (i == len(lines)-1), 'wrong_selection')
            previous = row
        if [row['frameId'], row['nearFrameId']] in proof['ids']:
            rows.append(row)
            if 'selection' in proof:
                require(i >= len(lines)-2, 'wrong_selection')
    require(len(rows) == 2 and [[r['frameId'], r['nearFrameId']] for r in rows] == proof['ids'],
            'wrong_frame_pair')
    frames = {}
    for row in rows:
        index = int(row['frameId'].rsplit(':', 1)[1])
        frames[index] = _decode_json(_read(folder, f'external-stream/host-ingress/{index:04d}.json'))
    return log, bindings, rows, frames


def _prepare(folder, plan, proof, reference, background_rgb, decoded):
    sources = _sources(folder, proof)
    _, bindings, rows, frames = sources
    info = dict(folder=folder, plan=plan, proof=proof, frames=frames, bindings=bindings, decoded=decoded)
    window = wo.observe_window(info, rows, _decode, reference, background_rgb)
    return window, sources


def _finish(folder, reference, window, sources, *, after=None):
    summary = _decode_json(_read(folder, 'external-stream/host-ingress/recording-summary.json'))
    require(summary['status'] in ('partial', 'completed') and not summary['reason']
            and summary['terminalStatus'] in ('partial', 'completed')
            and summary['clockBridge']['hostClockId'] == folder.name
            and summary['recordedFrames'] == len(summary['frames']), 'capture_not_closed')
    _, bindings, rows, frames = sources
    require(all(0 <= i < len(summary['frames']) and summary['frames'][i] == frame
                for i, frame in frames.items()), 'unbound_side_frame')
    if after is not None:
        # 종료 중에 바뀐 기록·파일은 거부한다. 두 번째 영상 해독은 하지 않는다.
        require(_sources(folder, window['proof']) == sources, 'capture_sources_changed')
        for frame in frames.values():
            for file, digest in (('metadataFile', 'metadataSha256'), ('imageFile', 'imageSha256')):
                capture.verified(folder/'external-stream'/frame[file], frame[digest])
        for row in rows:
            root, binding = bindings[row['nearFrameId']]
            for name, key in (('esp32-frame.jpg', 'imageSha256'), ('esp32-frame.json', 'metadataSha256')):
                require(sha256(_read(root, name)).hexdigest() == binding[key], 'unbound_near_frame')
        window['proof']['after'] = after
    wo.coordinates(window, reference)
    require(len({h for row in window['rows'] for h in row['hashes']}) == 4, 'reused_frame')
    return window


def read_window(folder, plan, proof, reference, background_rgb):
    """종료된 캡처를 캐시 없이 원본에서 다시 판독한다."""
    return _finish(folder, reference, *_prepare(folder, plan, proof, reference, background_rgb, None))


def _off(status, boot, cursor, stamp):
    BoundedActionHTTP.verify_off_cursor(status, boot, cursor, state='IDLE')
    shoulder = status['shoulderAngle']
    require(shoulder['sensorReady'] is True and shoulder['sensorFresh'] is True
            and shoulder['active'] is False and number(shoulder['angleDeg'])
            and status['teleop']['deadman'] is False and status['teleop']['controlActive'] is False
            and status['baseAngle']['active'] is False and number(stamp), 'idle_state_unverified')
    return dict(t=stamp, cursor=cursor, angleDeg=shoulder['angleDeg'])


def _capability(cap, plan):
    require(cap['profile'] == PROFILE and cap['bootId'] == plan['controllerBootId']
            and cap['enabled'] is True and cap['active'] is False
            and type(cap['recordCount']) is int and type(cap['recordCapacity']) is int
            and 0 <= cap['recordCount'] < cap['recordCapacity'], 'incompatible_controller')


def _check_state(snapshot, plan, cursor, reference):
    camera = snapshot['camera']
    require(camera['cameraBootId'] == snapshot['cameraBoot'] == plan['gripperBootId']
            and (camera['frameWidth'], camera['frameHeight']) == (320, 240), 'camera_changed')
    point = _off(snapshot['status'], plan['controllerBootId'], cursor, snapshot['sampledAt'])
    require(abs(point['angleDeg']-reference['angleDeg']) <= 2, 'shoulder_pose_changed')
    return point


class WristObserver:
    """한 저장소에서 한 번만 촬영한다. 생성 시에는 장치에 접근하지 않는다."""

    def __init__(self, store, *, plan, reference, background_rgb, firmware, clock=time):
        wo.check_reference(reference)
        require(plan['external'] == reference['external'] and plan['helperSha256'] == reference['helperSha256']
                and plan['responsePolicy']['sha256'] == reference['observerSha256']
                and plan['scene']['physicalView'] == reference['external']['viewConfigurationId']
                and plan['maxAge'] == plan['maxSkew'] == .69
                and type(plan['seconds']) is int and 2 <= plan['seconds'] <= 120, 'wrong_observation_plan')
        capture.verified(Path(firmware), reference['firmwareSha256'])
        capture.verified(Path(plan['helper']), reference['helperSha256'])
        capture.load_policy(plan)
        require(sha256(background_rgb.tobytes()).hexdigest() == reference['backgroundSha256'],
                'background_reference_changed')
        self.plan, self.reference = deepcopy(plan), deepcopy(reference)
        self.background, self.store, self.clock = background_rgb, store, clock
        self.transport = ReadOnlyHTTP(controller_url=plan['controllerUrl'], camera_url=plan['gripperUrl'],
                                      perception_url=plan['controllerUrl'], timeout=2., clock=clock)
        self.reader = DeviceReadAdapter(self.transport)
        self.session = uuid.uuid4().hex
        self.folder = store.root/self.session
        self.states = {}

    def _open(self):
        cap = self.states['capability'] = self.reader.capability()
        _capability(cap, self.plan)
        ring = self.states['ring'] = self.reader.outputs()
        self.cursor = output_snapshot_cursor(ring)
        return ring

    def _status(self):
        receipt, _ = self.transport.get('controller', '/collection_status')
        return _object(receipt)

    def _read_state(self, key, scene_check=None):
        snapshot = self.states[key] = {}
        try:
            if scene_check is not None:
                scene = scene_check()
                snapshot.update(sceneVerified=scene['sceneVerified'], intervention=scene['intervention'])
            camera = _object(self.transport.get('camera', '/status')[0])
            snapshot.update(camera=camera, cameraBoot=camera['cameraBootId'])
        except BaseException as exc:
            snapshot['observationError'] = type(exc).__name__
            raise
        finally:
            # 장면 확인이나 카메라 통신이 끊겨도 마지막 5축 확인을 생략하지 않는다.
            try:
                snapshot.update(status=self._status(), sampledAt=self.clock.monotonic())
                _off(snapshot['status'], self.plan['controllerBootId'], self.cursor, snapshot['sampledAt'])
            except BaseException as exc:
                snapshot['offError'] = type(exc).__name__
                raise
        _check_state(snapshot, self.plan, self.cursor, self.reference)
        return snapshot

    def _capture_window(self):
        self.folder.mkdir(mode=0o700)
        stop = Event()
        boot, camera = self.plan['controllerBootId'], self.plan['gripperBootId']

        def boundary(key):
            status = self.states[key] = self._status()
            stamp = self.states[key+'At'] = self.clock.monotonic()
            return _off(status, boot, self.cursor, stamp)

        before = boundary('before')

        previous = pending = None

        def prepare(proof, decoded):
            self.states['verificationStartedAt'] = self.clock.monotonic()
            prepared = _prepare(self.folder, self.plan, proof, self.reference, self.background, decoded)
            self.states['verificationFinishedAt'] = self.clock.monotonic()
            return prepared

        def select(side, row):
            nonlocal previous, pending
            require(pending is None, 'capture_after_selection')
            if previous is None or not _ready(previous[1], row, before['t']):
                previous = side, row
                return
            # 두 쌍이 처음 함께 유효해진 시점에 고정한다. 판독 실패 후 대체하지 않는다.
            stop.set()
            pairs = previous, (side, row)
            ids = [[r['frameId'], r['nearFrameId']] for _, r in pairs]
            proof = dict(before=before, boot=boot, cameraBoot=camera, ids=ids, error=None, selection=SELECTION)
            decoded = {r['frameId']: (image, r['imageSha256']) for image, r in pairs}
            pending = worker.submit(prepare, proof, decoded)

        with ThreadPoolExecutor(max_workers=1) as worker:
            capture.capture(self.plan, self.folder, self.session, stopping=stop, mailbox=Array(c_char, 65536),
                            allow_observation_stop=True, on_decoded_side=select)
            self.states['captureClosedAt'] = self.clock.monotonic()
            after = boundary('after')
            require(pending is not None, 'missing_fresh_pair')
            prepared = pending.result()
        return _finish(self.folder, self.reference, *prepared, after=after)

    def observe_after_a550(self, registration, *, scene_check):
        """실제 수집 근거가 있을 때만 기존 판정기로 연결한다. 장면 확인을 추정하지 않는다."""
        require(registration['artifactRef'] == shadow.REGISTRATION and callable(scene_check),
                'missing_registration_or_scene_check')
        reg = read_json_artifact(self.store.root, registration)
        require(reg['reference'] == self.reference and reg['plan']['controllerUrl'] == self.plan['controllerUrl']
                and reg['plan']['controllerBootId'] == self.plan['controllerBootId']
                and reg['before']['proof']['cameraBoot'] == self.plan['gripperBootId'], 'registration_mismatch')
        keys = iter(('initial', 'final'))

        def read_state():
            key = next(keys)
            try:
                return self._read_state(key, scene_check)
            except BaseException as exc:
                self.store.write_json(f'after-a550/{key}-failure.json',
                                      dict(error=type(exc).__name__, snapshot=self.states[key]))
                raise

        return shadow.observe_once(self.store, registration, ring=self._open, read_state=read_state,
                                   capture_window=self._capture_window, clock=self.clock)

    def measure_once(self):
        """A 증거 없이 카메라 종료·원본 재판독·최종 상태 조회까지 포함한 시간만 잰다."""
        claim = self.store.write_json(CLAIM, dict(schema=SCHEMA, session=self.session,
                                                 plan=self.plan, reference=self.reference))
        try:
            self._open()
            self._read_state('initial')
            try:
                window = self._capture_window()
            except BaseException as exc:
                self.states['windowError'] = type(exc).__name__
                raise
            finally:
                self.states['checkAt'] = self.clock.monotonic()
                self._read_state('final')
            self.states['decidedAt'] = self.clock.monotonic()
            result = _timing(self.plan, self.states, window, self.reference)
        except BaseException as exc:
            self.store.write_json('idle-timing/failure.json', dict(claim=claim, states=self.states,
                                  error=type(exc).__name__, controlEligible=False))
            raise
        return self.store.write_json(RESULT, dict(claim=claim, states=self.states, window=window, result=result))


def _timing(plan, states, window, reference):
    _capability(states['capability'], plan)
    ring = states['ring']
    cursor = output_snapshot_cursor(ring)
    boot, proof = plan['controllerBootId'], window['proof']
    require(ring['bootId'] == proof['boot'] == boot and proof['cameraBoot'] == plan['gripperBootId']
            and ring['evidence'] == 'driver_write' and ring['clockDomain'] == 'controller_boot_millis',
            'wrong_output_source')
    start, end = (_check_state(states[k], plan, cursor, reference)['t'] for k in ('initial', 'final'))
    for key in ('before', 'after'):
        require(_off(states[key], boot, cursor, proof[key]['t']) == proof[key], 'state_mismatch')
    check, at = states['checkAt'], states['decidedAt']
    require(number(check) and number(at) and start <= proof['before']['t'] < proof['after']['t']
            <= check <= end <= at, 'clock_regressed')
    # 기존 decodeSeconds는 종료 직후 OFF 확인부터 최종 조회 전까지의 잔여 시간이다.
    if 'selection' in proof:
        opened, finished, closed = (states[k] for k in (
            'verificationStartedAt', 'verificationFinishedAt', 'captureClosedAt'))
        last = window['rows'][-1]['decidedAt']
        require(all(map(number, (opened, finished, closed))) and last <= opened <= finished <= check
                and last <= closed <= proof['after']['t'], 'clock_regressed')
    return dict(scope='stationary_timing_only', controlEligible=False, trainingEligible=False,
                evaluationEligible=False, finalCheckSeconds=end-check,
                decodeSeconds=check-proof['after']['t'], **shadow.window_freshness(window, at))


def replay(root, binding, background_rgb):
    """저장한 결과 해시와 원본 두 쌍으로 시간을 검산한다."""
    require(binding['artifactRef'] == RESULT, 'wrong_result')
    record = read_json_artifact(root, binding)
    claim = read_json_artifact(root, record['claim'])
    require(claim['schema'] == SCHEMA and record['claim']['artifactRef'] == CLAIM
            and re.fullmatch('[a-f0-9]{32}', claim['session']), 'wrong_claim')
    window = read_window(Path(root)/claim['session'], claim['plan'], record['window']['proof'],
                         claim['reference'], background_rgb)
    result = _timing(claim['plan'], record['states'], window, claim['reference'])
    require(plan_digest(window) == plan_digest(record['window']) and plan_digest(result) == plan_digest(
        record['result']), 'timing_replay_changed')
    return result

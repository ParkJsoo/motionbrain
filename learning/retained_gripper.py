"""집게 USB는 한 번만 열고, 시험별로 새 식별·영상과 전용 PTY를 발급한다."""
from contextlib import contextmanager
import re
import threading
import time
import uuid

from learning.artifacts import ArtifactStore
from learning.grasp_observation import GripperObservationSource
from learning.gripper_uart import BAUD, HEX32, GripperUart, _open, check_config, identity_fields
from learning.manual_collection_dataset import require


def verify_unsent_session(rows, history_sha256, before, after, actions):
    """첫 제안을 영상 재판단으로 보류한 경우에만 정상적인 세션 종료를 허용한다."""
    from learning.action_execution import SEQUENCE_V2, output_snapshot_cursor
    from learning.action_journal import digest
    from learning.m3_maintenance import _idle
    from learning.m3_sequence_maintenance import verified_unsent

    require(len(actions) == 1 and rows and digest(rows[:-1]) == history_sha256,
            'unsent_session_history_changed')
    boot, cursor = before['boot'], before['cursor']
    cap = before['cap']
    require(all(digest(before[k]) == digest(after[k]) for k in ('boot', 'cursor', 'ring', 'cap'))
            and cap['bootId'] == before['ring']['bootId'] == boot and cap['profile'] == SEQUENCE_V2
            and cap['active'] is False and cap['sequenceLocked'] is False and cap['stopOverrun'] is False
            and output_snapshot_cursor(before['ring']) == cursor, 'unsent_session_output_changed')
    start = _idle(before['state'], boot, cursor)
    require(_idle(after['state'], boot, cursor) > start, 'unsent_session_stale_stop')
    result = verified_unsent(rows[-1], boot)
    log = actions[0]
    reason = (log['dispatchRefresh'].get('reason') if 'dispatchRefresh' in log
              else log.get('finalAdmissionError'))
    expected = {'model_choice_changed_during_admission_refresh': 'ValueError',
                'visual_start_changed_model_hold': 'ValueError',
                'scene_unstable_before_dispatch': 'ValueError',
                'insufficient_visual_time_before_submit': 'DispatchObservationExpired',
                'dispatch_observation_expired': 'DispatchObservationExpired'}
    require(digest({k: log.get(k) for k in result}) == digest(result)
            and result['reason'] == expected.get(reason)
            and log.get('motionFeedback') == [] and log.get('observedRunningPairs') == 0
            and not any(k in log for k in ('action', 'cancelAttempted', 'plannedStopAttempted',
                                           'transitionOutputError')), 'unsent_session_not_visual_hold')


def _startup(raw):
    """포트 개방 직후의 전원 리셋과 서버 기동 후 재부팅을 구분한다."""
    ready = b'Camera HTTP server ready'
    data = raw.lower()
    require(len(raw) < 65536 and not any(marker in data for marker in (
        b'wdt', b'watchdog', b'brownout', b'panic', b'guru meditation', b'abort()',
        b'camera unavailable', b'sw_cpu_reset')), 'camera_startup_fault')
    if not raw:
        return
    prefix, _, tail = raw.partition(ready)
    require(raw.count(ready) == 1 and not tail.strip() and prefix.count(b'rst:') <= 2,
            'camera_unstable_startup')
    # 두 번째 신호는 서버 준비 전 ROM의 전원 리셋 문구 두 건이 확인될 때만 인정한다.
    if prefix.count(b'rst:') == 2:
        require(len(re.findall(rb'rst:0x1 \(POWERON_RESET\)', prefix)) == 2,
                'unclassified_camera_reset')
    for reason in re.findall(rb'Reset reason: ([^\r\n]+)', prefix):
        require(reason in (b'poweron', b'external'), 'camera_startup_fault')


def _collect(device):
    until = time.monotonic()+13
    data = bytearray()
    while time.monotonic() < until and len(data) < 65536:
        data.extend(device.read(min(65536-len(data), max(1, device.in_waiting))))
    return bytes(data)


def _healthy(status):
    boot = status['cameraBootId']
    require(isinstance(boot, str) and re.fullmatch(HEX32, boot)
            and status['wiredCapture'] is True and status['wiredBaud'] == BAUD
            and status['freshCaptureSupported'] is True and status['consecutiveCaptureFailures'] == 0
            and status['resetReason'] in ('poweron', 'external')
            and type(status['uptimeMs']) is int and status['uptimeMs'] > 0
            and (not status['requestInFlight'] or status['requestPath'] == 'status'),
            'unhealthy_retained_camera')
    return boot


class _Connection:
    def __init__(self, device, config, status, relay, boot):
        self.device, self.config, self.status, self.relay = device, config, status, relay
        self.boot, self.uptime = boot, 0
        self.last_epoch = self.last_capture = 0
        self.available = True
        self.owner = threading.current_thread()

    def _status(self, store, name):
        current = self.status(store, name)
        boot = _healthy(current)
        if self.boot is None:
            self.boot = boot
        require(boot == self.boot and current['uptimeMs'] >= self.uptime,
                'retained_camera_changed')
        self.uptime = current['uptimeMs']
        return current

    def _pair(self, store):
        # 시간 초과 시 포트는 유지하고 새 연속 두 응답만 인정한다. 촬영은 재시도하지 않는다.
        for attempt in range(2):
            try:
                first = self._status(store, f'first-{attempt}')
                last = self._status(store, f'second-{attempt}')
                require(first['uptimeMs'] < last['uptimeMs'], 'camera_status_stalled')
                return last
            except TimeoutError:
                store.write_json(f'status-timeout-{attempt}.json', dict(boot=self.boot))
                if attempt:
                    raise

    @contextmanager
    def _channel(self, store, name):
        require(not self.device.in_waiting, 'unexpected_camera_bytes')
        with self.relay(self.device, self.boot, store, name) as config:
            check_config(config, boot=self.boot)
            require('retainedPty' in config and all(config[k] == v for k, v in self.config.items()),
                    'retained_camera_binding_changed')
            yield config
        require(not self.device.in_waiting, 'unexpected_camera_bytes')

    def _probe(self, store, scene, status, config, check_active):
        # 전용 점검 영상은 정책에 전달하지 않는다. 다음 식별 요청은 새 epoch를 받는다.
        wire = GripperUart(config, self.boot)
        probe = GripperObservationSource(None, uuid.uuid4().hex, self.boot, scene,
                                        ArtifactStore(store.root/'probe'), uart=wire,
                                        max_captures=1, timeout=2.)
        try:
            if check_active is not None:
                check_active()
            probe.start(deadline=time.monotonic()+2)
            epoch = int(identity_fields(wire.identity)[1], 16)
            require(epoch > self.last_epoch, 'retained_camera_epoch_reused')
            probe.previous_capture_us = self.last_capture
            if check_active is not None:
                check_active()
            item = probe.capture(deadline=time.monotonic()+2, check_active=check_active)
            probe.verify(item)
            frame = item['frame']
            require((frame['width'], frame['height']) == (status['frameWidth'], status['frameHeight']),
                    'retained_camera_frame_changed')
            self.last_epoch, self.last_capture = epoch, probe.previous_capture_us
        finally:
            probe.close()

    @contextmanager
    def session(self, store, scene, *, check_active=None):
        """호출자가 촬영을 허용한 한 시험만 연결한다. 오류가 나면 다시 빌려주지 않는다."""
        require(self.available and threading.current_thread() is self.owner, 'retained_camera_unavailable')
        self.available = False
        status = self._pair(store)
        # pySerial은 timeout 변경 때마다 포트를 재설정한다. 점검도 PTY 안에서 처리해
        # 물리 USB의 전송 속도와 제한 시간은 첫 설정 이후 건드리지 않는다.
        with self._channel(store, 'probe-relay') as config:
            self._probe(store, scene, status, config, check_active)
        with self._channel(store, 'relay') as config:
            yield dict(gripperBootId=self.boot, gripperSerial=config)
        self._status(store, 'end')
        require(not self.device.in_waiting, 'unexpected_camera_bytes')
        require(self.device.is_open, 'retained_camera_closed')
        self.available = True


@contextmanager
def retain_camera(config, store, status, relay, *, open_device=_open):
    """현장 포트 확인 후 사용한다. status는 기한이 있는 읽기 전용 함수다."""
    check_config(config)
    require('retainedPty' not in config, 'physical_camera_required')
    before = status(store, 'before-open')
    prior = _healthy(before)
    with open_device(config['port'], baud=115200) as device:
        raw = _collect(device)
        store.write_json('camera-open.json', dict(resets=raw.count(b'rst:'),
                         ready=raw.count(b'Camera HTTP server ready'), startupHex=raw.hex()))
        _startup(raw)
        link = _Connection(device, dict(config), status, relay, None if raw else prior)
        if not raw:
            link.uptime = before['uptimeMs']
        try:
            link._pair(store)
            require(not raw or link.boot != prior, 'camera_startup_boot_unchanged')
            device.baudrate = BAUD
            require(not device.read(1), 'unexpected_camera_bytes')
            yield link
        finally:
            link.available = False

"""독립 R1/A550의 감독 수집기용 검사. 직접 ARM, RUN, 재전송하거나 후속 행동을 고르지 않는다.

호출자가 독립 재배치·새 기준·보존 펌웨어와 현장 승인을 확인한다. geometry는 기존
양안 이격 판독기, scene_clear는 매 단계의 현장 감독·비접촉·무개입 확인이다.
"""
from copy import deepcopy
from pathlib import Path
import re

import numpy as np

from learning import dual_view_capture as capture, wrist_idle_observation as idle
from learning.action_execution import output_snapshot_cursor
from learning.action_port import BoundedActionHTTP
from learning.artifacts import ArtifactStore, _decode_json, _read, read_json_artifact
from learning.device_adapter import _object
from learning.dual_view_policy import usable
from learning.grasp_observation import GripperObservationSource
from learning.supervised_collection import TimedSendCheck, make_plan, number, plan_digest, validate_plan
from learning.supervised_measurement import validate_execution
from learning.wrist_observation import COORDS, coordinates, require, verify_output, verify_raise_output
from learning.wrist_registration import WristRegistration
from learning.wrist_timer_collection import _distinct, _fresh


def r1_plan(vision, reference):
    ext = reference['external']
    return make_plan(session_id='R1-A550', capture_group='R1', split='development',
                     controller_url=vision['controllerUrl'], boot_id=vision['controllerBootId'],
                     helper_sha256=reference['helperSha256'], device_id=ext['deviceUniqueId'],
                     view_id=ext['viewConfigurationId'], pose_context='attended-open-jaw-approach',
                     joint='wrist', direction='down', percent=47, durations=[550])


def _roi(side):
    return np.asarray(side.convert('RGB').crop((480, 320, 1344, 992)).resize((216, 168)), dtype=np.int16)


def _still(side, references):
    current = _roi(side)
    change = np.maximum.reduce([np.abs(current-image) for image in references]).max(axis=2) > 35
    require(change.mean() < .01 and change.reshape(14, 12, 18, 12).mean((1, 3)).max() < .35,
            'scene_changed')


def _pose(window, reference, prior=None):
    coordinates(window, reference, 'A')
    _compare_pose(window, prior)


def _compare_pose(window, prior):
    _distinct(window)
    if prior is not None:
        _distinct(prior, window)
        for a, b in zip(prior['rows'], window['rows'], strict=True):
            require(all(abs(a['features'][key]-b['features'][key]) <= 3 for key in (*COORDS, 'gap')),
                    'pose_changed')


def _setup_history(anchor, ring, reports, plan, now):
    """등록 뒤 별도로 승인·검증된 준비 올림만 원장과 대조한다. 구동 계획을 만들지 않는다."""
    cursor, since = anchor['after']['cursor'], anchor['after']['t']
    require(ring['bootId'] == plan['controllerBootId'] and ring['evidence'] == 'driver_write'
            and ring['clockDomain'] == 'controller_boot_millis' and ring['dropped'] <= cursor,
            'incomplete_setup_history')
    for report in reports:
        p = validate_plan(report['plan'])
        pulse, = p['pulses']
        trial, = report['trials']
        require(report['planSha256'] == plan_digest(p) and report['status'] == 'completed'
                and report['errors'] == [] and report['finalIdleOffVerified'] is True
                and report['recording']['status'] in ('partial', 'completed')
                and p['controllerBootId'] == ring['bootId'] and p['split'] == 'development'
                and p['sessionId'] != plan['sessionId'] and trial['id'] == p['sessionId']+'-001'
                and pulse['joint'] == 'wrist' and pulse['direction'] == 'up'
                and trial['status'] == 'executed' and trial['offVerified'] is True
                and trial['measurementReady'] is True and since < trial['dispatchBefore']
                <= trial['dispatchAfter'] < trial['offAt'] <= trial['quietVerifiedUntil']-3
                and trial['quietVerifiedUntil'] == trial['postEnd'] <= now, 'invalid_setup')
        validate_execution(trial, pulse)
        trace = trial['outputTrace']
        wrist = [e['pwm'] for e in trace if e['motor'] == 2]
        require(all(type(e['actionOrdinal']) is int and e['actionOrdinal'] == 0 for e in trace)
                and not any(wrist[wrist.index(0)+1:]), 'unexpected_setup_output')
        offset = cursor-ring['dropped']
        require(plan_digest(ring['entries'][offset:offset+len(trace)]) == plan_digest(trace),
                'setup_output_mismatch')
        cursor, since = trace[-1]['sequence'], trial['postEnd']
        while cursor-ring['dropped'] < len(ring['entries']):
            pwm = ring['entries'][cursor-ring['dropped']]['pwm']
            if type(pwm) is not int or pwm != 0:
                break
            cursor += 1
    require(cursor == ring['dropped']+len(ring['entries']), 'changed_registration_cursor')


class R1Dispatch:
    """신규 WristObserver와 기존 수집기의 외부 녹화기 한 대를 순차 사용한다."""

    _plan = staticmethod(r1_plan)
    _start = staticmethod(_pose)
    _verify = staticmethod(verify_output)

    def __init__(self, observer, *, registration_proof, previous_boots, geometry, scene_clear):
        self.observer = observer
        self.vision, self.ref = deepcopy(observer.plan), deepcopy(observer.reference)
        self.clock, self.store = observer.clock, observer.store
        self.boot, self.cam = self.vision['controllerBootId'], self.vision['gripperBootId']
        previous_boots = tuple(previous_boots)
        require(previous_boots and all(isinstance(pair, (list, tuple)) and len(pair) == 2
                                       and all(isinstance(v, str) and re.fullmatch('[0-9a-f]{32}', v)
                                               for v in pair) for pair in previous_boots)
                and all(self.boot != b and self.cam != c for b, c in previous_boots),
                'shared_boot')
        self.anchor = _decode_json(capture.verified(Path(registration_proof), self.ref['sceneSha256']))
        q = self.anchor
        require(q['boot'] == self.boot and q['cameraBoot'] == self.cam and q['error'] is None
                and q['before']['cursor'] == q['after']['cursor'] and q['before']['t'] < q['after']['t']
                and q['after']['t'] <= self.clock.monotonic(), 'unbound_registration')
        require(callable(geometry) and callable(scene_clear), 'missing_field_checks')
        self.geometry, self.scene_clear = geometry, scene_clear
        self.registration = WristRegistration(self.ref, observer.background)
        self.policy = capture.load_policy(self.vision)
        self.plan = self._plan(self.vision, self.ref)
        self.pin = plan_digest(self.plan)
        self.stage = 'new'

    def _check_scene(self, phase):
        require(self.scene_clear(phase) is True, 'scene_not_verified')

    def _inspect(self, side, near, jpeg):
        # 교차 판독으로 복구한 좌표만으로는 구동을 허용하지 않는다.
        self.policy.observe(side, near)
        g = self.geometry(np.asarray(side.convert('RGB')), jpeg)
        require((g['sideGap'] > 2 or g['distalBottomBelowTop'] < -3 or max(g['nearSignedVertical']) < -3)
                and abs(g['nx']) <= 5 and min(g['nearMargins']) > 3, 'insufficient_clearance')
        return g

    def prepare(self, *, setup_reports=()):
        """전원 분리 또는 IDLE에서 새 사전 구간만 확인한다. 전송 권한은 부여하지 않는다."""
        require(self.stage == 'new', 'r1_already_checked')
        self.stage = 'held'
        obs = self.observer
        require(obs.plan == self.vision and obs.reference == self.ref and not obs.states, 'observer_changed')
        self._check_scene('before')
        setup_reports = list(setup_reports)
        self.store.write_json('r1/precheck.json', dict(plan=self.plan, reference=self.ref, session=obs.session,
                                                     setupReports=[plan_digest(r) for r in setup_reports]))
        try:
            ring = obs._open()
            self.cursor = obs.cursor
            _setup_history(self.anchor, ring, setup_reports, self.plan, self.clock.monotonic())
            obs._read_state('initial')
            try:
                before = obs._capture_window()
            finally:
                obs._read_state('final')
            self._start(before, self.ref)
            require(before['proof']['before']['t'] > self.anchor['after']['t']
                    and obs.reader.outputs() == ring, 'changed_idle_window')
            _, bindings, rows, frames = idle._sources(obs.folder, before['proof'])
            info = dict(folder=obs.folder, plan=self.vision, proof=before['proof'], bindings=bindings,
                        frames=frames, decoded=None)
            self.images = []
            geometry = []

            def decode(data, row):
                side, near, _ = idle._decode(data, row)
                root, binding = bindings[row['nearFrameId']]
                jpeg = capture.verified(root/'esp32-frame.jpg', binding['imageSha256'])
                geometry.append(self._inspect(side, near, jpeg))
                self.images.append(_roi(side))
                return side, near, jpeg

            pair = self.registration.observe(info, rows, decode, self.ref, obs.background)
            require(pair['raw'] == before, 'changed_precheck')
            self._start(pair['aligned'], self.ref)
            self._check_scene('review')
            self.prior = self.store.write_json('r1/before.json', dict(pair=pair, geometry=geometry,
                                                  states=obs.states, planSha256=self.pin))
        except BaseException as exc:
            self.store.write_json('r1/hold.json', dict(error=type(exc).__name__, states=obs.states))
            raise
        self.stage = 'ready'
        return deepcopy(self.prior)

    def callbacks(self, plan):
        """기존 감독 CLI의 두 콜백을 함께 전달한다. 별도의 명령·원장을 만들지 않는다."""
        require(self.stage == 'ready', 'not_ready')
        self.stage = 'held'
        require(plan_digest(validate_plan(plan)) == self.pin and plan_digest(self.plan) == self.pin,
                'changed_plan')
        self._check_scene('onsite')
        self.stage = 'bound'
        final = TimedSendCheck(self._send, lambda: (self.sent_check, self.expires))
        return dict(verify_before_run=self._guard, verify_before_send=final)

    def _off(self):
        status = self.observer._status()
        BoundedActionHTTP.verify_off_cursor(status, self.boot, self.cursor, state='ARMED')
        a, sensor = status['shoulderAngle'], status['sensor']
        require(a['sensorReady'] is True and a['sensorFresh'] is True and a['sensorConnected'] is True
                and a['active'] is False and number(a['angleDeg']) and abs(a['angleDeg']-self.ref['angleDeg']) <= 2
                and status['teleop']['deadman'] is False and status['teleop']['controlActive'] is False
                and status['baseAngle']['active'] is False and sensor['connected'] is True
                and sensor['imuOk'] is True and number(sensor['lastUpdateMs']) and 0 <= sensor['lastUpdateMs'] <= 150
                and all(sensor[k] is False for k in ('simulated', 'blocked', 'faultLatched')), 'unsafe_state')
        return dict(t=self.clock.monotonic(), cursor=self.cursor, angleDeg=a['angleDeg'])

    def _pairs(self, camera, start):
        sid = camera.host_clock_id
        source = GripperObservationSource(self.vision['gripperUrl'], sid, self.cam, self.vision['scene'],
            ArtifactStore(self.store.root/'r1/near'), timeout=1., max_captures=5, clock=self.clock)
        frames, bindings, rows = {}, {}, []
        source.start(deadline=self.clock.monotonic()+1.)
        try:
            for _ in range(5):
                camera.check()
                item = source.capture(deadline=self.clock.monotonic()+1.)
                source.verify(item)
                with camera.lock:
                    f = camera.frames[-1].copy()
                a, b = f['frameId'], item['frame']['frameId']
                require(not f['qualityFlags'] and a == f"{sid}:{f['frameIndex']}", 'invalid_side')
                if f['sourceEarliest'] <= start['t'] or a in frames:
                    continue
                binding = source._bindings[b]
                frames[a] = f
                bindings[b] = (source.store.root/binding['folder'], binding)
                rows.append(dict(frameId=a, nearFrameId=b, decidedAt=self.clock.monotonic(),
                    extClock=dict(sourceEarliest=f['sourceEarliest'], sourceLatest=f['sourceLatest'],
                                  availableAt=f['stdoutReadAt']),
                    nearClock=dict(sourceEarliest=item['sourceEarliest'], sourceLatest=item['sourceLatest'],
                                   availableAt=item['persistedAt'])))
                # 기존 감독 검사와 같은 우선 선택 여유. 최종 기한은 항상 네 원본 중 가장 이른 시각 + 690ms.
                if len(rows) >= 2 and all(usable(r, start['t'], rows[-1]['decidedAt'], .49, .69)
                                          for r in rows[-2:]):
                    break
        finally:
            source.close()
        require(len(rows) >= 2, 'missing_dispatch_pairs')
        rows = rows[-2:]
        proof = dict(before=start, after=self._off(), boot=self.boot, cameraBoot=self.cam, error=None,
                     ids=[[r['frameId'], r['nearFrameId']] for r in rows])
        info = dict(plan=self.vision, proof=proof, bindings=bindings)
        geometry = []

        def decode(data, row):
            f = frames[row['frameId']]
            root, binding = bindings[row['nearFrameId']]
            require(_decode_json(_read(camera.root, f"host-ingress/{f['frameIndex']:04d}.json")) == f
                    and _decode_json(_read(root, 'source-binding.json')) == binding, 'unbound_original')
            source.verify(binding['record'])
            side = capture.side_image(camera.root, f, self.ref['external'])
            near = capture.gripper_image(root, binding)
            jpeg = capture.verified(root/'esp32-frame.jpg', binding['imageSha256'])
            _still(side, self.images)
            geometry.append(self._inspect(side, near, jpeg))
            return side, near, jpeg

        pair = self.registration.observe(info, rows, decode, self.ref, self.observer.background)
        return (pair, geometry, [frames[row['frameId']] for row in rows],
                [bindings[row['nearFrameId']][1] for row in rows])

    def _guard(self, camera, pulse):
        require(self.stage == 'bound', 'guard_consumed')
        self.stage = 'held'
        require(plan_digest(self.plan) == self.pin and pulse == self.plan['pulses'][0]
                and camera.plan == self.plan['camera'] and camera.host_clock_id == self.plan['sessionId']
                and camera.clock is self.clock, 'wrong_dispatch_context')
        prior = read_json_artifact(self.store.root, self.prior)['pair']
        start = self._off()
        require(start['t'] > prior['raw']['proof']['after']['t'], 'precheck_clock_regressed')
        pair, geometry, frames, near = self._pairs(camera, start)
        for view in ('raw', 'aligned'):
            self._start(pair[view], self.ref, prior[view])
        self._check_scene('dispatch')
        camera_status = _object(self.observer.transport.get('camera', '/status')[0])
        require(camera_status['cameraBootId'] == self.cam and camera_status['hostname'] == 'motionbrain-cam'
                and (camera_status['frameWidth'], camera_status['frameHeight']) == (320, 240), 'camera_changed')
        final = self._off()
        window = pair['raw']
        require(final['t'] >= window['proof']['after']['t'], 'off_clock_regressed')
        expires = min(row[k]['sourceEarliest'] for row in window['rows'] for k in ('extClock', 'nearClock'))+.69
        self.dispatch = self.store.write_json('r1/dispatch.json', dict(before=self.prior, pair=pair,
            finalOff=final, camera=camera_status, expires=expires, frames=frames, near=near,
            geometry=geometry, planSha256=self.pin))
        now = self.clock.monotonic()
        for view in ('raw', 'aligned'):
            _fresh(pair[view], now)
        require(final['t'] <= now < expires, 'expired_dispatch_observation')
        self.camera, self.checked, self.expires = camera, now, expires
        self.stage = 'checked'
        return True

    def _send(self, camera, pulse):
        # RUN 의도 영속화 이후에는 촬영·저장·네트워크 대기 없이 동일 검사를 한 번만 소비한다.
        require(self.stage == 'checked', 'missing_or_consumed_guard')
        self.stage = 'held'
        camera.check()
        require(camera is self.camera and plan_digest(self.plan) == self.pin and pulse == self.plan['pulses'][0],
                'dispatch_changed')
        self.sent_check = self.clock.monotonic()
        require(self.checked <= self.sent_check < self.expires, 'expired_dispatch_observation')
        self.stage = 'consumed'
        return True

    def _verify_originals(self, decision):
        for f, binding in zip(decision['frames'], decision['near'], strict=True):
            side = self.camera.root
            near = self.store.root/'r1/near'/binding['folder']
            require(_decode_json(_read(side, f"host-ingress/{f['frameIndex']:04d}.json")) == f
                    and _decode_json(_read(near, 'source-binding.json')) == binding, 'changed_binding')
            capture.verified(side/f['imageFile'], f['imageSha256'])
            capture.verified(side/f['metadataFile'], f['metadataSha256'])
            capture.verified(near/'esp32-frame.jpg', binding['imageSha256'])
            capture.verified(near/'esp32-frame.json', binding['metadataSha256'])

    def verify_result(self, ring, post_observer, after):
        """종료 증거·실제 전송 시각·3초 정지·새 사후 원본을 기존 평가와 대조한다."""
        require(self.stage == 'consumed', 'not_dispatched')
        self.stage = 'closed'
        decision = read_json_artifact(self.store.root, self.dispatch)
        prior = read_json_artifact(self.store.root, decision['before'])['pair']['raw']
        report = _decode_json(_read(self.camera.root.parent, 'report.json'))
        intent = _decode_json(_read(self.camera.root.parent, 'trial-001-intent.json'))
        recording = report['recording']
        trial, = report['trials']
        require(report['planSha256'] == self.pin and report['status'] == 'completed' and not report['errors']
                and report['finalIdleOffVerified'] is True and 'monitorTimingPolicy' not in trial
                and 'deviceGoalGuard' not in trial and self.sent_check <= trial['dispatchBefore'] < decision['expires']
                and not recording['reason'] and recording['terminalStatus'] in ('partial', 'completed')
                and recording['clockBridge']['hostClockId'] == self.plan['sessionId']
                and recording['recordedFrames'] == len(recording['frames'])
                and all(recording['frames'][f['frameIndex']] == f for f in decision['frames']), 'unverified_run')
        require(_decode_json(_read(self.camera.root, 'host-ingress/recording-summary.json')) == recording,
                'changed_recording')
        self._verify_originals(decision)
        states = post_observer.states
        cursor = output_snapshot_cursor(ring)
        require(post_observer.plan == self.vision and post_observer.reference == self.ref
                and post_observer.clock is self.clock and plan_digest(states['ring']) == plan_digest(ring)
                and cursor == post_observer.cursor and all(
                    idle._off(states[key], self.boot, cursor, states[key+'At']) == after['proof'][key]
                    for key in ('before', 'after')), 'changed_post_state')
        for obs, window in ((self.observer, prior), (post_observer, after)):
            require(idle.read_window(obs.folder, self.vision, window['proof'], self.ref,
                                     self.observer.background) == window, 'changed_window')
        _fresh(decision['pair']['raw'], trial['dispatchBefore'])
        _distinct(prior, after)
        _distinct(decision['pair']['raw'], after)
        coordinates(after, self.ref)
        self._check_scene('after')
        self._verify(dict(plan=self.plan, report=report, intent=intent, ring=ring, before=prior, after=after,
                          sceneVerified=True, intervention=False))
        self.store.write_json('r1/after.json', dict(dispatch=self.dispatch, states=states, window=after,
                                                  session=post_observer.session, planSha256=self.pin))


class AStartRaise(R1Dispatch):
    """등록 시 두 쌍 모두 sy +7px인 배치에서 최초 준비 올림 한 번만 검사한다."""

    _verify = staticmethod(verify_raise_output)

    @staticmethod
    def _plan(vision, reference):
        ext = reference['external']
        return make_plan(session_id='A-start-raise-01', capture_group='A-start-setup', split='development',
                         controller_url=vision['controllerUrl'], boot_id=vision['controllerBootId'],
                         helper_sha256=reference['helperSha256'], device_id=ext['deviceUniqueId'],
                         view_id=ext['viewConfigurationId'], pose_context='attended-open-jaw-approach',
                         joint='wrist', direction='up', percent=47, durations=[740])

    def __init__(self, observer, *, registration_proof, **kwargs):
        super().__init__(observer, registration_proof=registration_proof, **kwargs)
        proof = self.anchor
        folder = Path(registration_proof).parent/proof['ids'][0][0].rsplit(':', 1)[0]
        self.reviewed = idle.read_window(folder, self.vision, proof, self.ref, observer.background)
        require(proof['after']['cursor'] == 5 and all(r['features']['sy'] == 7 for r in self.reviewed['rows']),
                'wrong_raise_origin')
        _distinct(self.reviewed)
        _, bindings, rows, frames = idle._sources(folder, proof)
        info = dict(folder=folder, plan=self.vision, proof=proof, bindings=bindings, frames=frames, decoded=None)
        self.reviewed_images = [_roi(idle._decode(info, r)[0]) for r in rows]

    def prepare(self):
        return super().prepare()

    def _inspect(self, side, near, jpeg):
        _still(side, self.reviewed_images)
        g = super()._inspect(side, near, jpeg)
        require(g['sideGap'] >= 15, 'raise_clearance')
        return g

    def _start(self, window, reference, prior=None):
        coordinates(window, reference)
        _compare_pose(window, self.reviewed)
        if prior is not None:
            _compare_pose(window, prior)
        require(window['proof']['before']['cursor'] == self.anchor['after']['cursor'], 'changed_raise_cursor')
        for row in window['rows']:
            f = row['features']
            require(0 <= f['sy'] <= 15 and abs(f['nx']) <= 5 and 125 <= f['gap'] <= 140
                    and min(f['leftMargin'], f['rightMargin']) > 3
                    and f['sx']-f['sideBox'][2]/2 >= 15, 'wrong_raise_pose')

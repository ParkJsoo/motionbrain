"""가상 제어기의 A550 단발과 두 번째 명령 없는 정지 관측 통합 시험."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from learning import wrist_after_a550 as shadow
from learning.artifacts import ArtifactStore, StorageError, read_json_artifact
from learning.supervised_collection import SupervisedCollection, make_plan, plan_digest
from learning.supervised_transport import SequencePort, WRIST_DEADLINE_POLICY
from learning.wrist_evaluation import TRAIN_END, freeze
from tests.test_supervised_collection import Camera
from tests.test_supervised_transport import Clock, Controller
from tests.test_wrist_evaluation import example, reference


class AfterA550Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ref = reference()
        cls.history = [example(i, cls.ref) for i in range(TRAIN_END)]
        cls.model = freeze(cls.ref, cls.history, at=200.)

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        offline = patch('socket.socket.connect', side_effect=AssertionError('offline only'))
        offline.start()
        self.addCleanup(offline.stop)
        self.root = Path(tmp.name)
        self.clock = Clock()
        self.clock.now = 300.
        self.device = Controller(self.clock)
        self.device.boot = 'a'*32
        self.plan = make_plan(session_id='R1-A550', capture_group='R1', split='development',
            controller_url='http://127.0.0.1:9000', boot_id=self.device.boot,
            helper_sha256=self.ref['helperSha256'], device_id=self.ref['external']['deviceUniqueId'],
            view_id=self.ref['external']['viewConfigurationId'], pose_context='attended-open-jaw-approach',
            joint='wrist', direction='down', percent=47, durations=[550])
        self.store = ArtifactStore(self.root/'run')
        self.camera = Camera(self.clock)
        self.port = SequencePort(self.plan['controllerUrl'], 'test-only', self.device.boot,
                                 self.store, clock=self.clock)
        self.port.opener = self.device
        self.before = self.window(first=True)
        self.setup = dict(plan=self.plan, before=self.before, reference=self.ref, episode='new-placement',
                          frozen=self.model, model_sha256=plan_digest(self.model), training_reference=self.ref,
                          training_records=self.history, clock=self.clock)
        self.calls = []

    def window(self, first=False, ny=30.):
        start = self.clock.monotonic()
        cursor = self.device.entries[-1]['sequence']
        w = deepcopy(self.history[0]['before'])
        for j, row in enumerate(w['rows'], 1):
            ids = [f'new-{int(first)}:{j}', f'newcam:{j if first else j+2}']
            stamp = start+.1*j
            row.update(frameIds=ids, hashes=[sha256(x.encode()).hexdigest() for x in ids],
                       decidedAt=stamp+.03)
            for key in ('extClock', 'nearClock'):
                row[key] = dict(sourceEarliest=stamp, sourceLatest=stamp+.01, availableAt=stamp+.02)
            row['features'].update(sx=53, sy=-35 if first else -16, ny=ny)
        self.clock.sleep(.25)
        proof = w['proof']
        proof.update(boot=self.device.boot, cameraBoot='newcam', ids=[r['frameIds'][:] for r in w['rows']])
        proof['before'].update(t=start, cursor=cursor)
        proof['after'].update(t=self.clock.now, cursor=cursor)
        return w

    def collect(self, *, lost_stop=False):
        self.registration = shadow.register(self.store, **self.setup)
        self.device.fail_stop = lost_stop
        def check(*_):
            return self.device.state == 'ARMED' and not any(self.device.speeds.values())
        self.block = SupervisedCollection(self.plan, self.camera, self.port, self.store,
            clock=self.clock, verify_before_run=check, verify_before_send=check)
        self.report = self.block.run(plan_digest(self.plan))
        self.ring = dict(bootId=self.device.boot, entries=deepcopy(self.device.entries), dropped=0,
                         evidence='driver_write', clockDomain='controller_boot_millis')
        self.sent = deepcopy(self.device.requests)
        self.assertEqual(self.sent.count(('/sequence', {'action': 'run'})), 1)

    def state(self):
        self.calls.append('idle')
        self.clock.sleep(.01)
        status = self.device.status()
        cursor = self.device.entries[-1]['sequence']
        status.update(schemaVersion='collection.v1', outputProof=dict(schemaVersion='driver_cursor.v1',
                      bootId=self.device.boot, sequenceBefore=cursor, sequenceAfter=cursor, stable=True))
        return dict(status=status, sampledAt=self.clock.monotonic(), cameraBoot='newcam',
                    intervention=False, sceneVerified=True)

    def capture(self):
        self.calls.append('capture')
        return self.window()

    def assess(self, **changes):
        args = dict(ring=self.ring, read_state=self.state, capture_window=self.capture, clock=self.clock)
        self.receipt = shadow.observe_once(self.store, self.registration, **dict(args, **changes))
        result = shadow.replay(self.store.root, self.receipt)
        self.assertEqual(result, read_json_artifact(self.store.root, self.receipt)['result'])
        self.assertEqual(self.device.requests, self.sent)
        for key in ('controlEligible', 'trainingEligible', 'evaluationEligible'):
            self.assertIs(result[key], False)
        return result

    def test_one_real_collector_with_fake_http_and_no_followup_send(self):
        self.collect()
        result = self.assess()
        self.assertEqual(result['decision'], 'candidate', result)
        self.assertEqual(self.calls, ['idle', 'capture', 'idle'])
        self.assertEqual(result['votes']['commandMean']['upperNy'], 36.)
        self.assertEqual(result['votes']['heightAndCommand']['upperNy'], 40.)
        self.assertAlmostEqual(max(result['ageSeconds']), .16)
        with self.assertRaises(StorageError):
            self.assess()
        with self.assertRaisesRegex(ValueError, 'one_use'):
            self.block.run(plan_digest(self.plan))
        self.assertEqual(self.calls, ['idle', 'capture', 'idle'])
        self.assertEqual(self.device.requests, self.sent)

    def test_per_frame_limit_and_disagreement(self):
        self.collect()
        def one_high():
            w = self.window(ny=34.)
            w['rows'][1]['features']['ny'] += .01
            return w
        result = self.assess(capture_window=one_high)
        self.assertEqual(result['decision'], 'hold')
        self.assertTrue(result['votes']['commandMean']['candidate'])
        self.assertFalse(result['votes']['heightAndCommand']['candidate'])
        self.assertAlmostEqual(result['votes']['heightAndCommand']['upperNy'], 44.01)

    def test_both_on_limit(self):
        self.collect()
        result = self.assess(capture_window=lambda: self.window(ny=34.))
        self.assertEqual(result['decision'], 'candidate')
        self.assertEqual(result['votes']['heightAndCommand']['upperNy'], 44.)

    def test_final_off_delay_expires_older_pair(self):
        self.collect()
        def slow():
            if self.calls:
                self.clock.sleep(.531)
            return self.state()
        result = self.assess(read_state=slow)
        self.assertEqual(result['reason'], 'expired_at_decision')
        self.assertEqual(result['decision'], 'hold')
        self.assertAlmostEqual(result['ageSeconds'][0], .691)
        self.assertAlmostEqual(result['ageSeconds'][1], .591)
        self.assertNotIn('votes', result)

    def test_first_exposure_and_prediction_cost_count(self):
        self.collect()
        predict = shadow._predict
        def delayed(*args):
            self.clock.sleep(.529)
            return predict(*args)
        with patch.object(shadow, '_predict', delayed):
            result = self.assess()
        self.assertEqual(result['decision'], 'candidate')
        self.assertAlmostEqual(result['ageSeconds'][0], .689)
        self.assertEqual(shadow.replay(self.store.root, self.receipt), result)

    def test_no_images_on_failed_collection(self):
        self.collect(lost_stop=True)
        self.assertEqual(self.report['status'], 'failed')
        self.assertEqual(self.assess()['reason'], 'failed_or_changed_collection')
        self.assertEqual(self.calls, [])

    def test_collection_missing_is_consumed(self):
        self.registration = shadow.register(self.store, **self.setup)
        self.sent, self.ring = [], None
        self.assertEqual(self.assess()['decision'], 'hold')
        with self.assertRaises(StorageError):
            self.assess()
        self.assertEqual(self.calls, [])

    def test_registration_provenance(self):
        cases = [
            dict(episode=self.history[0]['episode']),
            dict(model_sha256='0'*64), dict(training_records=self.history[:-1]),
            dict(plan=dict(self.plan, split='validation')), dict(plan=dict(self.plan, split='test')),
            dict(plan=dict(self.plan, pulses=self.plan['pulses']*2)),
            dict(plan=dict(self.plan, pulses=[dict(shadow.PULSE, durationMs=600)])),
            dict(reference=dict(self.ref, firmwareSha256='a'*64)),
        ]
        for changes in cases:
            with self.subTest(fields=list(changes)), self.assertRaises(ValueError):
                shadow.register(self.store, **dict(self.setup, **changes))
        self.assertEqual(self.device.requests, [])

    def test_interruption_after_claim_cannot_restart(self):
        self.collect()
        def interrupt():
            raise KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.assess(capture_window=interrupt)
        self.assertEqual(self.calls, ['idle', 'idle'])
        with self.assertRaises(StorageError):
            self.assess()
        self.assertEqual(self.sent, self.device.requests)

    def test_damaged_original_and_forged_verdict(self):
        self.collect()
        self.assess()
        record = read_json_artifact(self.store.root, self.receipt)
        record['result']['decision'] = 'hold'
        changed = self.store.root/shadow.RESULT
        changed.write_text(json.dumps(record))
        with self.assertRaises(StorageError):
            shadow.replay(self.store.root, self.receipt)
        updated = shadow.describe_artifact(self.store.root, shadow.RESULT)
        with self.assertRaisesRegex(ValueError, 'decision_mismatch'):
            shadow.replay(self.store.root, updated)
        (self.store.root/'report.json').write_text('{}')
        with self.assertRaises(StorageError):
            shadow.replay(self.store.root, updated)

    def test_failure_cases_are_not_candidates(self):
        self.collect()
        # 동일 수집의 사본에 서로 독립적인 결함을 주입한다. 수집이나 원본 판정을 반복하지 않는다.
        source = self.store.root
        for fault in ('camera_loss', 'reboot', 'wrong_height', 'repeat', 'wrong_cursor', 'skew',
                      'invalid_time', 'changed_background', 'intervention', 'motor', 'sequence',
                      'scene', 'journal', 'timing_policy', 'last_check_lost', 'prior_window',
                      'extra_write', 'duplicate_write', 'dropped', 'stale_idle'):
            with self.subTest(fault=fault):
                self.store = ArtifactStore(self.root/fault)
                for name in (shadow.REGISTRATION, 'report.json', 'trial-001-intent.json'):
                    data = json.loads((source/name).read_bytes())
                    if fault == 'timing_policy' and name == 'report.json':
                        data['trials'][0]['monitorTimingPolicy'] = WRIST_DEADLINE_POLICY
                    self.store.write_json(name, data)
                self.calls.clear()
                ring = deepcopy(self.ring)
                if fault == 'journal':
                    ring['entries'][5]['pwm'] += 1
                if fault in ('extra_write', 'duplicate_write'):
                    ring['entries'].insert(-5, dict(ring['entries'][5],
                                                    sequence=999 if fault == 'extra_write' else 5))
                if fault == 'dropped':
                    ring['dropped'] = 999

                def capture():
                    if fault == 'camera_loss':
                        raise TimeoutError('not stored')
                    if fault == 'prior_window':
                        return self.before
                    w = self.capture()
                    row = w['rows'][0]
                    if fault == 'wrong_height':
                        row['features']['sy'] = -21
                    if fault == 'repeat':
                        row['hashes'][0] = self.history[0]['before']['rows'][0]['hashes'][0]
                    if fault == 'wrong_cursor':
                        w['proof']['before']['cursor'] += 1
                    if fault == 'skew':
                        row['nearClock']['sourceLatest'] += .7
                    if fault == 'invalid_time':
                        row['extClock']['availableAt'] = float('nan')
                    if fault == 'changed_background':
                        row['background'][0][0] = .81
                    return w

                def snapshot():
                    data = self.state()
                    if len(self.calls) == 1:
                        if fault == 'scene':
                            data['sceneVerified'] = False
                        return data
                    if fault == 'last_check_lost':
                        raise TimeoutError
                    if fault == 'stale_idle':
                        data['sampledAt'] -= 1.
                    if fault == 'intervention':
                        data['intervention'] = True
                    if fault == 'reboot':
                        data['cameraBoot'] = 'changed'
                    if fault == 'motor':
                        data['status']['motors']['M5']['speed'] = 1
                    if fault == 'sequence':
                        data['status']['outputProof']['sequenceAfter'] += 1
                    return data
                result = self.assess(ring=ring, capture_window=capture, read_state=snapshot)
                self.assertEqual(result['decision'], 'hold', fault)
                if fault in ('extra_write', 'duplicate_write', 'dropped'):
                    self.assertEqual(result['reason'], 'output_snapshot_interval_unverified')
                    self.assertEqual(self.calls, [])
                elif fault == 'timing_policy':
                    self.assertEqual(result['reason'], 'not_default_host_trial')
                    self.assertEqual(self.calls, [])
                elif fault == 'scene':
                    self.assertEqual(self.calls, ['idle'])
                else:
                    self.assertEqual(self.calls.count('idle'), 2)

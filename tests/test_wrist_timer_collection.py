"""실제 MCU 타이머와 드라이버의 네이티브 출력을 호스트 원장과 양안 수집기에 연결한다."""
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock
from urllib.parse import parse_qs

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.action_port import BoundedActionHTTP
from learning.artifacts import ArtifactStore, StorageError, read_json_artifact
from learning.wrist_timer_collection import PROFILE, collect_once, measure, timing, wrist_request
from tests.test_action_execution import FakeClock
from tests.test_action_port import status
from tests.test_bounded_service_native import NativeServiceFixture
from tests.test_wrist_evaluation import example, reference


class WristTimerTests(NativeServiceFixture, unittest.TestCase):
    variants = ('dual',)

    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.clock = FakeClock()
        self.ref = reference()
        self.posts = []
        self.windows = []
        self.off_checks = []
        self.scene = lambda phase, window: True
        self.feedback = lambda request, now: 'continue'
        self.load('550')

    def load(self, case):
        caps, record, log = self.run_case('wrist-' + case, 'dual')
        self.record, self.ring = record, log
        self.request = wrist_request(record['bootId'], record['commandId'], record['durationMs'])
        self.port = BoundedActionHTTP('http://offline.invalid', clock=self.clock, writes_enabled=True,
                                     required_profile=PROFILE, total_deadline=True, allow_rolled_history=True,
                                     token_provider=lambda: 'test-only')
        self.port.reader.capability = Mock(return_value=caps)
        self.port.reader.status = Mock(return_value=status())
        self.port.reader.lookup_action = Mock(side_effect=self.lookup)
        self.port.reader.outputs = Mock(side_effect=self.outputs)
        self.port.transport.get = self.off_status
        self.port._post = self.post
        self.baseline = [e for e in log['entries'] if not e['actionOrdinal']]

    def post(self, req):
        self.posts.append(req.selector)
        self.assertEqual(req.selector, '/actions')
        values = parse_qs(req.data.decode())
        self.assertEqual(values, {k: [str(v)] for k, v in self.request.items()})
        self.assertTrue((self.store.root/'before.json').exists())
        running = dict(self.record, state='running', reason='none', outputOff=False,
                       endedAtMs=0, elapsedMs=0, overrunMs=0)
        return dict(code='accepted', accepted=True, record=running)

    def lookup(self, request, **kwargs):
        self.clock.sleep(self.record['elapsedMs']/1000)
        return dict(lookupStatus='matched_record', record=deepcopy(self.record))

    def outputs(self):
        return deepcopy(self.ring if self.posts else dict(self.ring, entries=self.baseline))

    def off_status(self, host, path):
        self.assertEqual((host, path), ('controller', '/collection_status'))
        cursor = self.outputs()['entries'][-1]['sequence']
        self.off_checks.append((cursor, self.clock.now))
        proof = dict(schemaVersion='driver_cursor.v1', bootId=self.record['bootId'], stable=True,
                     sequenceBefore=cursor, sequenceAfter=cursor)
        return dict(status=200, json=dict(schemaVersion='collection.v1', state='ARMED', motorEnabled=False,
                                          motors=status()['motors'], outputProof=proof)), None

    def capture(self, phase, cursor):
        self.windows.append(phase)
        w = example(1, self.ref)[phase]
        proof = w['proof']
        shift = self.clock.now - proof['before']['t']
        proof['boot'] = self.request['bootId']
        for side in ('before', 'after'):
            proof[side]['t'] += shift
            proof[side]['cursor'] = cursor
        for row in w['rows']:
            row['features'].update(sx=55, sy=-18 if phase=='before' else -3, ny=39 if phase=='before' else 45)
            row['decidedAt'] += shift
            for key in ('extClock', 'nearClock'):
                row[key] = {k: v+shift for k, v in row[key].items()}
        self.clock.now = proof['after']['t']
        return w

    def collect(self, name='sample'):
        self.store = ArtifactStore(self.root/name)
        limits = ActionLimits(motor=2, max_duration_ms=600, max_pwm=119, max_percent=0,
                              min_degrees=0, max_degrees=0)
        executor = BoundedActionExecutor(self.root/'actions.sqlite', self.port, limits, clock=self.clock)
        try:
            return collect_once(executor, self.store, confirmed_request=self.request, reference=self.ref,
                                capture_window=self.capture, scene_clear=self.scene, motion_feedback=self.feedback)
        finally:
            executor.close()

    def test_both_durations_from_native_driver_to_stored_sample(self):
        for ms in (550, 600):
            with self.subTest(ms=ms):
                self.load(str(ms))
                self.posts.clear()
                self.root = self.root/str(ms)
                self.root.mkdir()
                report = self.collect()
                self.assertEqual(self.posts, ['/actions'])
                self.assertTrue(report['measurementReady'])
                self.assertFalse(report['trainingEligible'])
                self.assertEqual(report['delta'], [0, 15, 0, 6])
                self.assertEqual(report['timing']['cutoffMs'], ms)
                self.assertEqual(report['timing']['driverMs'], ms-1)
                self.assertEqual(report['timing']['terminal'], 'completed')
                self.assertEqual(report['timing']['absPwmMs'], {550:32890, 600:38831}[ms])
                self.assertGreaterEqual(self.off_checks[-2][1]-self.off_checks[-3][1], 3)
                for key in ('before', 'after', 'execution', 'ring'):
                    self.assertTrue(read_json_artifact(self.store.root, report[key]))
                self.assertEqual(report, json.loads((self.store.root/'report.json').read_text()))

    def test_deadline_zero_does_not_override_late_completion(self):
        self.load('late')
        r = self.collect()
        self.assertEqual((r['timing']['cutoffMs'], r['timing']['terminalMs']), (550, 570))
        self.assertEqual(r['timing']['terminal'], 'timed_out')
        self.assertFalse(r['measurementReady'])
        self.assertEqual(self.windows, ['before'])

    def test_stalled_loop_is_cancelled_even_if_terminal_arrives_at_deadline(self):
        self.load('stalled')
        r = self.collect()
        self.assertEqual(r['timing']['terminal'], 'cancelled')
        self.assertEqual(r['timing']['cutoffMs'], 249)
        self.assertEqual(r['timing']['terminalMs'], 600)
        self.assertFalse(r['measurementReady'])

    def test_no_replay_across_restart(self):
        self.collect()
        with self.assertRaisesRegex(ValueError, 'already_used'):
            self.collect('duplicate')
        self.assertEqual(self.posts, ['/actions'])

    def test_unknown_blocks_next_id_and_cancel_is_not_repeated(self):
        self.port._post = Mock(side_effect=TimeoutError('lost'))
        r = self.collect()
        self.assertEqual(r['status'], 'outcome_unknown')
        self.assertEqual([c.args[0].selector for c in self.port._post.call_args_list], ['/actions', '/actions/cancel'])
        self.request['commandId'] = 'another'
        self.assertEqual(self.collect('second')['status'], 'not_sent')
        self.assertEqual(self.port._post.call_count, 2)

    def test_rejects_other_commands(self):
        for key, value in [('pwm', 119), ('pwm', -120), ('durationMs', 650), ('motor', 3)]:
            self.request = dict(wrist_request(self.record['bootId'], 'bad', 550), **{key:value})
            with self.assertRaises(ValueError):
                self.collect(key+str(value))
        self.assertFalse(self.posts)

    def test_no_dispatch_if_scene_changes(self):
        self.scene = lambda *args: False
        self.assertEqual(self.collect()['status'], 'not_sent')
        self.assertFalse(self.posts)

    def test_stale_after_persistence_and_cursor_recheck(self):
        def pause(*args):
            self.clock.sleep(.35)  # 첫 관측만 만료
            return True
        self.scene = pause
        self.assertEqual(self.collect()['status'], 'not_sent')
        self.assertFalse(self.posts)

    def test_reused_image_with_different_id_blocks_submit(self):
        capture = self.capture
        def duplicate(phase, cursor):
            window = capture(phase, cursor)
            first, second = window['rows']
            second['hashes'][0] = first['hashes'][0]
            return window
        self.capture = duplicate
        self.assertEqual(self.collect()['status'], 'not_sent')
        self.assertFalse(self.posts)

    def test_wrong_firmware_or_insufficient_clearance_blocks_submit(self):
        self.port.reader.capability.return_value['profile'] = 'other'
        self.assertEqual(self.collect()['status'], 'not_sent')
        self.assertFalse(self.windows)
        self.load('600')
        self.request['commandId'] = 'different'
        capture = self.capture
        def unsafe(phase, cursor):
            window = capture(phase, cursor)
            for row in window['rows']:
                row['features']['sx'] = 27
            return window
        self.capture = unsafe
        self.assertEqual(self.collect('unsafe')['status'], 'not_sent')
        self.assertFalse(self.posts)

    def test_lost_visual_cancel_is_not_retried(self):
        def post(req):
            if req.selector == '/actions':
                return self.post(req)
            self.posts.append(req.selector)
            raise TimeoutError('cancel lost')
        self.port._post = post
        self.feedback = lambda *_: 'cancel'
        report = self.collect()
        self.assertEqual(report['status'], 'outcome_unknown')
        self.assertEqual(self.posts, ['/actions', '/actions/cancel'])
        self.assertFalse(report['measurementReady'])

    def test_archive_replay_checks_bytes_clock_and_reference(self):
        report = self.collect()
        root = self.store.root
        self.assertEqual(measure(root, report, self.ref)['delta'], report['delta'])
        with self.assertRaisesRegex(ValueError, 'host_order'):
            measure(root, dict(report, quietStart=report['quietEnd']-2), self.ref)
        with self.assertRaisesRegex(ValueError, 'collection_context'):
            measure(root, report, dict(self.ref, angleDeg=201))
        (root/'ring.json').write_text('{}')
        with self.assertRaises(StorageError):
            measure(root, report, self.ref)

    def test_replay_rejects_excluded_or_failed_report_even_with_intact_artifacts(self):
        report = self.collect()
        for change in (dict(status='excluded'), dict(measurementReady=False), dict(failureType='StorageError')):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'measurement_not_ready'):
                measure(self.store.root, dict(report, **change), self.ref)

    def test_timer_cutoff_is_distinct_from_stop_all(self):
        report = self.collect()
        root = self.store.root
        baseline = read_json_artifact(root, report['before'])['baseline']
        for extra in (False, True):
            action = read_json_artifact(root, report['execution'])['action']
            ring = deepcopy(self.ring)
            entries = ring['entries']
            if extra:
                entries.insert(-5, deepcopy(entries[-6]))
            else:
                entries.pop(-6)
            for i, edge in enumerate(entries, 1):
                edge['sequence'] = i
            action['outputLog']['entries'] = entries[len(self.baseline):]
            action['outputSequenceBounds']['last'] = len(entries)
            with self.assertRaisesRegex(ValueError, 'timer_cutoff'):
                timing(self.request, action, baseline, ring)

    def test_rejects_invalid_post_window(self):
        capture = self.capture
        def replay(phase, cursor):
            w = capture(phase, cursor)
            if phase == 'after':
                w['proof']['before']['cursor'] += 1
            return w
        self.capture = replay
        with self.assertRaisesRegex(ValueError, 'unbound_window'):
            self.collect()
        self.assertFalse(json.loads((self.store.root/'report.json').read_text())['measurementReady'])

    def test_rejects_extra_or_invalid_writes_even_when_repeated_in_both_logs(self):
        report = self.collect()
        root = self.store.root
        baseline = read_json_artifact(root, report['before'])['baseline']
        original = read_json_artifact(root, report['execution'])['action']
        for i, change in [(0,dict(pwm=10)), (1,dict(pwm=-119)), (1,dict(sequence=100)),
                          (1,dict(actionOrdinal=0)), (-1,dict(motor=2)), (-2,dict(pwm=-5,motor=2))]:
            ring, action = deepcopy(self.ring), deepcopy(original)
            action['outputLog']['entries'][i].update(change)
            ring['entries'][i if i<0 else len(self.baseline)+i].update(change)
            with self.assertRaises(ValueError):
                timing(self.request, action, baseline, ring)

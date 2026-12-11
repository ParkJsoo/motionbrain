"""종료 비교용 빌드와 계측 빌드의 모든 출력 이벤트 및 원장 대조."""
from copy import deepcopy
import unittest

from learning.action_execution import selected_output_window
from learning.wrist_stage_trace import analyze, PROFILE
from learning.wrist_timer_collection import wrist_request
from tests.test_bounded_service_native import NativeServiceFixture, ROOT


class WristStageTraceTests(NativeServiceFixture, unittest.TestCase):
    variants = ('wrist_finish', 'wrist_trace')

    def pair(self, case):
        old_cap, old_record, old_ring = self.run_case(case, 'wrist_finish')
        cap, record, ring, trace = self.run_case(case, 'wrist_trace')
        self.assertEqual(old_cap['profile'], 'wrist_finish_probe_v1')
        self.assertEqual(cap, dict(old_cap, profile=PROFILE))
        self.assertEqual((record, ring), (old_record, old_ring))
        return record, ring, trace

    def inputs(self, case):
        rec, ring, trace = self.pair(case)
        req = wrist_request(rec['bootId'], rec['commandId'], rec['durationMs'])
        log = selected_output_window(ring, rec, 5, 0)
        action = dict(request=req, record=rec, outputLog=log,
                      outputSequenceBounds=dict(first=6, last=log['entries'][-1]['sequence']))
        return trace, action, dict(verifiedOffSequence=5, dropped=0), ring

    def test_bench_schedules_match_output_and_distinguish_decision_from_write(self):
        first = analyze(*self.inputs('finish-blocked'))
        self.assertEqual((first['timing']['absPwmMs'], first['timing']['terminalMs']), (28620, 554))
        self.assertEqual(first['cutoff']['cutoffToEndMs'], 4)
        self.assertEqual(first['writeIntervalsMs'], first['decisionIntervalsMs'])
        trace, *args = self.inputs('trace-bench')
        second = analyze(trace, *args)
        self.assertEqual(second['decisionIntervalsMs'], [90, 71, 50, 50, 69, 51, 52, 56])
        self.assertEqual(second['writeIntervalsMs'], [90, 71, 51, 49, 69, 51, 52, 56])
        self.assertEqual(second['timing']['absPwmMs'], 22690)
        self.assertEqual(second['timing']['firstPwmMs'], 37)
        self.assertFalse(second['timing']['validPulse'])
        self.assertEqual(second['windows'][0]['stageUs']['http'], 20250)
        self.assertEqual(second['windows'][0]['stageUs']['shoulderSensor'], 10000)
        self.assertEqual(second['windows'][1]['overdueUs']['http'], 40000)
        self.assertEqual(second['windows'][3]['decisionToLogUs'], 1000)
        self.assertEqual(second['cutoff']['source'], 'timer')
        self.assertEqual(second['cutoff']['lockWaitUs'], 1000)
        self.assertEqual(second['cutoff']['cutoffToStopEntryUs'], 3000)
        self.assertEqual(second['cutoff']['cutoffToEndMs'], 4)
        self.assertEqual(second['stopToEndUs'], 1000)
        self.assertEqual(trace['offMs'], [554, 555, 555, 555, 555])
        self.assertEqual(trace['lastCheckFrom'], 'safety')
        self.assertEqual(second['afterDeadlineUs']['http'], 3000)
        self.assertEqual(second['afterDeadlineUs']['stop'], 1000)

    def test_timer_service_driver_and_cancellation_are_separate(self):
        for case, source in [('trace-service', 'service'), ('trace-driver', 'driver'),
                             ('finish-stall', 'timer'), ('finish-cancel', None)]:
            with self.subTest(case=case):
                d = analyze(*self.inputs(case))
                self.assertEqual(d['cutoff'] and d['cutoff']['source'], source)
                if source:
                    self.assertEqual(d['cutoff']['stalled'], case == 'finish-stall')
                self.assertEqual(d['timing']['validPulse'], case == 'trace-service')

    def test_expired_lease_between_service_and_completion_stays_invalid(self):
        trace, *args = self.inputs('trace-preempt')
        d = analyze(trace, *args)
        self.assertEqual(trace['lastCheckUs'], 390000)
        self.assertTrue(d['cutoff']['stalled'])
        self.assertEqual(d['cutoff']['source'], 'timer')
        self.assertEqual((d['timing']['cutoffMs'], d['timing']['terminalMs']), (540, 551))
        self.assertEqual(d['timing']['terminal'], 'timed_out')
        self.assertFalse(d['timing']['validPulse'])
        trace['cutoff']['source'] = 'driver'
        with self.assertRaises(ValueError):
            analyze(trace, *args)
        driver = analyze(*self.inputs('trace-preempt-driver'))
        self.assertEqual(driver['cutoff']['source'], 'driver')
        self.assertTrue(driver['cutoff']['stalled'])
        self.assertFalse(driver['timing']['validPulse'])

    def test_same_journal_with_and_without_tracing(self):
        for case in ('wrist-550', 'wrist-600', 'wrist-late', 'wrist-stalled', 'finish-wrap',
                     'finish-slow-stop', 'finish-late-cut', 'finish-pending', 'finish-deadman',
                     'finish-fault', 'finish-manual', 'finish-regular-fault', 'ramp-fault',
                     'ramp-cancel', 'ramp-stall', *('finish-phase-' + str(i) for i in range(8))):
            with self.subTest(case=case):
                trace, *args = self.inputs(case)
                d = analyze(trace, *args)
                self.assertFalse(d['controlEligible'] or d['trainingEligible'])
                if case == 'wrist-600':
                    self.assertEqual(len(trace['steps']), 12)
                    self.assertTrue(d['timing']['validPulse'])

    def test_ambiguous_or_overflowed_trace_is_not_published(self):
        for case in ('finish-unknown', 'trace-emergency', 'trace-overflow'):
            with self.subTest(case=case):
                record, _, trace = self.pair(case)
                self.assertTrue(record['outputOff'])
                self.assertIsNone(trace)
        record, _, trace = self.pair('trace-replace')
        self.assertEqual((trace['ordinal'], trace['commandId']), (2, record['commandId']))
        self.assertEqual(trace['steps'], [])

    def test_incomplete_or_misattributed_data_is_rejected(self):
        original, *args = self.inputs('trace-bench')
        for path, value in [
                (('bootId',), 'wrong'), (('commandId',), 'wrong'), (('ordinal',), True),
                (('steps',), original['steps'][:-1]), (('steps', 0, 'writeMs'), 38),
                (('steps', 0, 'decisionUs'), 38000), (('steps', 1, 'stageUs', 1), 0),
                (('steps', 1, 'overdueUs', 1), 39999), (('offMs', 4), 556),
                (('offUs', 3), 552000), (('cutoff',), None), (('cutoff', 'atMs'), 550),
                (('cutoff', 'acquiredUs'), 549999), (('lastCheckFrom',), 'bogus'),
                (('terminalMs',), 550), (('afterDeadlineUs', 1), 0), (('tailUs',), [])]:
            with self.subTest(path=path):
                trace = deepcopy(original)
                parent = trace
                for part in path[:-1]:
                    parent = parent[part]
                parent[path[-1]] = value
                with self.assertRaises(ValueError):
                    analyze(trace, *args)
        with self.assertRaises(ValueError):
            analyze(None, *args)

    def test_main_loop_stages_and_passive_route(self):
        loop = (ROOT / 'src/main.cpp').read_text().split('void loop() {', 1)[1]
        order = ['WRIST_STAGE(Input)', 'stm32Bridge.update(', 'WRIST_STAGE(Safety)', 'safetyMonitor.update(',
                 'WRIST_STAGE(Sensor)', 'shoulderAngleSensor.update(', 'WRIST_STAGE(Control)',
                 'dispatcher.dispatchPending(', 'WRIST_STAGE(Motor)', 'motorControl.update()',
                 'WRIST_STAGE(Routines)', 'WRIST_STAGE(SerialIO)', 'serialCommand.update()',
                 'WRIST_STAGE(Wifi)', 'wifiAP.update()', 'WRIST_STAGE(Http)', 'webServer.update()',
                 'WRIST_STAGE(Delay)', 'delay(1)']
        positions = [loop.index(token) for token in order]
        self.assertEqual(positions, sorted(positions))
        web = (ROOT / 'src/network/web_server.cpp').read_text()
        route = web.split('server_.on("/wrist_trace", HTTP_GET', 1)[1].split('#endif', 1)[0]
        self.assertIn('sendNoStoreHeaders', route)
        self.assertLess(route.index('SystemState::IDLE'), route.index('wrist_trace::snapshot'))
        self.assertEqual(web.count('server_.on("/wrist_trace"'), 1)

    def test_contradictory_time_samples_and_failure_reasons_are_rejected(self):
        original, *args = self.inputs('trace-bench')
        for mutation in ('cut-time', 'off-time', 'terminal', 'source', 'stage', 'decision'):
            with self.subTest(mutation=mutation):
                t = deepcopy(original)
                if mutation == 'cut-time':
                    t['cutoff'].update(writingUs=553000, returnedUs=553000)
                elif mutation == 'off-time':
                    t['stopUs'] = t['offUs'][0] = 555000
                    t['tailUs'][-1] = t['afterDeadlineUs'][-1] = 0
                    t['tailUs'][2] += 1000
                    t['afterDeadlineUs'][2] += 1000
                elif mutation == 'terminal':
                    t['offUs'][-1] = t['endUs'] = 556000
                    t['tailUs'][-1] += 1000
                    t['afterDeadlineUs'][-1] += 1000
                elif mutation == 'source':
                    t['cutoff']['source'] = 'service'
                elif mutation == 'stage':
                    t['afterDeadlineUs'][1] = 0
                    t['afterDeadlineUs'][4] = 3000
                else:
                    t['steps'][1]['decisionMs'] = 36
                with self.assertRaises(ValueError):
                    analyze(t, *args)
        t, *args = self.inputs('trace-service')
        t['cutoff']['stalled'] = True
        with self.assertRaises(ValueError):
            analyze(t, *args)

"""V2 웹 핸들러의 명령 단위 확인. HTTP 디코딩·권한과 주변장치만 모의한다."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from urllib.parse import parse_qsl

ROOT = Path(__file__).resolve().parents[1]
ID = 'seq-v2-' + '0'*31 + '1'
KEY = 'bootId=@boot&commandId=' + ID
PULSE = KEY + '&motor=3&kind=pulse&pwm=-178&durationMs=1200&percent=0&targetDegrees=0'


class BoundedHttpTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('clang++') or shutil.which('g++')
        if not compiler:
            raise unittest.SkipTest('C++ compiler unavailable')
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        cls.binary = folder/'http'
        fixture = (ROOT/'tests/native/test_bounded_shoulder_service.cpp').read_text()
        (folder/'bounded_http_fixture.inc').write_text(fixture[:fixture.index('static unsigned corrections()')])
        server = (ROOT/'src/network/web_server.cpp').read_text()
        handlers = server.split('// New experimental path:', 1)[1].split('\n', 1)[1]
        handlers = handlers.split('void MotionBrainWebServer::handleActionOutputs()', 1)[0]
        (folder/'bounded_http_handlers.inc').write_text(handlers.replace('MotionBrainWebServer::', 'ActionHttp::'))
        flags = []
        if sys.platform == 'darwin' and shutil.which('xcrun'):
            sdk = subprocess.check_output(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True)
            flags += ['-isysroot', sdk.strip()]
        for name in ('ENABLE_BOUNDED_ACTIONS', 'DUAL_VIEW_TIMER', 'DUAL_VIEW_SEQUENCE', 'DUAL_VIEW_SEQUENCE_V2'):
            flags.append('-DMOTIONBRAIN_' + name + '=1')
        for name in ('tests/native/bounded_shoulder_stubs', 'tests/native/service_stubs',
                     'tests/native/shoulder_stubs', 'tests/native/stubs', 'src', 'tests/native/whole_arm_stubs'):
            flags += ['-I', str(ROOT/name)]
        sources = ['tests/native/test_bounded_http.cpp', 'src/control/shoulder_angle_controller.cpp',
                   'src/motion/robot_arm.cpp', 'src/control/bounded_action_service.cpp',
                   'src/control/bounded_action_executor.cpp', 'src/motor/motor_driver.cpp',
                   'src/motor/bounded_pwm_deadline.cpp', 'src/control/command_bus.cpp',
                   'src/network/manual_control_lease.cpp']
        subprocess.run([compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', *flags, '-I', str(folder),
                        *sources, '-o', str(cls.binary)], check=True, cwd=ROOT, timeout=60)

    def requests(self, *calls):
        # 실제 요청을 보내지 않고, 중복 키와 디코딩된 NUL까지 보존한다.
        data = ''.join(op + ''.join(f'\t{k}={v}' for k, v in parse_qsl(query, keep_blank_values=True))
                       + '\n' for op, query in calls)
        out = subprocess.run([str(self.binary)], input=data, text=True, capture_output=True, timeout=10)
        self.assertEqual(out.returncode, 0, out.stderr)
        return [json.loads(line) for line in out.stdout.splitlines()]

    def test_duplicate_submit_is_read_only_and_exact_stop_has_one_owner(self):
        for op in ('cancel', 'stop'):
            with self.subTest(op=op):
                status, sent, duplicate, conflict, stopped, again, read, retried = self.requests(
                    ('get', ''), ('submit', PULSE), ('submit', PULSE), ('submit', PULSE.replace('-178', '-179')),
                    (op, KEY), (op, KEY), ('get', KEY), ('submit', PULSE))
                self.assertEqual(status[1]['recordCount'], 0)
                self.assertTrue(sent[-1])
                self.assertEqual(sent[2:], duplicate[2:])
                self.assertEqual(sent[2:], conflict[2:])
                self.assertEqual([v[1]['code'] for v in (sent, duplicate, conflict)], ['accepted', 'duplicate', 'conflict'])
                self.assertTrue(stopped[1]['cancelApplied'])
                self.assertFalse(again[1]['cancelApplied'])
                self.assertEqual(read[1]['reason'], 'cancelled' if op == 'cancel' else 'planned_stop')
                self.assertEqual(read[1], retried[1]['record'])
                self.assertEqual([r[2:] for r in (again, read, retried)], [[1, stopped[3], 0]]*3)

    def test_other_boot_or_command_cannot_take_ownership(self):
        encoded = 'command%49d=' + ID.replace('-', '%2D') + '&bootId=@boot'
        for op in ('cancel', 'stop'):
            with self.subTest(op=op):
                sent, wrong_boot, missing, running, stopped = self.requests(
                    ('submit', PULSE), (op, KEY.replace('@boot', 'a'*32)), (op, KEY[:-1]+'2'),
                    ('get', encoded), (op, encoded))
                self.assertEqual([wrong_boot[0], missing[0]], [409, 409])
                self.assertEqual([r[2:] for r in (wrong_boot, missing, running)], [sent[2:]]*3)
                self.assertEqual(running[1]['state'], 'running')
                self.assertTrue(stopped[1]['cancelApplied'])

    def test_only_indexed_current_request_can_bind_action_or_stop(self):
        # ! 표시는 중도 종료된 multipart에서 이름 조회에만 남은 필드이다.
        stale = '!commandId=' + ID[:-1] + '2&!pwm=178'
        for op in ('cancel', 'stop'):
            with self.subTest(op=op):
                status, sent, shadowed, running, stopped = self.requests(
                    ('get', stale), ('submit', PULSE + '&' + stale),
                    (op, KEY[:-1] + '2&!commandId=' + ID), ('get', KEY + '&' + stale),
                    (op, KEY + '&' + stale))
                self.assertEqual(status[1]['recordCount'], 0)
                self.assertEqual(sent[1]['record']['commandId'], ID)
                self.assertEqual(sent[1]['record']['requestedPwm'], -178)
                self.assertEqual(shadowed[0], 409)
                self.assertEqual(running[1]['state'], 'running')
                self.assertTrue(stopped[1]['cancelApplied'])

    def test_malformed_lookup_or_stop_does_not_consume_the_active_command(self):
        for op in ('cancel', 'stop', 'get'):
            for fields in (KEY + '&command%49d=other', KEY + '&bootId=other', KEY + '%00other',
                           KEY.replace('@boot', '@boot%00x'), KEY.replace('commandId', 'commandId%00x'),
                           'bootId=@boot', 'commandId=' + ID, 'bootId=@boot&commandId=',
                           'bootId=@boot&commandId=' + 'x'*129, KEY + '&extra=1'):
                with self.subTest(op=op, fields=fields):
                    sent, rejected, running, stopped = self.requests(
                        ('submit', PULSE), (op, fields), ('get', KEY), ('stop' if op == 'stop' else 'cancel', KEY))
                    self.assertEqual(rejected[0], 400)
                    self.assertEqual(rejected[2:], sent[2:])
                    self.assertEqual(running[1]['state'], 'running')
                    self.assertTrue(stopped[1]['cancelApplied'])

    def test_malformed_submit_cannot_reserve_an_id_or_apply_pwm(self):
        for query in (PULSE.replace('commandId', 'commandId%00suffix'),
                      PULSE.replace('motor=', 'motor%00x='), PULSE.replace(ID, ID+'%00suffix'),
                      PULSE.replace('1200', '1200%00suffix'), PULSE.replace('motor=3', 'kind=pulse')):
            with self.subTest(query=query):
                bad, read, valid, stop = self.requests(('submit', query), ('get', KEY),
                                                       ('submit', PULSE), ('stop', KEY))
                self.assertEqual((bad[0], bad[2], bad[4]), (400, 0, 0))
                self.assertEqual(read[0], 404)
                self.assertEqual(valid[1]['code'], 'accepted')
                self.assertTrue(stop[1]['cancelApplied'])

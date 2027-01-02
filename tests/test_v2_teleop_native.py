"""가상 UART와 실제 V2 안전 평가·원장·드라이버를 연결한다."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class V2TeleopTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('clang++') or shutil.which('g++')
        if not compiler:
            raise unittest.SkipTest('C++ compiler unavailable')
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        cls.binary = folder/'teleop'
        fixture = (ROOT/'tests/native/test_bounded_shoulder_service.cpp').read_text()
        (folder/'teleop_fixture.inc').write_text(fixture[:fixture.index('static unsigned corrections()')])
        # 기존 주변장치 모의 환경에서 아래 제어·안전 모듈은 실제 헤더를 사용한다.
        for name in ('input/teleop_adapter.h', 'control/bounded_action_service.h',
                     'system/system_init.h', 'safety/safety_monitor.h', 'control/safety_gate.h',
                     'motion/robot_arm.h', 'control/shoulder_angle_controller.h', 'control/event_log.h'):
            path = folder/name
            path.parent.mkdir(exist_ok=True)
            base = 'tests/native/shoulder_stubs' if name == 'control/event_log.h' else 'src'
            path.write_text(f'#include "{ROOT/base/name}"\n')
        flags = []
        if sys.platform == 'darwin' and shutil.which('xcrun'):
            sdk = subprocess.check_output(['xcrun', '--sdk', 'macosx', '--show-sdk-path'], text=True)
            flags += ['-isysroot', sdk.strip()]
        for name in ('ENABLE_BOUNDED_ACTIONS', 'DUAL_VIEW_TIMER', 'DUAL_VIEW_SEQUENCE', 'DUAL_VIEW_SEQUENCE_V2'):
            flags.append('-DMOTIONBRAIN_' + name + '=1')
        for name in ('tests/native/teleop_stubs', 'tests/native/bounded_shoulder_stubs',
                     'tests/native/service_stubs', 'tests/native/shoulder_stubs', 'tests/native/stubs',
                     'src', 'tests/native/whole_arm_stubs'):
            flags += ['-I', str(ROOT/name)]
        sources = ['tests/native/test_v2_teleop.cpp', 'src/input/teleop_adapter.cpp',
                   'src/safety/safety_monitor.cpp', 'src/system/system_init.cpp',
                   'src/control/shoulder_angle_controller.cpp', 'src/motion/robot_arm.cpp',
                   'src/control/bounded_action_service.cpp', 'src/control/bounded_action_executor.cpp',
                   'src/motor/motor_driver.cpp', 'src/motor/bounded_pwm_deadline.cpp',
                   'src/control/command_bus.cpp', 'src/network/manual_control_lease.cpp']
        result = subprocess.run([compiler, '-std=c++11', '-Wall', '-Wextra', '-Werror', '-I', str(folder),
                                 *flags, *sources, '-o', str(cls.binary)], cwd=ROOT, timeout=60,
                                capture_output=True, text=True)
        if result.returncode:
            raise AssertionError(result.stderr)

    def test_fault_survives_batched_recovery(self):
        for mode in ('fault', 'nan', 'override', 'other', 'healthy', 'wrap'):
            with self.subTest(mode=mode):
                result = subprocess.run([str(self.binary), mode], capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr)

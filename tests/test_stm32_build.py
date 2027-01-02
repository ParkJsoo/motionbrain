"""임시 프로젝트에서 CubeIDE 종료 코드와 빌드 산출물을 독립적으로 검증한다."""
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest


class Stm32BuildTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.script = self.root / 'tools/stm32_build.sh'
        self.script.parent.mkdir()
        shutil.copy2(Path(__file__).resolve().parents[1] / 'tools/stm32_build.sh', self.script)
        shutil.copy2(Path(__file__).resolve().parents[1] / 'tools/stm32_checked_build.py', self.script.parent)
        self.elf = self.root / 'firmware/stm32/MotionBrainSensor/Debug/MotionBrainSensor.elf'
        self.elf.parent.mkdir(parents=True)
        self.ide = self.root / 'fake-ide'
        self.fixture = self.root / 'firmware.fixture'
        self.image = (struct.pack('<16sHHIIIIIHHHHHH', b'\x7fELF\x01\x01\x01', 2, 40, 1, 0x08000001,
                                  52, 0, 0, 52, 32, 1, 0, 0, 0)
                      + struct.pack('<8I', 1, 84, 0x08000000, 0x08000000, 2, 2, 5, 4) + b'\x00\xbf')
        self.fixture.write_bytes(self.image)

    def build(self, body):
        self.ide.write_text('#!/usr/bin/env bash\nset -eu\n' + body + '\n')
        self.ide.chmod(0o700)
        return subprocess.run([self.script], capture_output=True, text=True, timeout=10,
                              env=dict(PATH=os.environ['PATH'], STM32_CUBEIDE=str(self.ide),
                                       FIXTURE=str(self.fixture), OUTPUT=str(self.elf), TMPDIR=str(self.root)))

    def test_success_exit_without_new_artifact_fails(self):
        self.assertNotEqual(self.build('exit 0').returncode, 0)
        self.elf.write_bytes(self.image)
        for timestamp in (1, 4102444800):
            os.utime(self.elf, (timestamp, timestamp))
            result = self.build('echo "Build Finished. 0 errors, 0 warnings."')
            self.assertNotEqual(result.returncode, 0)
            self.assertNotIn('Built:', result.stdout)
            self.assertEqual(self.elf.read_bytes(), self.image)

    def test_invalid_output_and_failed_ide_do_not_report_success(self):
        for data in (b'bad', b'\x7fELF', self.image[:-1], self.image[:18] + b'\x03' + self.image[19:],
                     self.image[:76] + bytes(4) + self.image[80:]):
            self.fixture.write_bytes(data)
            self.assertNotEqual(self.build('cat "$FIXTURE" > "$OUTPUT"').returncode, 0)
        result = self.build(r"""printf '\177ELF' > "$OUTPUT"
exit 7""")
        self.assertEqual(result.returncode, 7)
        self.assertNotIn('Built:', result.stdout)

    def test_new_elf(self):
        result = self.build('cat "$FIXTURE" > "$OUTPUT"')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('Built:', result.stdout)

"""M5 relative angle integration and output stop, with virtual IO only."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class BaseAngleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("clang++") or shutil.which("g++") or shutil.which("c++")
        if not compiler:
            raise unittest.SkipTest("C++ compiler unavailable")
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        cls.binary = Path(folder.name) / "base"
        flags = []
        if sys.platform == "darwin" and shutil.which("xcrun"):
            sdk = subprocess.check_output(["xcrun", "--show-sdk-path"], text=True).strip()
            flags += ["-isysroot", sdk]
        subprocess.run([
            compiler, "-std=c++11", "-Wall", "-Wextra", "-Werror", *flags,
            "-Itests/native/shoulder_stubs", "-Itests/native/stubs", "-Isrc",
            "tests/native/test_base_angle.cpp", "src/control/angle_controller.cpp",
            "src/motion/robot_arm.cpp", "src/motor/motor_driver.cpp", "-o", cls.binary,
        ], cwd=ROOT, check=True, timeout=60)

    def test_requires_signed_motion(self):
        subprocess.run([self.binary, "minimum"], check=True, timeout=10)

    def test_reversed_time_and_large_gap_stop_output(self):
        subprocess.run([self.binary, "bad_time"], check=True, timeout=10)

    def test_rollover_duplicates_and_stale_clock(self):
        subprocess.run([self.binary, "wrap"], check=True, timeout=10)

    def test_clock_change_and_invalid_rate(self):
        subprocess.run([self.binary, "clocks"], check=True, timeout=10)

    def test_missing_gyro_clock_drift_and_cancellation(self):
        subprocess.run([self.binary, "invalid"], check=True, timeout=10)

import unittest
import shutil
import subprocess
import tempfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "firmware" / "stm32" / "MotionBrainSensor" / "Core" / "Src" / "main.c"


class Stm32MpuRecoveryContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = MAIN.read_text()

    def test_boot_probe_is_bounded_and_reinitializes_i2c_between_attempts(self):
        for fragment in {
            "MPU_BOOT_PROBE_ATTEMPTS 4U",
            "MPU_PROBE_RETRY_DELAY_MS 250U",
            "HAL_I2C_DeInit(&hi2c2)",
            "RecoverI2c2Bus();",
            "MX_I2C2_Init();",
            "InitializeMpu6050WithRetries(&hi2c2, MPU_BOOT_PROBE_ATTEMPTS, 0U)",
        }:
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, self.source)

        self.assertIn("recover_before_first || attempt > 0U", self.source)
        self.assertIn("for (uint32_t attempt = 0; attempt < attempts; ++attempt)", self.source)

    def test_failed_boot_probe_is_retried_without_relaxing_safety_state(self):
        for fragment in {
            "MPU_RUNTIME_RETRY_INTERVAL_MS 5000U",
            "if (!g_mpu_ready &&",
            "InitializeMpu6050WithRetries(&hi2c2, 1U, 1U)",
            "g_mpu_ready = 0;",
            "g_imu_ok = 0;",
            "g_mpu_status = MPU_STATUS_PROBE_FAIL;",
        }:
            with self.subTest(fragment=fragment):
                self.assertIn(fragment, self.source)

        self.assertNotIn("g_imu_ok = 1; // bypass", self.source)

    def test_failed_probe_does_not_report_last_attempted_address_as_active(self):
        probe_start = self.source.index("static uint8_t ProbeMpu6050")
        probe_end = self.source.index("static void PrintFixed3", probe_start)
        probe = self.source[probe_start:probe_end]

        self.assertIn("g_mpu_addr = 0;", probe)
        self.assertEqual(probe.count("g_mpu_addr = addr;"), 1)
        self.assertIn("g_mpu_ready = 1;", probe)

    def test_teleop_consumes_only_runtime_reads_before_reporting_imu_ok(self):
        sender = self.source.split("static void SendTeleopPacket(void)\n{", 1)[1].split(
            "static void PrintTeleopToSwv", 1)[0]
        self.assertLess(sender.index("if (!ImuPacketTake("), sender.index("g_imu_ok = 0U;"))
        self.assertLess(sender.index("g_imu_ok = 0U;"), sender.index("if (g_deadman_active && g_imu_ok)"))
        self.assertIn('g_imu_ok ? "true" : "false"', sender)
        self.assertIn("ImuPacketSample(&g_imu_packet, read_started_ms, ret == HAL_OK)", self.source)
        calibration = self.source.split("static HAL_StatusTypeDef CalibrateMpu6050(", 1)[1].split(
            "static uint8_t InitializeMpu6050WithRetries", 1)[0]
        self.assertIn("g_imu_packet.pending = 0U;", calibration)

    def test_heartbeat_requires_new_successful_measurement_within_period(self):
        compiler = shutil.which("cc")
        if not compiler:
            self.skipTest("C compiler unavailable")
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "imu-packet"
            subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-I", str(MAIN.parents[1] / "Inc"),
                            str(ROOT / "tests/native/test_imu_packet_window.c"), "-o", str(binary)],
                           check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()

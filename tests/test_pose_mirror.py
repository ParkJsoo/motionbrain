import unittest
from types import SimpleNamespace
from tempfile import TemporaryDirectory
from pathlib import Path
import json

from learning.gazebo_pose_mirror import PoseMirror, accepted, side_pose

try:
    import numpy as np
    from learning.side_registration import SideRegistration
except ModuleNotFoundError as exc:
    if exc.name not in ("numpy", "cv2"):
        raise
    SideRegistration = None


class MirrorTests(unittest.TestCase):
    def test_bad_packets(self):
        item = dict(seq=7, captured=12.5, degrees=[0, 0, 0, 0])
        self.assertTrue(accepted(item, (6, 12), 13))
        for bad in (None, {}, dict(item, seq=6), dict(item, captured=12),
                    dict(item, captured=14), dict(item, degrees=[0] * 3),
                    dict(item, degrees=[0, 61, 0, 0]),
                    dict(item, degrees=[0, float("nan"), 0, 0])):
            self.assertFalse(accepted(bad, (6, 12), 13))
        self.assertFalse(accepted(item, (6, 12), 15))

    def test_wait_for_readback(self):
        from unittest.mock import Mock, patch
        from io import StringIO

        sim = PoseMirror()
        sim.ready = False
        sim.previous = (-1, 0)
        sim.log = StringIO()
        sim.pending = None
        sim.joints = [Mock() for _ in range(4)]
        info = SimpleNamespace(paused=False)
        with TemporaryDirectory() as d, patch("learning.gazebo_pose_mirror.time.time", return_value=13):
            sim.folder = Path(d)
            sim.pre_update(info, None)
            self.assertTrue((sim.folder / "ready").exists())
            (sim.folder / "pose.json").write_text(json.dumps(
                dict(seq=1, captured=12, degrees=[0] * 4)))
            sim.pre_update(info, None)
            for joint in sim.joints:
                joint.position.return_value = [1.0]
            sim.post_update(info, None)
            self.assertEqual("", sim.log.getvalue())
            (sim.folder / "pose.json").write_text(json.dumps(
                dict(seq=2, captured=12.5, degrees=[0] * 4)))
            sim.pre_update(info, None)
            for joint in sim.joints:
                joint.position.return_value = [0.0]
            sim.post_update(info, None)
            sim.pre_update(info, None)
            self.assertEqual(2, json.loads(sim.log.getvalue())["seq"])
            self.assertIsNone(sim.pending)

    def test_offset(self):
        q = side_pose(dict(pitch=-10, down=30), 12)
        self.assertAlmostEqual(q[2], -19.803, places=3)


@unittest.skipIf(SideRegistration is None, "requires numpy and opencv")
class RegistrationTests(unittest.TestCase):
    def test_shift_and_rejection(self):
        rng = np.random.default_rng(67)
        image = np.zeros((1080, 1920, 3), dtype=np.uint8)
        for y in (280, 700):
            image[y:y+100, 600:1000] = rng.integers(0, 256, (100, 400, 3), dtype=np.uint8)
        reg = SideRegistration(image, [[1000, 670], [1000, 330], [600, 330]],
                               (600, 700, 1000, 800))
        with self.assertRaises(ValueError):
            SideRegistration(image, [[1000, 330], [1000, 330], [600, 330]],
                             (600, 700, 1000, 800))
        moved = np.roll(image, 24, axis=1)
        expected = [[1024, 330], [624, 330]]
        result = reg.observe(moved, expected)
        np.testing.assert_allclose(result["centers"][1:], expected, atol=1)
        self.assertAlmostEqual(result["pitch"], 0, delta=0.2)
        self.assertIsNone(reg.observe(moved, np.zeros((2, 2))))
        self.assertIsNone(reg.observe(np.zeros_like(image), expected))
        with self.assertRaises(ValueError):
            reg.observe(moved[:480], expected)

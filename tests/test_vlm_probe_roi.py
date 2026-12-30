"""YOLO 관심 영역의 좌표 변환과 보류 조건을 합성 영상으로 검사한다."""
import unittest

import numpy as np

from learning.vlm_probe_roi import probe_panels
from learning.yolo_tracking import Box


class ProbePanelsTest(unittest.TestCase):
    def setUp(self):
        y, x = np.indices((640, 640))
        self.bgr = np.stack((x % 256, y % 256, np.full_like(x, 87)), axis=2).astype(np.uint8)
        self.upper = np.full((240, 320, 3), [19, 5, 11], dtype=np.uint8)

    def test_union_padding_channels_and_separator(self):
        boxes = [Box('gripper', 250.7, 200.2, 129.8, 50.3, .65),
                 Box('pink_pillar', 280, 220, 42, 100.6, .95),
                 Box('gripper', 80, 100, 50, 50, .64)]
        p = probe_panels(self.bgr, self.upper, boxes)
        # 외부 창은 x=[155,475), y=[50,590). 확장한 외접 직사각형은 [218,413)×[168,353).
        expected = np.zeros((540, 320), dtype=bool)
        expected[118:303, 63:258] = True
        np.testing.assert_array_equal(p.mask, expected)
        np.testing.assert_array_equal(p.context[255:], self.bgr[50:590, 155:475, ::-1])
        np.testing.assert_array_equal(p.roi[255:], p.context[255:] * expected[..., None])
        for image in [p.context, p.roi]:
            np.testing.assert_array_equal(image[:240], self.upper)
            self.assertFalse(image[240:255].any())
            self.assertFalse(np.shares_memory(image, self.bgr))
        self.assertFalse(np.shares_memory(p.context, p.roi))

    def test_single_and_duplicate_candidates_near_edges(self):
        left = Box('gripper', 0, 50, 60, 100, .8)
        right = Box('gripper', 600, 520, 40, 70, .9)
        a = probe_panels(self.bgr, self.upper, [left])
        self.assertTrue(a.mask[:132, :92].all())
        self.assertEqual(a.mask.sum(), 132 * 92)
        other = Box('gripper', 405, 420, 50, 50, .75)
        b = probe_panels(self.bgr, self.upper, [right, other])
        self.assertTrue(b.mask[338:, 53:].all())
        self.assertEqual(b.mask.sum(), (540 - 338) * (320 - 53))
        np.testing.assert_array_equal(b.context[255:], self.bgr[50:590, 320:, ::-1])

    def test_no_usable_window(self):
        for boxes in ([], [Box('pink_pillar', 30, 100, 20, 60, .64)],
                      [Box('gripper', 32, 100, 321, 55, .9)],
                      [Box('gripper', 32, 49, 110, 100, .9)],
                      [Box('pink_pillar', 32, 520, 10, 71, .9)]):
            self.assertIsNone(probe_panels(self.bgr, self.upper, boxes))

    def test_invalid_input(self):
        for box in [Box('gripper', 0, 10, 10, 10), Box('other', 10, 10, 10, 10, .9),
                    Box('gripper', 630, 500, 11, 50, .9)]:
            with self.assertRaises(ValueError):
                probe_panels(self.bgr, self.upper, [box])
        with self.assertRaises(ValueError):
            probe_panels(self.bgr[:, :320], self.upper, [])
        with self.assertRaises(ValueError):
            probe_panels(self.bgr, self.upper.astype(float), [])


if __name__ == '__main__':
    unittest.main()

"""가려진 턱·물체를 보이는 것으로 간주하지 않는 근접 영상 재생 검사."""
import unittest

import cv2
import numpy as np
from PIL import Image

from learning.perception_geometry import near_geometry

PINK = (240, 35, 94)


def scene():
    rgb = np.full((240, 320, 3), 190, np.uint8)
    rgb[5:34, 122:198] = (190, 150, 30)
    cv2.fillPoly(rgb, [np.array([(125, 109), (185, 109), (185, 154), (176, 199),
                                (134, 199), (125, 154)])], PINK)
    for sign in (1, -1):
        x = 155-55*sign
        cv2.line(rgb, (x, 101), (155, 40), (45,)*3, 17)
        cv2.circle(rgb, (x, 101), 15, (45,)*3, -1)
        cv2.circle(rgb, (x, 101), 7, (125,)*3, -1)
        contour = [(x+sign*dx, y) for dx, y in (
            (-5, 112), (21, 112), (22, 154), (30, 184), (30, 191),
            (27, 195), (22, 195), (12, 186))]
        cv2.fillPoly(rgb, [np.array(contour)], (45,)*3)
    return Image.fromarray(rgb)


class NarrowJawTests(unittest.TestCase):
    def test_projected_boxes_overlap_but_visible_edges_are_distinct(self):
        g, mask = near_geometry(scene())
        self.assertEqual(g['nearMethod'], 'narrow_jaws_v1')
        self.assertEqual(g['pivots'], [[100, 101], [210, 101]])
        self.assertEqual(g['tipBottomY'], [195, 195])
        self.assertEqual(g['inner'], [130, 180])
        self.assertEqual(g['innerGap'], 50)
        self.assertEqual(g['nearBox'], [125, 109, 61, 91])
        self.assertEqual(g['objectPixels'], int(mask.sum()))
        self.assertAlmostEqual(g['objectOffsetFromBottomPx'][0], 0, delta=.1)
        self.assertLess(g['objectOffsetFromBottomPx'][1], -35)
        for edge in g['visibleEdgeGaps'].values():
            self.assertEqual(edge['rows'], 68)
            self.assertLessEqual(edge['medianPx'], 6)
            self.assertGreaterEqual(edge['minimumPx'], 0)

    def test_edge_noise_is_not_filled_in_the_mask(self):
        im = scene()
        im.paste('white', (127, 130, 129, 133))
        g, mask = near_geometry(im)
        self.assertEqual(g['nearMethod'], 'narrow_jaws_v1')
        self.assertTrue(mask[131, 125])
        self.assertFalse(mask[131, 127])
        self.assertTrue(mask[131, 129])

    def test_occlusions_and_conflicting_shapes_are_rejected(self):
        for case, rect, color in [
            ('covered_by_prism', (112, 173, 146, 198), PINK),
            ('shaft_missing', (88, 136, 124, 153), 'white'),
            ('severed_ring', (70, 110, 128, 112), 'white'),
            ('one_pivot', (90, 91, 110, 111), 'black'),
            ('foreign_pivot', (61, 58, 77, 73), 'black'),
            ('attached_line', (120, 190, 145, 191), 'black'),
            ('prism_hole', (145, 140, 156, 165), 'white'),
            ('prism_clipped', (120, 160, 192, 208), 'white'),
            ('separated_target', (125, 110, 135, 171), 'white'),
            ('second_prism', (54, 140, 78, 170), PINK),
        ]:
            with self.subTest(case=case):
                im = scene()
                if case == 'foreign_pivot':
                    im.paste('black', (52, 49, 83, 84))
                    color = (125,)*3
                im.paste(color, rect)
                with self.assertRaises(ValueError):
                    near_geometry(im)

    def test_inner_edges_need_independent_support_on_both_jaws(self):
        for color, boxes in [
            (PINK, [(125, 163, 148, 198)]),
            (PINK, [(125, 163, 186, 198)]),
            (PINK, [(131, 188, 144, 192)]),
            ('black', [(127, 182, 135, 194), (176, 182, 184, 194)]),
            ('black', [(102, 150, 140, 151)]),
        ]:
            with self.subTest(boxes=boxes):
                im = scene()
                for box in boxes:
                    im.paste(color, box)
                with self.assertRaisesRegex(ValueError, 'near_linkage_edge_unsupported'):
                    near_geometry(im)

    def test_equal_truncation_does_not_look_like_a_shorter_jaw_pair(self):
        im = scene()
        for x in (90, 178):
            im.paste('white', (x, 189, x+42, 204))
        with self.assertRaisesRegex(ValueError, 'near_linkage_tip_obscured'):
            near_geometry(im)

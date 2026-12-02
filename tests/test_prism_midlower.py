import math
import unittest

import numpy as np

from learning.prism_midlower import measure_midlower_upright


class PrismMidlowerTests(unittest.TestCase):
    def scene(self, shift=lambda row: 0):
        rgb = np.full((1080, 1920, 3), 180, np.uint8)
        edges = [900 + round(shift(i)) for i in range(172)]
        for row, left in enumerate(edges):
            rgb[654+row, left:left+48] = (235, 65, 145)
        return rgb, [min(edges), 654, max(edges)-min(edges)+48, 172]

    def test_visible_base_and_axis_with_partially_hidden_top(self):
        rgb, box = self.scene()
        rgb[654:685, 920:948] = 30
        result = measure_midlower_upright(rgb, box, table_y=825)
        self.assertEqual((result['bottomY'], result['centerXAtBase'], result['tiltDeg']), (825, 923.5, 0))
        self.assertTrue(result['upright'] and result['atTableHeight'])
        self.assertFalse(result['topFaceVerified'])
        self.assertEqual([b['rowCount'] for b in result['bands']], [12] * 6)
        self.assertFalse(measure_midlower_upright(rgb, box, table_y=828)['atTableHeight'])
        self.assertIs(measure_midlower_upright(rgb, np.asarray(box), table_y=np.uint64(827))['atTableHeight'],
                      True)

    def test_tilt_sign_and_upright_threshold(self):
        for sign in (1, -1):
            with self.subTest(sign=sign):
                rgb, box = self.scene(lambda i: sign*(171-i)*.16)
                out = measure_midlower_upright(rgb, box, table_y=825)
                self.assertFalse(out['upright'])
                self.assertAlmostEqual(out['tiltDeg'], sign*math.degrees(math.atan(.16)), delta=.5)
                self.assertEqual(out['bottomY'], 825)

    def test_bend_bulge_and_occluded_or_missing_base(self):
        rgb, box = self.scene(lambda i: 11*math.sin(math.pi*i/172))
        with self.assertRaisesRegex(ValueError, 'nonrigid_visible_silhouette'):
            measure_midlower_upright(rgb, box, table_y=825)
        rgb, box = self.scene()
        # The added extension is above the fitted bands but violates the observed straight edges.
        rhs = box[0]+box[2]
        rgb[658:665, rhs:rhs+9] = (235, 65, 145)
        with self.assertRaisesRegex(ValueError, 'pink_pixels_outside_rigid_edges'):
            measure_midlower_upright(rgb, [box[0],box[1],box[2]+9,box[3]], table_y=825)
        rgb, box = self.scene()
        rgb[690:798, 899:949] = 30
        with self.assertRaisesRegex(ValueError, 'insufficient_separated_full_width_bands'):
            measure_midlower_upright(rgb, box, table_y=825)
        rgb, box = self.scene()
        rgb[828:835, 905:945] = 30
        with self.assertRaisesRegex(ValueError, 'foreground_at_base_edge'):
            measure_midlower_upright(rgb, box, table_y=825)
        rgb[654:826, 900:948] = 180
        with self.assertRaisesRegex(ValueError, 'base_body_missing'):
            measure_midlower_upright(rgb, box, table_y=825)

    def test_base_must_follow_the_fitted_axis_even_when_the_top_is_hidden(self):
        rgb, box = self.scene(lambda i: 22 if i >= 166 else 0)
        rgb[654:685, 920:948] = 30
        with self.assertRaisesRegex(ValueError, 'pink_pixels_outside_rigid_edges'):
            measure_midlower_upright(rgb, box, table_y=825)

        rgb, box = self.scene()
        rgb[825, 900:916] = rgb[825, 932:948] = 180
        self.assertTrue(measure_midlower_upright(rgb, box, table_y=825)['upright'])

    def test_image_coordinates_and_reference(self):
        rgb, box = self.scene()
        for bad_box in (None, [900,654,48], [-1,654,48,172], [900,654,48,12],
                        [900,654,48,900], [True,654,48,172], [900,654,48.1,172]):
            with self.subTest(box=bad_box), self.assertRaisesRegex(ValueError, 'invalid_native_side_box'):
                measure_midlower_upright(rgb, bad_box, table_y=825)
        for value in (None, True, float('nan'), float('inf'), 1080, -1):
            with self.subTest(table_y=value), self.assertRaisesRegex(ValueError, 'invalid_table_reference'):
                measure_midlower_upright(rgb, box, table_y=value)
        with self.assertRaisesRegex(ValueError,'registered_native_rgb_required'):
            measure_midlower_upright(rgb[::2,::2], box, table_y=825)

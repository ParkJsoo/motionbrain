"""Synthetic saved panels and mock Ollama replies. No devices or network."""
import hashlib
from io import BytesIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from learning import vlm_panel_measurements as vision
from tools import compare_vlm_measurements as paired
from tools import evaluate_local_vlm as vlm


def png(array):
    buffer = BytesIO()
    Image.fromarray(array).save(buffer, format='PNG')
    return buffer.getvalue()


def panel(left, right, rise):
    image = np.full((555, 320, 3), 230, np.uint8)
    image[80:120, 140:180] = (235, 38, 110)
    image[65:130, 120-left:140-left] = 30
    image[65:130, 180+right:200+right] = 30
    image[255+110-rise:255+230-rise, 120:160] = (235, 38, 110)
    return image


def finger_panel(left, right, *, tip=120, height=44):
    image = panel(left, right, 0)
    image[:240] = 230
    image[100:100 + height, 140:180] = (235, 38, 110)
    image[20:tip, 120-left:140-left] = 30
    image[20:tip, 180+right:200+right] = 30
    return image


class PanelTest(unittest.TestCase):
    def setUp(self):
        self.reference = panel(10, 10, 0)[255:].copy()
        self.reference[0, 0] = 210

    def test_known_geometry_and_shaded_pink_boundary(self):
        im = panel(0, 2, 28)
        im[80:120, 140] = (97, 55, 65)
        self.assertEqual(vision.measure(png(im), self.reference),
                         {'leftPx': 0, 'rightPx': 2, 'risePx': 28})
        self.assertEqual(vision.measure(png(panel(19, 31, 0)), self.reference),
                         {'leftPx': 19, 'rightPx': 31, 'risePx': 0})

    def test_missing_jaw_and_ambiguous_side_are_not_zero(self):
        im = panel(0, 0, 40)
        im[:240, :140] = 230
        im[320:430, 220:260] = (235, 38, 110)
        values = vision.measure(png(im), self.reference)
        self.assertEqual(values, {'leftPx': None, 'rightPx': None, 'risePx': None})
        self.assertEqual(vision.pixel_baseline(values), 'unknown')
        self.assertEqual(paired.prompts(values)['imageWithPixels'].count('null'), 3)

    def test_profile_uses_only_the_common_visible_rows_and_keeps_the_side_measurement(self):
        for gaps, tip, height in [((1, 2), 120, 74), ((25, 30), 104, 44), ((5, 3), 110, 40)]:
            with self.subTest(gaps=gaps):
                im = finger_panel(*gaps, tip=tip, height=height)
                old = vision.measure(png(im), self.reference)
                self.assertEqual(old, dict(leftPx=None, rightPx=None, risePx=0))
                new = vision.measure(png(im), self.reference, group_patches=True, jaw_profile=True)
                self.assertEqual(new, dict(leftPx=gaps[0], rightPx=gaps[1], risePx=0))
                self.assertEqual(vision.pixel_baseline(new),
                                 'released_standing' if min(gaps) >= 8 else 'unknown')

    def test_profile_rejects_missing_disconnected_or_ambiguous_fingers(self):
        for name, rows, cols, color in [
                ('absent', slice(0, 240), slice(0, 140), 230),
                ('no root', slice(0, 75), slice(0, 140), 230),
                ('second root', slice(20, 105), slice(50, 75), 30),
                ('uneven tips', slice(120, 155), slice(180, 200), 30),
                ('other block', slice(70, 110), slice(245, 285), (235, 38, 110))]:
            im = finger_panel(0, 0)
            im[rows, cols] = color
            with self.subTest(name=name):
                self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_requires_contiguous_paired_support(self):
        for tip in (95, 100, 103):
            im = finger_panel(20, 20, tip=tip)
            self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))
        # Independent medians would be (3, 3), but neither row type is flush on both sides.
        im = finger_panel(0, 0)
        im[100:120:2, 134:140] = 230
        im[101:120:2, 180:186] = 230
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))
        # A majority with no four consecutive supporting rows is also insufficient.
        im = finger_panel(0, 0)
        im[103:120:4, 130:140] = 230
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_does_not_use_a_detached_shadow_inside_a_finger_box(self):
        im = finger_panel(0, 0, tip=104)
        im[97:104, 126:140] = 230
        im[100:104, 130:140] = 30
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_does_not_convert_a_highlight_into_free_space(self):
        for tip in (120, 140):
            im = finger_panel(0, 0, tip=tip)
            im[100:tip, 130:135] = im[100:tip, 185:190] = 200
            with self.subTest(tip=tip):
                values = vision.measure(png(im), self.reference, jaw_profile=True)
                self.assertEqual(values, dict(leftPx=None, rightPx=None, risePx=0))
                self.assertEqual(vision.pixel_baseline(values), 'unknown')

    def test_profile_requires_two_distinct_fingers_on_each_row(self):
        im = finger_panel(0, 0, tip=104)
        im[:240] = 230
        im[100:140, 100:140] = (235, 38, 110)
        im[20:104, 80:100] = im[20:104, 140:150] = 30
        im[90:100, 100:140] = 30  # Both wide runs belong to the same fork.
        im[20:104, 205:211] = im[20:100, 211:225] = 30
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_handles_large_fingers_and_an_isolated_mount_pin(self):
        im = finger_panel(0, 1, tip=205, height=102)
        im[45:61, 150:165] = 30
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (0, 1))
        im[205:220, 120:140] = 30
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_rejects_a_gap_only_between_upper_links(self):
        im = finger_panel(15, 15, tip=145)
        im[100:144, 140:180] = 230
        im[45:96, 140:180] = (235, 38, 110)
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_profile_traces_each_finger_above_the_mount_cut(self):
        im = finger_panel(12, 12)
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (12, 12))
        im[52:58, :140] = 230
        self.assertEqual(vision.jaw_clearances(im[:240], profile=True), (None, None))

    def test_lower_fragment_cannot_turn_occlusion_into_a_lift(self):
        im = panel(0, 0, 0)
        im[445:455, 120:160] = 30
        values = vision.measure(png(im), self.reference)
        self.assertIsNone(values['risePx'])
        self.assertEqual(vision.pixel_baseline(values), 'unknown')
        with self.assertRaisesRegex(ValueError, 'reference'):
            vision.reference_bottom(im[255:])

    def test_extended_view_preserves_scale_and_recovers_a_high_lift(self):
        for rise in (-2, 0, 40, 244):
            im = np.full((795, 320, 3), 230, np.uint8)
            im[:240] = panel(1, 2, 0)[:240]
            im[605-rise:725-rise, 120:160] = (235, 38, 110)
            small = np.concatenate((im[:255], im[495:]))
            for group in (False, True):
                with self.subTest(rise=rise, grouped=group):
                    self.assertEqual(vision.measure(png(im), self.reference, extended=True,
                                                    group_patches=group),
                                     {'leftPx': 1, 'rightPx': 2, 'risePx': rise})
                    self.assertEqual(vision.measure(png(small), self.reference,
                                                    group_patches=group)['risePx'],
                                     None if rise == 244 else rise)

    def test_grouping_requires_a_single_complete_prism_and_a_visible_base(self):
        im = panel(0, 0, 27)
        im[388:402, 120:160] = 30
        self.assertIsNone(vision.measure(png(im), self.reference)['risePx'])

        def grouped(image):
            return vision.measure(png(image), self.reference, group_patches=True)

        self.assertEqual(grouped(im)['risePx'], 27)
        for name, rows, cols in [('second', slice(365, 485), slice(210, 250)),
                                 ('fragment', slice(485, 487), slice(125, 136))]:
            other = im.copy()
            other[rows, cols] = (235, 38, 110)
            with self.subTest(name=name):
                self.assertIsNone(grouped(other)['risePx'])
        im[436:] = 230
        self.assertIsNone(grouped(im)['risePx'])

    def test_extended_rejects_clipping_repeated_reference_and_wrong_layout(self):
        im = np.full((795, 320, 3), 230, np.uint8)
        im[255:375, 120:160] = (235, 38, 110)
        self.assertIsNone(vision.measure(png(im), self.reference, extended=True,
                                         group_patches=True)['risePx'])
        with self.assertRaisesRegex(ValueError, 'RGB'):
            vision.measure(png(im), self.reference)
        with self.assertRaisesRegex(ValueError, 'reference'):
            vision.measure(png(im), self.reference[:-1], extended=True, group_patches=True)
        im[495:] = self.reference
        with self.assertRaisesRegex(ValueError, 'repeated'):
            vision.measure(png(im), self.reference, extended=True, group_patches=True)

    def test_only_augmented_prompt_gets_values_or_relative_descriptions(self):
        values = dict(leftPx=0, rightPx=4, risePx=42)
        for protocol, common in paired.PROTOCOLS.items():
            prompts = paired.prompts(values, protocol)
            self.assertEqual(prompts['image'], common)
            added = prompts['imageWithPixels'].removeprefix(common)
            self.assertIn('Height above resting position: 42', added)
            self.assertEqual('well above' in added, protocol in ('described', 'landmarks', 'observations'))
            for label in vlm.STATES:
                self.assertNotIn(label, added)
        for value, description in [(None, 'unmeasured'), (-50, 'uncertain'), (2, 'near'), (5, 'uncertain')]:
            self.assertIn(description, paired.describe('risePx', value))

    def test_landmarks_keep_the_same_scale_and_mark_only_the_margins(self):
        for rise in (0, 40):
            original = panel(0, 1, rise)
            image = vision.rgb(vision.landmark_panel(png(original), 229), (480, 576))
            # The two views are 2x nearest-neighbour crops. The ticks stay
            # at the fixed table height irrespective of the measured rise.
            np.testing.assert_array_equal(image[:256:2, 48:432:2], original[44:172, 64:256])
            np.testing.assert_array_equal(image[272::2, 48:432:2], original[364:516, 64:256])
            for col in (0, 479):
                self.assertEqual(np.flatnonzero(image[:, col, 2]).tolist(), list(range(508, 518)))
        for y in (119, 269):
            with self.assertRaisesRegex(ValueError, 'reference'):
                vision.landmark_panel(png(original), y)

    def test_bad_reference_or_wrong_layout(self):
        with self.assertRaisesRegex(ValueError, 'table reference'):
            vision.reference_bottom(np.zeros_like(self.reference))
        im = panel(0, 0, 0)
        with self.assertRaisesRegex(ValueError, 'repeated'):
            vision.measure(png(im), im[255:])
        with self.assertRaisesRegex(ValueError, 'RGB'):
            vision.measure(png(im[:-1]), self.reference)

    def test_observation_rule_distinguishes_only_unambiguous_combinations(self):
        outcomes = {('flush', 'above'): 'air_held', ('space', 'near'): 'released_standing'}
        for sides in ('flush', 'space', 'unclear'):
            for height in ('above', 'near', 'unclear'):
                answer = vlm.from_observations(dict(sides=sides, height=height))
                self.assertEqual(answer['state'], outcomes.get((sides, height), 'unknown'))

    def test_agreement_can_only_keep_or_abstain(self):
        for state in (*vlm.STATES, 'unknown'):
            for pixel in (*vlm.STATES, 'unknown'):
                for consistent in (True, False, None):
                    row = {'state': state, 'cluesConsistent': consistent}
                    result = paired.agreement_only(row, pixel)
                    self.assertEqual(result, state if consistent and state == pixel else 'unknown')

    def test_conservative_pixel_comparator(self):
        for a, b, rise, expected in [(0, 0, 1, 'unknown'), (0, 0, 7, 'unknown'),
                                     (3, 3, 8, 'air_held'), (8, 9, 3, 'released_standing'),
                                     (0, 14, 35, 'unknown'), (11, 11, -10, 'unknown')]:
            self.assertEqual(vision.pixel_baseline(dict(leftPx=a, rightPx=b, risePx=rise)), expected)

    def test_combined_panel_sequence_distinguishes_closed_before_and_after_lift(self):
        samples = []
        options = dict(extended=True, group_patches=True, jaw_profile=True)
        for i, (gap, rise) in enumerate([(8, 0), (0, 0), (3, 244), (2, -3), (12, 3)]):
            image = self.cycle_image(finger_panel(gap, gap, height=74), rise)
            values = vision.measure_rgb(image, self.reference, **options)
            self.assertEqual(values, vision.measure(png(image), self.reference, **options))
            samples.append(vision.PanelSample('one', (i, i + .1), (i, i), vision.panel_pose(values)))
        self.assertEqual([s.pose for s in samples],
                         ['near_space', 'near_flush', 'above_flush', 'near_flush', 'near_space'])
        self.assertEqual(vision.cycle_candidates(samples),
                         ['unknown', 'unknown', 'air_held', 'lowered_closed', 'opened_after_lowering'])
        for invalid in (image[1:], image.astype(float), image[:, :, 0]):
            with self.assertRaisesRegex(ValueError, 'RGB'):
                vision.measure_rgb(invalid, self.reference, **options)

    def test_pose_holds_if_either_feature_is_ambiguous(self):
        for a, b, rise in [(None, 1, 0), (1, None, 0), (1, 1, None), (0, 1, -4),
                           (2, 2, 4), (5, 5, 2), (0, 12, -1), (9, 9, 8)]:
            self.assertEqual(vision.panel_pose(dict(leftPx=a, rightPx=b, risePx=rise)), 'unknown')

    def cycle_image(self, top, rise=0):
        image = np.full((795, 320, 3), 230, np.uint8)
        image[:240] = top[:240]
        image[605-rise:725-rise, 120:160] = (235, 38, 110)
        return image

    def shadow_panel(self, left=1, right=1, *, rise=35):
        image = self.cycle_image(finger_panel(left, right, tip=136), rise)
        # The background touches both outer edges at different heights.
        image[126:131, 24:120-left] = 85
        image[128:133, 200+right:292] = 85
        return image

    def test_wide_background_requires_paired_flush_evidence_at_both_thresholds(self):
        image = self.shadow_panel(rise=8)
        values, pose = vision.measure_cycle_panel(image, self.reference)
        self.assertEqual(values, dict(leftPx=None, rightPx=None, risePx=8))
        self.assertEqual(vision.pixel_baseline(values), 'unknown')
        self.assertEqual(pose, 'above_flush')
        self.assertEqual(vision.jaw_clearances(image[:240], profile=True), (None, None))
        for rise in (0, -8, 7):
            self.assertEqual(vision.measure_cycle_panel(
                self.shadow_panel(rise=rise), self.reference)[1], 'unknown')
        image[255:] = 230
        self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_background_cannot_turn_gaps_or_an_unrooted_strip_into_a_grip(self):
        for left, right in [(0, 4), (8, 0), (10, 10)]:
            self.assertEqual(vision.measure_cycle_panel(
                self.shadow_panel(left, right), self.reference)[1], 'unknown')
        for name, rows, cols, color in [
                ('no left root', slice(51, 58), slice(119, 139), 85),
                ('one wide side', slice(128, 133), slice(201, 292), 230),
                ('joined', slice(115, 117), slice(119, 201), 85),
                ('other root', slice(35, 96), slice(40, 55), 85),
                ('light left edge', slice(35, 136), slice(135, 139), 85),
                ('too few original rows', slice(100, 118), slice(72, 119), 85),
                ('interrupted original rows', slice(103, 136, 4), slice(72, 119), 85)]:
            image = self.shadow_panel()
            image[rows, cols] = color
            with self.subTest(name=name):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_dark_core_cannot_shrink_away_visible_gaps_in_the_original_image(self):
        for offset in (4, 10):
            image = self.shadow_panel()
            image[104:136, 119:139] = image[104:136, 181:201] = 230
            image[104:136, 119-offset:139-offset] = image[104:136, 181+offset:201+offset] = 85
            self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')
        image = self.shadow_panel()
        image[112:117, 130:139] = 230
        self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_background_recovery_requires_two_adjacent_thresholds(self):
        for intensity, expected in [(81, 'above_flush'), (82, 'unknown'), (85, 'unknown')]:
            image = self.shadow_panel()
            top = image[:240]
            top[np.all(top == 30, axis=2)] = intensity
            with self.subTest(intensity=intensity):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], expected)

    def test_short_overlap_can_show_space_but_cannot_supply_row_distances(self):
        for tip in (97, 100, 103):
            image = self.cycle_image(finger_panel(8, 18, tip=tip), rise=3)
            values, pose = vision.measure_cycle_panel(image, self.reference)
            self.assertEqual(values, dict(leftPx=None, rightPx=None, risePx=3))
            self.assertEqual(pose, 'near_space')
            self.assertEqual(vision.pixel_baseline(values), 'unknown')
            self.assertEqual(vision.cycle_candidates([
                vision.PanelSample('a', (0, 0), (0, 0), pose)]), ['unknown'])

    def test_off_center_space_requires_a_clear_pair_without_extending_measurements(self):
        for left, right in [(66, 20), (20, 66), (70, 50), (70, 10)]:
            image = self.cycle_image(finger_panel(left, right), rise=-3)
            values, pose = vision.measure_cycle_panel(image, self.reference)
            self.assertEqual(pose, 'near_space')
            self.assertEqual(values, dict(leftPx=None, rightPx=None, risePx=-3))
            self.assertEqual(vision.pixel_baseline(values), 'unknown')
            self.assertEqual(vision.jaw_clearances(image[:240], profile=True), (None, None))

    def test_off_center_space_rejects_excess_span_and_one_sided_or_distant_objects(self):
        for left, right, tip, rise in [
                (70, 51, 120, 0), (71, 10, 120, 0), (10, 71, 120, 0),
                (64, 7, 120, 0), (0, 65, 120, 0), (65, 20, 103, 0),
                (65, 20, 120, 4), (65, 20, 120, 35)]:
            image = self.cycle_image(finger_panel(left, right, tip=tip), rise=rise)
            with self.subTest(left=left, right=right, tip=tip, rise=rise):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_off_center_space_rejects_obstructions_and_inconsistent_rows(self):
        for name, rows, cols, color in [
                ('inner edge', slice(105, 108), slice(128, 131), 30),
                ('pink fragment', slice(103, 106), slice(116, 118), (235, 38, 110)),
                ('broken root', slice(51, 58), slice(50, 76), 230)]:
            image = self.cycle_image(finger_panel(66, 20))
            image[rows, cols] = color
            with self.subTest(name=name):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

        # Narrowing the block by one pixel puts these rows beyond the combined limit.
        for rows in (slice(100, 110), slice(103, 120, 4)):
            image = self.cycle_image(finger_panel(70, 50))
            image[rows, 140] = 230
            self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_off_center_space_rejects_occlusion_beyond_the_visible_object_patch(self):
        for y in (114, 154):
            image = self.cycle_image(finger_panel(66, 20, tip=158))
            image[y:y+2, 76:198] = 30
            with self.subTest(y=y):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_opening_needs_the_two_preceding_observations_even_with_tip_evidence(self):
        samples = []
        for i, (gap, tip, rise) in enumerate([(1, 120, 32), (2, 120, 0), (20, 100, 0)]):
            image = self.cycle_image(finger_panel(gap, gap, tip=tip), rise)
            _, pose = vision.measure_cycle_panel(image, self.reference)
            samples.append(vision.PanelSample('a', (i, i), (i, i), pose))
        self.assertEqual(vision.cycle_candidates(samples)[-1], 'opened_after_lowering')
        self.assertEqual(vision.cycle_candidates(samples[1:])[-1], 'unknown')

    def test_short_overlap_requires_both_tips_close_to_the_object_top(self):
        for left, right, tip in [(8, 8, 96), (7, 30, 100), (25, 1, 101), (0, 0, 103)]:
            image = self.cycle_image(finger_panel(left, right, tip=tip))
            self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')
        for rise in (4, -4, 40):
            image = self.cycle_image(finger_panel(20, 20, tip=100), rise=rise)
            self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')
        missing = self.cycle_image(finger_panel(20, 20, tip=100))
        missing[255:] = 230
        self.assertEqual(vision.measure_cycle_panel(missing, self.reference)[1], 'unknown')

    def test_thin_extensions_cannot_bridge_a_vertical_gap(self):
        for tip, extend_block, extend_jaws in [(93, True, False), (93, False, True),
                                               (89, True, True), (96, True, True)]:
            image = self.cycle_image(finger_panel(20, 20, tip=tip))
            if extend_block:
                image[96:100, 150] = (235, 38, 110)
            if extend_jaws:
                image[tip:tip+4, 100] = image[tip:tip+4, 212] = 30
            with self.subTest(tip=tip, block=extend_block, jaws=extend_jaws):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_short_overlap_rejects_spurious_tips_and_obstructions(self):
        for name, rows, cols, color in [
                ('detached', slice(55, 60), slice(90, 125), 230),
                ('uneven', slice(100, 104), slice(200, 220), 30),
                ('thin', slice(85, 100), slice(100, 115), 230),
                ('split tip', slice(94, 100), slice(108, 110), 230),
                ('dark sliver', slice(99, 112), slice(135, 137), 30),
                ('pink sliver', slice(102, 117), slice(190, 194), (235, 38, 110)),
                ('extra block', slice(110, 150), slice(240, 280), (235, 38, 110)),
                ('upper link', slice(74, 89), slice(120, 139), 30)]:
            image = self.cycle_image(finger_panel(20, 20, tip=100))
            image[rows, cols] = color
            with self.subTest(name=name):
                self.assertEqual(vision.measure_cycle_panel(image, self.reference)[1], 'unknown')

    def test_cycle_prefers_measured_rows_and_does_not_reinterpret_ambiguous_gaps(self):
        for gap, expected in [(0, 'near_flush'), (6, 'unknown'), (9, 'near_space')]:
            image = self.cycle_image(finger_panel(gap, gap))
            with patch.object(vision, '_tips_separated', side_effect=AssertionError):
                values, pose = vision.measure_cycle_panel(image, self.reference)
            self.assertEqual(pose, expected)
            self.assertEqual(values['leftPx'], gap)

    def test_cycle_does_not_skip_a_missing_unclear_or_skewed_slot(self):
        sample = vision.PanelSample
        high = sample('one', (0, .15), (0, 0), 'above_flush')
        low = sample('one', (2, 2), (2, 2), 'near_flush')
        opened = sample('one', (3, 3), (3, 3), 'near_space')
        for invalid in (None, sample('one', (1, 1), (1, 1), 'unknown'),
                        sample('one', (1, 1.16), (1, 1), 'near_flush'),
                        sample('one', (1, 1), (1, 1.16), 'near_flush')):
            self.assertEqual(vision.cycle_candidates([high, invalid, low, opened]),
                             ['air_held', 'unknown', 'unknown', 'unknown'])
        self.assertEqual(vision.cycle_candidates([high, low, None, opened])[-1], 'unknown')
        self.assertEqual(vision.cycle_candidates([high, opened])[-1], 'unknown')
        self.assertEqual(vision.cycle_candidates([None, high, low, opened])[-1], 'opened_after_lowering')

    def test_cycle_skew_includes_deadline_at_host_clock_scale(self):
        t = 388191.0
        for end, expected in [(t + .150, 'air_held'), (np.nextafter(t + .150, np.inf), 'unknown')]:
            for top, side in [((t, end), (t, t)), ((t, t), (t, end))]:
                sample = vision.PanelSample('one', top, side, 'above_flush')
                self.assertEqual(vision.cycle_candidates([sample]), [expected])

    def test_cycle_rejects_mixed_or_unordered_sources_across_gaps(self):
        sample = vision.PanelSample
        high = sample('one', (1, 1.1), (1, 1), 'above_flush')
        for invalid in (high, sample('two', (2, 2), (2, 2), 'near_flush'),
                        sample('one', (1.1, 1.2), (1.2, 1.2), 'near_flush'),
                        sample('one', (2, 2), (2, 1.9), 'near_flush'),
                        sample('one', (2, float('nan')), (2, 2), 'near_flush')):
            with self.assertRaises(ValueError):
                vision.cycle_candidates([high, None, invalid])


class PairingTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.ref = self.root / 'ref.png'
        self.out = self.root / 'run'
        self.ref.write_bytes(png(panel(10, 10, 0)[255:]))
        (self.root / 'inputs').mkdir()
        self.rows = []
        for i, data in enumerate([panel(0, 1, 20), panel(12, 18, 1)]):
            full = np.zeros((690, 1280, 3), np.uint8)
            full[45:600, 960:] = data
            full[0, 0] = i
            raw = png(full)
            (self.root / 'inputs' / f'{i}.png').write_bytes(raw)
            self.rows.append(dict(id=str(i), className=['air_held', 'released_standing'][i],
                                  inputSha256=hashlib.sha256(raw).hexdigest(), private='secret-marker'))
        self.save()

    def save(self):
        (self.root / 'source-key.json').write_text(json.dumps({'rows': self.rows}))

    def simulate(self, outputs, *, model=vlm.MODEL, record_memory=False):
        def answer(port, path, data=None):
            if path == '/api/tags':
                return {'models': [{'name': model, 'digest': vlm.pinned_digest(model)}]}
            if path == '/api/ps':
                return {'models': [{'name': model, 'digest': vlm.pinned_digest(model),
                                    'size': 1234, 'size_vram': 1200,
                                    'details': {'quantization_level': 'Q4_K_M'}}]}
            if path == '/api/version':
                return {'version': 'test'}
            self.assertEqual(path, '/api/chat')
            requests.append(data)
            state = next(states)
            if state is None:
                raise TimeoutError
            return {'done': True, 'done_reason': 'stop', 'model': model, 'message': {
                'role': 'assistant', 'content': json.dumps(dict(jaws='closed', base='gap', state=state))}}

        states = iter(outputs)
        requests = []
        with patch.object(vlm, 'request', side_effect=answer):
            result = paired.run(19538, self.root, self.ref, self.out, model=model,
                                record_memory=record_memory)
        return result, requests

    def test_landmarks_change_sent_hash_but_not_measurements_or_labels(self):
        old, originals = paired.prepare(self.root, self.ref, protocol='described')
        plan, sent = paired.prepare(self.root, self.ref, protocol='landmarks')
        for before, after in zip(old['cases'], plan['cases'], strict=True):
            key = after['id']
            self.assertNotEqual(originals[key], sent[key])
            self.assertEqual(after['sentSha256'], hashlib.sha256(sent[key]).hexdigest())
            self.assertEqual(dict(before, sentSha256=after['sentSha256']), after)
        for row in self.rows:
            row['className'] = 'table_supported_jaws_closed'
        self.save()
        other, again = paired.prepare(self.root, self.ref, protocol='landmarks')
        self.assertEqual(sent, again)
        self.assertEqual(other['prompt'], plan['prompt'])

    def test_landmarks_reject_duplicate_crops_even_if_the_detail_differs(self):
        raw = (self.root / 'inputs/0.png').read_bytes()
        with Image.open(BytesIO(raw)) as image:
            image.putpixel((962, 50), (127, 0, 0))
            image.save(self.root / 'inputs/1.png')
        self.rows[1]['inputSha256'] = hashlib.sha256((self.root / 'inputs/1.png').read_bytes()).hexdigest()
        self.save()
        paired.prepare(self.root, self.ref, protocol='described')
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            paired.prepare(self.root, self.ref, protocol='landmarks')

    @patch.object(vlm, 'request')
    def test_observations_keep_model_output_and_rule_separate(self, send):
        tags = {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST}]}

        def observation(sides, height):
            content = json.dumps(dict(sides=sides, height=height))
            return dict(done=True, done_reason='stop', model=vlm.MODEL,
                        message=dict(role='assistant', content=content))

        send.side_effect = [tags, {'version': 'test'}, observation('flush', 'near'),
                            observation('flush', 'above'), observation('flush', 'above'),
                            observation('space', 'near'), observation('unclear', 'near'),
                            observation('space', 'near'), tags]
        result = paired.run(19538, self.root, self.ref, self.out, protocol='observations')
        self.assertEqual(result['score']['image']['abstained'], 2)
        self.assertNotIn('inconsistent', result['score']['imageWithPixels'])
        self.assertEqual(result['score']['imageWithPixels']['correct'], 2)
        self.assertEqual(result['plan']['stateSource'], 'observationRule')
        for row in result['rows']:
            for arm in paired.ARMS:
                self.assertEqual(set(json.loads(row[arm]['rawContent'])), {'sides', 'height'})
                self.assertEqual(row[arm]['stateSource'], 'observationRule')
        self.assertEqual(result['score']['pixelsOnly']['correct'], 2)
        self.assertEqual(result['score']['withVsWithoutImage'],
                         dict(sameObservations=2, sameState=2, gained=[], lost=[]))
        first, second = result['rows']
        first['pixelsOnly'] = first['image']
        second['imageWithPixels'] = second['image']
        self.assertEqual(paired.summarize([first, second])['withVsWithoutImage'],
                         dict(sameObservations=0, sameState=0, gained=['0'], lost=['1']))
        for i, j in ((3, 4), (5, 7)):
            augmented = send.call_args_list[i].args[2]['messages'][0]
            no_image = send.call_args_list[j].args[2]['messages'][0]
            self.assertIn('images', augmented)
            self.assertEqual(no_image, dict(role='user', content=augmented['content']))
        for call in send.call_args_list[2:8]:
            data = call.args[2]
            self.assertEqual(data['format'], result['plan']['format'])
            self.assertNotIn('secret-marker', json.dumps(data))
            for state in vlm.STATES:
                self.assertNotIn(state, json.dumps(data['messages'][0]['content']))

    @patch.object(vlm, 'request')
    def test_text_only_failure_does_not_publish_a_partial_comparison(self, send):
        tags = {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST}]}
        answer = dict(done=True, done_reason='stop', model=vlm.MODEL, message=dict(
            role='assistant', content=json.dumps(dict(sides='flush', height='above'))))
        send.side_effect = [tags, {'version': 'test'}, answer, answer, TimeoutError()]
        with self.assertRaises(TimeoutError):
            paired.run(19538, self.root, self.ref, self.out, protocol='observations')
        self.assertEqual(send.call_count, 5)
        self.assertEqual(json.loads((self.out / 'failure.json').read_text())['arm'], 'pixelsOnly')
        self.assertFalse((self.out / 'evaluation.json').exists())
        self.assertEqual(len(list(self.out.glob('*-image*.json'))), 2)

    @patch.object(vlm, 'request')
    def test_observations_reject_state_or_invalid_field(self, send):
        for data in (dict(sides='flush', height='above', state='air_held'),
                     dict(sides='open', height='near'), dict(height='unclear')):
            send.return_value = dict(done=True, done_reason='stop', model=vlm.MODEL,
                                     message=dict(role='assistant', content=json.dumps(data)))
            with self.assertRaisesRegex(ValueError, 'invalid answer'):
                vlm.predict(19538, b'image', paired.OBSERVATIONS, observations=True)

    def test_controlled_pairs_counterbalance_and_no_truth_leak(self):
        outputs = ['unknown', 'air_held', 'air_held', 'released_standing']
        result, calls = self.simulate(outputs)
        self.assertEqual(len(calls), 4)
        self.assertEqual(result['score']['gained'], ['0'])
        self.assertEqual(result['score']['lost'], ['1'])
        self.assertEqual(result['score']['image']['abstained'], 1)
        self.assertEqual(result['score']['pixelRule']['correct'], 2)
        self.assertEqual(result['score']['agreementOnly'],
                         {'total': 2, 'correct': 1, 'abstained': 1, 'wrong': 0})
        self.assertFalse(result['plan']['controlEligible'])
        self.assertFalse(result['plan']['trainingEligible'])
        for a, b in [(0, 1), (3, 2)]:
            self.assertEqual(calls[a]['messages'][0]['content'], paired.QUESTION)
            self.assertTrue(calls[b]['messages'][0]['content'].startswith(paired.QUESTION + '\nOpenCV'))
            self.assertEqual(calls[a]['messages'][0]['images'], calls[b]['messages'][0]['images'])
        self.assertNotIn('secret-marker', json.dumps(calls))
        for row in self.rows:
            row['className'] = 'table_supported_jaws_closed'
        self.save()
        self.out = self.root / 'changed-truth'
        self.assertEqual(self.simulate(outputs)[1], calls)

    @patch.object(paired, 'loaded_model', side_effect=ValueError('missing snapshot'))
    def test_missing_requested_snapshot_preserves_individual_results_only(self, loaded):
        with self.assertRaisesRegex(ValueError, 'missing snapshot'):
            self.simulate(['unknown'] * 4, record_memory=True)
        loaded.assert_called_once_with(19538, vlm.MODEL)
        self.assertFalse((self.out / 'evaluation.json').exists())
        self.assertEqual(len(list(self.out.glob('*-image*.json'))), 4)

    def test_only_model_changes_between_runs(self):
        states = ['unknown', 'air_held', 'air_held', 'released_standing']
        small, calls = self.simulate(states)
        self.assertNotIn('loadedModel', small)
        self.out = self.root / 'large'
        model = 'qwen2.5vl:7b'
        large, other = self.simulate(states, model=model, record_memory=True)
        self.assertEqual(large['plan']['model'], model)
        self.assertNotEqual(small['plan']['digest'], large['plan']['digest'])
        self.assertEqual(small['plan']['cases'], large['plan']['cases'])
        self.assertEqual([dict(c, model=model) for c in calls], other)
        self.assertEqual(large['loadedModel'],
                         {'sizeBytes': 1234, 'vramBytes': 1200, 'quantization': 'Q4_K_M'})

    @patch.object(vlm, 'request')
    def test_unpinned_model_never_receives_image(self, send):
        with self.assertRaisesRegex(ValueError, 'unsupported'):
            vlm.predict(19538, b'image', model='unlisted')
        send.assert_not_called()
        send.return_value = {'models': [{'name': 'qwen2.5vl:7b', 'digest': vlm.DIGEST}]}
        with self.assertRaisesRegex(ValueError, 'expected local'):
            paired.run(19538, self.root, self.ref, self.out, model='qwen2.5vl:7b')
        send.assert_called_once_with(19538, '/api/tags')

    @patch.object(vlm, 'request')
    def test_wrong_response_model_or_runtime_digest_is_rejected(self, send):
        send.return_value = {'model': vlm.MODEL, 'message': {'content': '{}'}}
        with self.assertRaisesRegex(ValueError, 'unexpected model'):
            vlm.predict(19538, b'image', model='qwen2.5vl:7b')
        send.return_value = {'models': [{'name': vlm.MODEL, 'digest': 'bad'}]}
        with self.assertRaisesRegex(ValueError, 'pinned model'):
            paired.loaded_model(19538, vlm.MODEL)
        for size, vram in [(False, 0), (0, 0), (15, -1), (100, 101)]:
            send.return_value = {'models': [{'name': vlm.MODEL, 'digest': vlm.DIGEST,
                                             'size': size, 'size_vram': vram}]}
            with self.assertRaisesRegex(ValueError, 'memory counters'):
                paired.loaded_model(19538, vlm.MODEL)

    def test_timeout_on_second_arm_no_partial_score_or_retry(self):
        with self.assertRaises(TimeoutError):
            self.simulate(['air_held', None])
        self.assertTrue((self.out / '0-image.json').is_file())
        self.assertEqual(json.loads((self.out / 'failure.json').read_text())['arm'], 'imageWithPixels')
        self.assertFalse((self.out / 'evaluation.json').exists())
        with self.assertRaises(FileExistsError):
            self.simulate([])

    @patch.object(vlm, 'request')
    def test_duplicate_crop_before_model_query(self, send):
        raw = (self.root / 'inputs/0.png').read_bytes()
        with Image.open(BytesIO(raw)) as image:
            image.putpixel((1, 1), (127, 0, 0))
            image.save(self.root / 'inputs/1.png')
        self.rows[1]['inputSha256'] = hashlib.sha256((self.root / 'inputs/1.png').read_bytes()).hexdigest()
        self.save()
        with self.assertRaisesRegex(ValueError, 'duplicate detail'):
            paired.run(19538, self.root, self.ref, self.out)
        send.assert_not_called()

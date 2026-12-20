"""감독 M3 계측의 무물체 합성 장면과 보류 조건을 검사한다."""
import json
import unittest

import cv2
import numpy as np
from PIL import Image

from learning.m3_visual_measurement import FixedAnchor, baseline, check_motion, measure, summarize
from learning.open_side_approach import LEGACY_SIDE_VIEW, WIDE_SIDE_VIEW


def _views(dx=0, dy=0):
    side = np.full((1080, 1920, 3), 225, np.uint8)
    for x, y in ((1174, 338), (1234, 310)):
        cv2.circle(side, (x+dx, y+dy), 16, (85, 150, 97), -1)
    side[532+dy:577+dy, 829+dx:1045+dx] = 32
    cv2.circle(side, (859+dx, 552+dy), 10, (240, 200, 25), -1)
    cv2.circle(side, (1660, 729), 9, (240, 200, 25), -1)
    near = np.full((240, 320, 3), 220, np.uint8)
    left = np.array([(57, 20), (96, 20), (96, 111), (84, 111), (57, 50)])
    right = np.array([(254, 20), (216, 20), (216, 109), (228, 109), (254, 50)])
    for finger in (left, right):
        cv2.fillConvexPoly(near, finger, (37, 37, 37))
    return Image.fromarray(side), Image.fromarray(near)


def _read(dx=0, dy=0):
    return measure(*_views(dx, dy), LEGACY_SIDE_VIEW)


class VisualMeasurementTests(unittest.TestCase):
    def test_low_contrast_template_rejected_before_submission(self):
        side, near = _views()
        pixels = np.array(side)
        zone = pixels[675:783, 1607:1713]
        zone[zone[:, :, 0] == 225] = 194
        side = Image.fromarray(pixels)
        raw = measure(side, near, LEGACY_SIDE_VIEW)
        with self.assertRaisesRegex(ValueError, 'anchor_contrast'):
            FixedAnchor(side, 'pre', raw)
        self.assertNotIn('anchorFrameId', raw)

    def test_subpixel_colour_change_only_after_registered_start(self):
        side, near = _views()
        pixels = np.array(side)
        pixels[680:770, 1631:1700] = 225
        cv2.circle(pixels, (1666, 729), 9, (240, 200, 25), -1)
        before = Image.fromarray(pixels)
        start = measure(before, near, LEGACY_SIDE_VIEW)
        template = FixedAnchor(before, 'before', start)
        pixels[728:731, 1658] = 225
        changed = Image.fromarray(pixels)
        with self.assertRaisesRegex(ValueError, 'marker_changed'):
            measure(changed, near, LEGACY_SIDE_VIEW)
        tracked = measure(changed, near, LEGACY_SIDE_VIEW, anchor=template)
        self.assertGreater(tracked['colorAnchorX'], 1666)
        self.assertEqual(tracked['anchorX'], 1666)
        with self.assertRaisesRegex(ValueError, 'original_start'):
            baseline([tracked]*3)
        ref = baseline([start]*3)
        check_motion(ref, tracked)
        for update in (dict(colorAnchorX=1666.5), dict(anchorMargin=0), dict(anchorScore=.989)):
            with self.assertRaisesRegex(ValueError, 'registration'):
                check_motion(ref, dict(tracked, **update))
        with self.assertRaisesRegex(ValueError, 'reference_changed'):
            summarize(ref, [tracked, tracked, dict(tracked, anchorFrameId='other')])

    def test_one_pixel_translation_or_missing_anchor_stops(self):
        side, near = _views()
        anchor = FixedAnchor(side, 'pre', _read())
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            shifted = Image.fromarray(np.roll(np.array(side), (dy, dx), axis=(0, 1)))
            with self.assertRaisesRegex(ValueError, 'registration'):
                measure(shifted, near, LEGACY_SIDE_VIEW, anchor=anchor)
        side.paste((225, 225, 225), (1645, 713, 1674, 746))
        with self.assertRaisesRegex(ValueError, 'yellow_patch'):
            measure(side, near, LEGACY_SIDE_VIEW, anchor=anchor)

    def test_only_arm_and_jaw_features_are_needed(self):
        side, near = _views()
        sample = measure(side, near, LEGACY_SIDE_VIEW)
        self.assertEqual((sample['sideX'], sample['sideY']), (829, 554))
        self.assertAlmostEqual(sample['gap'], 133.5862, places=3)
        self.assertEqual(json.loads(json.dumps(sample, allow_nan=False)), sample)
        for x in (400, 640, 930):
            side.paste((235, 23, 106), (x, 723, x+55, 872))
            near.paste((235, 23, 106), (140, 145, 175, 178))
            self.assertEqual(measure(side, near, LEGACY_SIDE_VIEW), sample)

    def test_wrong_camera_contract_rejected(self):
        side, near = _views()
        for a, b, view in ((side, near, None), (side, near, WIDE_SIDE_VIEW),
                           (side.convert('RGBA'), near, LEGACY_SIDE_VIEW),
                           (side, near.convert('L'), LEGACY_SIDE_VIEW),
                           (near, side, LEGACY_SIDE_VIEW), (side.resize((960, 540)), near, LEGACY_SIDE_VIEW)):
            with self.subTest(view=view, modes=(a.mode, b.mode)), self.assertRaisesRegex(ValueError, 'view'):
                measure(a, b, view)

    def test_loss_of_either_forearm_marker_jaw_tip_or_anchor_holds(self):
        for box in ((1150, 305, 1198, 370), (1210, 280, 1260, 340), (848, 541, 871, 564),
                    (1645, 713, 1674, 746), (815, 530, 836, 577)):
            side, near = _views()
            side.paste((225, 225, 225), box)
            with self.subTest(box=box), self.assertRaises(ValueError):
                measure(side, near, LEGACY_SIDE_VIEW)

    def test_near_one_tip_covered_or_truncated_or_fingers_joined(self):
        for box, value in (((200, 0, 260, 145), 220), ((40, 80, 110, 130), 220),
                           ((80, 65, 245, 98), 25), ((92, 70, 111, 110), 32)):
            side, near = _views()
            near.paste((value, value, value), box)
            with self.subTest(box=box), self.assertRaises(ValueError):
                measure(side, near, LEGACY_SIDE_VIEW)

    def test_before_after_jitter_and_downward_motion(self):
        reference = baseline([_read(), _read(dy=1), _read(dy=-1)])
        self.assertEqual(reference['sideYSpread'], 2)
        self.assertEqual(summarize(reference, [_read(dy=y) for y in (1, 2, 1)])['motion'], 'unresolved')
        previous = None
        for dy in (0, 30, 66, 102):
            previous = check_motion(reference, _read(dy=dy), previous)
            self.assertEqual(previous['deltaY'], dy)
        end = summarize(reference, [_read(dy=y) for y in (101, 102, 103)])
        self.assertEqual(end['motion'], 'down')
        self.assertEqual((end['deltaY'], end['relativeDeltaY'], end['markDeltaY']), (102, 102, 102))
        self.assertEqual(end['gapDelta'], 0)

    def test_no_start_or_result_on_unstable_or_missing_observations(self):
        sample = _read()
        ref = baseline([sample]*3)
        for rows in ([], [sample]*2, [sample, sample, _read(dy=3)], [sample, None, sample],
                     [sample, sample, dict(sample, sideY=float('nan'))], [dict(sample, gap=True)]*3):
            with self.assertRaises(ValueError):
                baseline(rows)
            with self.assertRaises(ValueError):
                summarize(ref, rows)
        with self.assertRaisesRegex(ValueError, 'start_pose'):
            baseline([_read(dx=5)]*3)
        with self.assertRaisesRegex(ValueError, 'baseline'):
            check_motion(sample, sample)

    def test_detect_camera_drift_and_opening_change(self):
        sample = _read()
        ref = baseline([sample]*3)
        for altered in (dict(sample, anchorY=732), dict(sample, anchorX=1665),
                        dict(sample, rightX=sample['rightX']-5, gap=sample['gap']-5),
                        dict(sample, span=80), dict(sample, sideMode='other')):
            with self.assertRaises(ValueError):
                check_motion(ref, altered)
            with self.assertRaises(ValueError):
                summarize(ref, [altered]*3)
        marginal = dict(_read(dy=5), anchorY=731)
        self.assertEqual(summarize(ref, [marginal]*3)['motion'], 'unresolved')

    def test_reverse_jump_and_tracking_range(self):
        ref = baseline([_read()]*3)
        peak = check_motion(ref, _read(dy=18))
        recent = check_motion(ref, _read(dy=16), peak)
        for row, previous, why in ((_read(dy=-4), None, 'reverse'), (_read(dy=14), recent, 'reverse'),
                                   (_read(dy=67), None, 'jump'), (_read(dx=67), None, 'range'),
                                   (_read(dy=133), _read(dy=120), 'range')):
            with self.subTest(why=why), self.assertRaisesRegex(ValueError, why):
                check_motion(ref, row, previous)
        with self.assertRaisesRegex(ValueError, 'range'):
            summarize(ref, [_read(dy=133)]*3)

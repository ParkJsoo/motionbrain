"""상승 감독 관측을 합성 영상으로 검사한다. 장비·비공개 영상이 필요 없다."""
import json
import unittest

import cv2
import numpy as np
from PIL import Image

from learning import m3_return_vision as vision
from learning import m3_visual_measurement as descent
from learning.open_side_approach import LEGACY_SIDE_VIEW as VIEW, WIDE_SIDE_VIEW
from tests.test_m3_visual_measurement import _views


def scene(dx=0, dy=0, *, ax=1666, ay=730, mark=(35, 5)):
    side, near = _views(32+dx, 67+dy)
    pixels = np.asarray(side).copy()
    pixels[680:778, 1620:1690] = 225
    pixels[350+dy:400+dy, 1240+dx:1300+dx] = 225
    cv2.circle(pixels, (1269+dx, 377+dy), 16, (85, 150, 97), -1)
    pixels[599+dy:644+dy, 861+dx:945+dx] = 32
    for center in ((ax, ay), (861+dx+mark[0], 621+dy+mark[1])):
        cv2.circle(pixels, center, 9, (240, 200, 25), -1)
    return Image.fromarray(pixels), near


class ReturnVisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.side, cls.near = scene()
        cls.start = vision.measure(cls.side, cls.near, VIEW)
        cls.ref = vision.baseline([cls.start]*4)
        cls.anchor = vision.FixedAnchor(cls.side, 'fixed', cls.start)

    def sample(self, dx=0, dy=0, **kw):
        return vision.measure(*scene(dx, dy, **kw), VIEW, anchor=self.anchor)

    def test_admission_and_active_are_not_interchangeable(self):
        self.assertEqual(self.start['sideMode'], 'm3_return_start')
        self.assertEqual((self.start['sideX'], self.start['sideY']), (861, 621))
        self.assertNotIn('anchorFrameId', self.start)
        vision.check_motion(self.ref, self.start, self.start)
        registered = self.sample()
        self.assertEqual(registered['sideMode'], 'm3_return_registered')
        self.assertEqual(registered['anchorFrameId'], 'fixed')
        vision.check_motion(self.ref, registered, self.start)
        for fn in (lambda: vision.baseline([registered]*3),
                   lambda: vision.baseline([self.start]*2),
                   lambda: vision.check_motion(self.start, registered),
                   lambda: vision.check_motion(self.ref, self.start, registered),
                   lambda: vision.summarize(self.ref, [self.start]*3),
                   lambda: vision.summarize(self.ref, [registered]*2)):
            with self.assertRaises(ValueError):
                fn()

    def test_descent_profile_cannot_supply_start_or_template(self):
        side, near = _views()
        old = descent.measure(side, near, VIEW)
        template = descent.FixedAnchor(side, 'old', old)
        for fn in (lambda: vision.measure(side, near, VIEW),
                   lambda: vision.measure(self.side, self.near, VIEW, anchor=template),
                   lambda: descent.measure(self.side, self.near, VIEW, anchor=self.anchor),
                   lambda: vision.baseline([old]*3),
                   lambda: descent.baseline([self.start]*3),
                   lambda: vision.FixedAnchor(self.side, 'f', old),
                   lambda: vision.measure(*scene(dy=-4), VIEW),
                   lambda: vision.measure(self.side, self.near, WIDE_SIDE_VIEW)):
            with self.assertRaises(ValueError):
                fn()

    def test_static_pose_noise_and_first_rise(self):
        previous = vision.check_motion(self.ref, self.sample(dy=-1), self.start)
        self.assertEqual(previous['deltaY'], -1)
        for y, why in ((-2, 'rise_observed'), (-10, 'rise_observed'), (2, 'reverse_motion'),
                       (-67, 'height_reached_or_passed'), (5, 'reverse_motion')):
            with self.subTest(y=y), self.assertRaisesRegex(ValueError, why):
                vision.check_motion(self.ref, self.sample(dy=y), previous)

    def test_one_displaced_point_also_stops_and_does_not_prove_rise(self):
        sample = self.sample(dy=-2, mark=(35, 7))
        with self.assertRaisesRegex(ValueError, 'motion_uncertain'):
            vision.check_motion(self.ref, sample)
        self.assertEqual(vision.summarize(self.ref, [sample]*3)['motion'], 'unresolved')
        with self.assertRaisesRegex(ValueError, 'motion_uncertain'):
            vision.check_motion(self.ref, self.sample(dx=-2))
        with self.assertRaisesRegex(ValueError, 'tracking_jump'):
            vision.check_motion(self.ref, self.sample(dy=-78), self.start)

    def test_two_pixel_step_across_baseline_stops_even_with_intermediate_pair(self):
        for dx, dy, reason in ((0, 1, 'rise_observed'), (0, -1, 'reverse_motion'),
                               (1, 0, 'motion_uncertain'), (-1, 0, 'motion_uncertain')):
            with self.subTest(dx=dx, dy=dy):
                dispatch = vision.measure(*scene(dx, dy), VIEW)
                opposite = self.sample(-dx, -dy)
                middle = vision.check_motion(self.ref, self.sample(), dispatch)
                for previous in (dispatch, self.sample(dx, dy), middle):
                    with self.assertRaisesRegex(ValueError, reason):
                        vision.check_motion(self.ref, opposite, previous)

    def test_previous_corrected_y_or_marker_alone_stops(self):
        sample = self.sample()
        for delta in (dict(anchorY=1), dict(markY=1), dict(markX=.5)):
            key, amount = next(iter(delta.items()))
            first = dict(sample, **{key: sample[key]+amount})
            second = dict(sample, **{key: sample[key]+amount-2})
            with self.subTest(key=key):
                vision.check_motion(self.ref, first)
                vision.check_motion(self.ref, second)
                with self.assertRaisesRegex(ValueError, 'motion_uncertain'):
                    vision.check_motion(self.ref, second, first)

    def test_boundaries_and_changed_registration(self):
        s = self.sample()
        for edits in (dict(colorAnchorX=1666.5), dict(anchorScore=.989), dict(anchorMargin=.009),
                      dict(anchorFrameId='other'), dict(anchorY=732), dict(anchorX=True),
                      dict(markX=float('nan')), dict(gap=0)):
            with self.subTest(edits=edits), self.assertRaises(ValueError):
                vision.check_motion(self.ref, dict(s, **edits), s)
        with self.assertRaisesRegex(ValueError, 'anchor_replaced'):
            vision.summarize(self.ref, [s, dict(s, anchorFrameId='other'), s])
        with self.assertRaisesRegex(ValueError, 'scene_unstable'):
            vision.summarize(self.ref, [s, self.sample(dy=-2), s])
        with self.assertRaisesRegex(ValueError, 'anchor_changed'):
            vision.measure(*scene(ax=1668), VIEW)
        with self.assertRaisesRegex(ValueError, 'anchor_registration'):
            self.sample(ax=1667)

    def test_hidden_tip_missing_finger_and_low_contrast_template_refused(self):
        for index, box in ((0, (885, 610, 910, 642)), (0, (1650, 710, 1680, 750)),
                           (1, (50, 0, 140, 145)), (1, (212, 55, 261, 129))):
            pair = scene()
            pair[index].paste((225, 225, 225), box)
            with self.subTest(box=box), self.assertRaises(ValueError):
                vision.measure(*pair, VIEW, anchor=self.anchor)
        pixels = np.array(self.side)
        zone = pixels[675:783, 1607:1713]
        zone[zone[:, :, 0] == 225] = 194
        side = Image.fromarray(pixels)
        with self.assertRaisesRegex(ValueError, 'anchor_contrast'):
            vision.FixedAnchor(side, 'low', vision.measure(side, self.near, VIEW))

    def test_after_off_comparison_is_not_an_arrival_claim(self):
        for dy, motion in ((0, 'unresolved'), (-1, 'unresolved'), (3, 'down'),
                           (-6, 'up'), (-67, 'up'), (-70, 'up')):
            with self.subTest(dy=dy):
                end = vision.summarize(self.ref, [self.sample(dy=dy)]*4)
                self.assertEqual(end['motion'], motion)
                self.assertEqual(end['targetSideY'], 554.)
                self.assertEqual(end['heightErrorPx'], dy+67)
                self.assertEqual(end['targetPassed'], dy < -67)
                self.assertFalse(end['physicalArrivalVerified'])
                self.assertEqual(json.loads(json.dumps(end, allow_nan=False)), end)

"""현재 구도 M3 감독 상승의 원본 계측과 첫 변화 취소를 합성 영상으로 확인한다."""
from copy import deepcopy
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from PIL import Image

from learning import m3_pose_return_vision as vision
from learning import m3_return_vision as previous
from learning import m3_sample_vision as descent
from learning.open_side_approach import LEGACY_SIDE_VIEW as VIEW, WIDE_SIDE_VIEW
from tests.test_m3_current_view import pair, sloped
from tests.test_m3_return_vision import scene as old_scene
from tests.test_m3_sample_registration import textured
from tests.test_m3_trial import NEW


def scene(dx=0, dy=0, *, sticker='heart'):
    side, near = textured()
    pixels = np.array(side)
    pixels[240:810, 600:1320] = 225
    x, y = 828+dx, 700+dy
    axis, normal = np.array([.6, -.8]), np.array([.8, .6])
    origin = np.array([x, y])
    corners = [origin, origin + 49*normal, origin + 49*normal + 235*axis, origin + 235*axis]
    cv2.fillConvexPoly(pixels, np.rint(corners).astype(np.int32), (31, 31, 31))
    cv2.line(pixels, (x+5, y+4), (x+7, y+9), (31, 31, 31), 1)
    if sticker == 'heart':
        points = [(-11, -3), (-10, -7), (-6, -10), (-3, -9), (0, -5),
                  (3, -9), (6, -10), (10, -7), (11, -3), (9, 2), (0, 7), (-9, 2)]
        polygon = np.array([origin+[42, 12]+u*axis+v*normal for u, v in points])
        cv2.fillPoly(pixels, [np.rint(polygon).astype(np.int32)], (240, 200, 25))
    elif sticker == 'circle':
        cv2.circle(pixels, (x+41, y+11), 9, (240, 200, 25), -1)
    for center in ((1131, 422), (1187, 382)):
        cv2.circle(pixels, center, 16, (85, 150, 97), -1)
    pixels[672:802, 1515:1645] = np.asarray(side)[670:800, 1510:1640]
    return Image.fromarray(pixels), Image.fromarray(np.roll(np.asarray(near), 1, axis=0))


def fit(side, near):
    idle = vision.IdleReference('s', NEW, 9.)
    for i in range(4):
        p = pair(i)
        idle.add(side, near, VIEW, p, clock=lambda: p['decidedAt'])
    return idle


class PoseReturnTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.side, cls.near = scene()
        cls.idle = fit(cls.side, cls.near)
        cls.entry = [dict(pair(i), features=vision.measure(cls.side, cls.near, VIEW, idle=cls.idle))
                     for i in range(4, 8)]
        cls.ref = vision.baseline([p['features'] for p in cls.entry])
        cls.start = cls.entry[-1]['features']
        cls.anchor = vision.FixedAnchor(cls.side, cls.entry[-1]['frameId'], cls.start)
        cls.active = vision.measure(cls.side, cls.near, VIEW, idle=cls.idle, anchor=cls.anchor)

    def registered(self, **kwargs):
        return vision.measure(*scene(**kwargs), VIEW, idle=self.idle, anchor=self.anchor)

    def test_four_new_pairs_after_frozen_idle_and_bound_background(self):
        calibration = self.idle.pairs
        entry = deepcopy(self.entry)

        def verify():
            return vision.verify_idle_entry(calibration, entry, 's', NEW, 9.)

        self.assertTrue(self.idle.ready)
        self.assertEqual(verify(), self.ref['idleReference'])
        self.assertEqual(self.ref['pairCount'], 4)
        self.assertEqual((self.ref['sideX'], self.ref['sideY']), (828, 699))
        self.assertEqual(self.ref['idleReference']['firstFrameId'], pair(0)['frameId'])
        self.assertEqual(self.ref['background']['measurementDrift'], 0.)
        with self.assertRaises(ValueError):
            self.idle.add(self.side, self.near, VIEW, pair(9), clock=lambda: 11.)
        for change in (dict(session='other'), dict(frameId=calibration[1]['frameId']),
                       dict(nearFrameId=calibration[2]['nearFrameId']), dict(activeCommandId='busy'),
                       dict(decidedAt=12.0)):
            with self.subTest(change=change), patch.dict(entry[2], change), self.assertRaises(ValueError):
                verify()
        for args in ((calibration[1:], entry, 's', NEW, 9.), (calibration, entry[1:], 's', NEW, 9.),
                     (calibration, entry, 's', 'changed', 9.), (calibration, entry, 's', NEW, 10.)):
            with self.assertRaises(ValueError):
                vision.verify_idle_entry(*args)
        for change in (dict(idleScore=.989), dict(idleMargin=.009), dict(controlEligible=True),
                       dict(trainingEligible=True)):
            altered = [dict(calibration[0], **change)] + calibration[1:]
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.verify_idle_entry(altered, entry, 's', NEW, 9.)
        self.assertEqual(verify(), self.ref['idleReference'])

    def test_anchor_is_identified_in_current_image_then_locked(self):
        shifted = self.side.copy()
        shifted.paste(self.side.crop((1515, 672, 1643, 802)), (1517, 672))
        idle = fit(shifted, self.near)
        observed = vision.measure(shifted, self.near, VIEW, idle=idle)
        self.assertAlmostEqual(observed['anchorX'] - self.start['anchorX'], 2.)
        with self.assertRaises(ValueError):
            vision.measure(self.side, self.near, VIEW, idle=idle)
        with self.assertRaises(ValueError):
            vision.measure(shifted, self.near, VIEW, idle=self.idle)

    def test_one_return_marker_pixel_on_a_diagonal_step(self):
        from learning.m3_sample_marker import _inside
        mark = np.zeros((57, 64), bool)
        mark[35:44, 40:51] = True
        mark[42, 51] = True
        contour = np.zeros_like(mark, dtype=np.uint8)
        contour[:44, :51] = 255
        contour[:42, 51] = 255
        jaw = contour.astype(bool)
        normal = np.array([.8, .6])
        line = np.array([51, 14]) @ normal
        self.assertFalse(_inside(mark, contour, line-.45, normal))
        self.assertTrue(_inside(mark, contour, line-.45, normal, jaw=jaw))
        self.assertFalse(_inside(mark, contour, line-.71, normal, jaw=jaw))
        for i, j in ((41, 51), (42, 50)):
            changed = jaw.copy()
            changed[i, j] = False
            self.assertFalse(_inside(mark, contour, line-.45, normal, jaw=changed))
        mark[41, 51] = True
        self.assertFalse(_inside(mark, contour, line-.45, normal, jaw=jaw))
        mark[41, 51] = False
        mark[43, 51] = True
        self.assertFalse(_inside(mark, contour, line-.45, normal, jaw=jaw))

    def test_separate_diagonal_color_singletons_only_on_measured_edge(self):
        from learning.m3_sample_marker import _return_body
        # 4방향으로는 분리되지만 8방향으로는 한 성분인 원본 마스크
        y, x = np.indices((57, 64))
        normal = np.array([.8, .6])
        lower = 48.75
        contour = np.uint8(.8*x + .6*(y-28) < lower)*255
        body = np.zeros_like(contour, dtype=bool)
        body[25:42, 30:51] = True
        mark = body.copy()
        mark[42, 51] = True
        expected = mark.copy()
        expected[42, 51] = False
        jaw = contour > 0
        original = mark.copy()
        np.testing.assert_array_equal(_return_body(mark, contour, jaw, lower, normal), expected)
        np.testing.assert_array_equal(mark, original)
        lost = jaw.copy()
        lost[42, 50] = False
        with self.assertRaises(ValueError):
            _return_body(mark, contour, lost, lower, normal)
        for extra in ((43, 51), (24, 29), (43, 52)):
            damaged = mark.copy()
            damaged[extra] = True
            with self.assertRaises(ValueError):
                _return_body(damaged, contour, jaw, lower, normal)

    def test_return_requires_interior_anchor_pixel_even_when_previous_pixel_remains(self):
        side = self.side.copy()
        side.putpixel((1590, 739), (225, 225, 225))
        with self.assertRaisesRegex(ValueError, 'm3_anchor_identity_changed'):
            vision.measure(side, self.near, VIEW, idle=self.idle)

    def test_no_prior_profile_or_transformed_input(self):
        old = previous.measure(*old_scene(), VIEW)
        for fn in (lambda: vision.measure(self.side, self.near, VIEW),
                   lambda: vision.measure(self.side, self.near, VIEW, idle=self.idle, source={}),
                   lambda: vision.measure(self.side, self.near, WIDE_SIDE_VIEW, idle=self.idle),
                   lambda: vision.measure(*old_scene(), VIEW, idle=self.idle),
                   lambda: vision.measure(*sloped(), VIEW, idle=self.idle),
                   lambda: vision.measure(*scene(dy=-2), VIEW, idle=self.idle),
                   lambda: vision.measure(self.side, self.near, VIEW, idle=vision.IdleReference('s', NEW, 9.)),
                   lambda: vision.IdleReference('s', NEW, 9., current_view=False),
                   lambda: vision.FixedAnchor(self.side, 'bad', old),
                   lambda: vision.baseline([self.active]*4), lambda: previous.baseline([self.start]*4),
                   lambda: descent.baseline([self.start]*4), lambda: vision.summarize(self.ref, [self.start]*4),
                   lambda: vision.check_motion(vision.baseline([self.start]*3), self.active),
                   lambda: vision.check_motion(self.ref, self.start, self.active)):
            with self.assertRaises(ValueError):
                fn()

    def test_changed_forearm_finger_anchor_heart_and_background_are_rejected(self):
        for index, box in ((0, (851, 689, 887, 733)), (0, (1110, 400, 1150, 450)),
                           (0, (1570, 710, 1610, 760)), (1, (50, 0, 140, 145)), (1, (212, 55, 261, 129))):
            views = [self.side.copy(), self.near.copy()]
            views[index].paste((225, 225, 225), box)
            with self.subTest(box=box), self.assertRaises(ValueError):
                vision.measure(*views, VIEW, idle=self.idle, anchor=self.anchor)
        with self.assertRaises(ValueError):
            self.registered(sticker='circle')
        shifted = Image.fromarray(np.roll(np.asarray(self.side), 1, axis=1))
        shifted.paste(self.side.crop((550, 80, 1666, 880)), (550, 80))
        with self.assertRaisesRegex(ValueError, 'registration'):
            vision.measure(shifted, self.near, VIEW, idle=self.idle, anchor=self.anchor)
        with patch.object(vision, '_start_span', return_value=self.start['span']+2), self.assertRaises(ValueError):
            vision.measure(self.side, self.near, VIEW, idle=self.idle)

    def test_registration_integrity_and_limits(self):
        s = self.active
        for change in (dict(firstGraySha256='f'*64), dict(measurementDrift=.5), dict(relativeDrift=.5),
                       dict(cornerDrift=float('nan')), dict(quadrants=[800, 0, 0, 0]),
                       dict(matrix=[[1., 0., .5], [0., 1., 0.]])):
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.check_motion(self.ref, dict(s, background=dict(s['background'], **change)), s)
        for change in (dict(idleReference=dict(s['idleReference'], session='other')), dict(anchorFrameId='b'),
                       dict(colorAnchorX=s['anchorX']+.5), dict(anchorCoreX=s['anchorX']+.5),
                       dict(anchorScore=.989), dict(anchorMargin=.009), dict(anchorY=s['anchorY']+1),
                       dict(markX=float('nan')), dict(sideX=549), dict(markY=880), dict(span=s['span']+9),
                       dict(jawPose=None), dict(leftY=s['leftY']+2), dict(sourceSide={})):
            with self.subTest(change=change), self.assertRaises(ValueError):
                vision.check_motion(self.ref, dict(s, **change), s)

    def test_rise_reverse_lateral_and_jump_immediately_stop(self):
        vision.check_motion(self.ref, self.start, self.start)
        first = vision.check_motion(self.ref, self.registered(dy=-1), self.start)
        self.assertEqual(first['deltaY'], -1)
        for shift, reason in ((dict(dy=-2), 'rise_observed'), (dict(dy=2), 'reverse_motion'),
                              (dict(dx=2), 'motion_uncertain'), (dict(dy=-71), 'tracking_jump')):
            with self.subTest(shift=shift), self.assertRaisesRegex(ValueError, reason):
                vision.check_motion(self.ref, self.registered(**shift), first)
        with self.assertRaisesRegex(ValueError, 'height_reached_or_passed'):
            vision.check_motion(self.ref, self.registered(dy=-97))

    def test_absolute_and_relative_disagreement_cannot_continue(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction), self.assertRaisesRegex(ValueError, 'motion_uncertain'):
                before = self.registered(dy=direction)
                # 절대 이동량은 1.5px, 고정점 기준 이동량은 2px이다.
                changed = dict(before, sideY=before['sideY']+direction*.5, anchorY=738-direction*.5)
                vision.check_motion(self.ref, changed, self.start)
            with self.assertRaises(ValueError):
                vision.check_motion(self.ref, dict(self.active, markY=self.active['markY']+2*direction))

    def test_two_pixels_from_dispatch_after_an_intermediate_pair(self):
        dispatch = vision.measure(*scene(dy=1), VIEW, idle=self.idle)
        middle = vision.check_motion(self.ref, self.active, dispatch)
        with self.assertRaisesRegex(ValueError, 'rise_observed'):
            vision.check_motion(self.ref, self.registered(dy=-1), middle)

    def test_nonadjacent_two_pixel_change_and_lost_history_stop(self):
        first = vision.check_motion(self.ref, self.registered(dy=-1), self.start)
        middle = vision.check_motion(self.ref, self.active, first)
        with self.assertRaisesRegex(ValueError, 'motion_uncertain'):
            vision.check_motion(self.ref, self.registered(dy=1), middle)
        for bounds in (None, [], [[0, 1]]*6, [[float('nan'), 0]]*6):
            with self.subTest(bounds=bounds), self.assertRaisesRegex(ValueError, 'range_missing'):
                vision.check_motion(self.ref, self.active, dict(middle, motionBounds=bounds))

    def test_after_off_comparison_only(self):
        for dy, motion in ((0, 'unresolved'), (-2, 'up'), (2, 'down'), (-98, 'up')):
            report = vision.summarize(self.ref, [self.registered(dy=dy)]*4)
            self.assertEqual(report['motion'], motion)
            self.assertEqual(report['heightErrorPx'], dy+97)
            self.assertEqual(report['targetPassed'], dy < -97)
            self.assertFalse(report['physicalArrivalVerified'])
            self.assertEqual(json.loads(json.dumps(report, allow_nan=False)), report)
        with self.assertRaisesRegex(ValueError, 'scene_unstable'):
            vision.summarize(self.ref, [self.active, self.registered(dy=-2), self.active])

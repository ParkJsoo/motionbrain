"""실물 사진 없이 근접 턱 재생의 검출과 보류 조건을 검사한다."""
import unittest

import cv2
import numpy as np
from PIL import Image

from learning.near_gripper_tip_observer import NearGripperTipObserver
from learning.open_side_approach import LEGACY_SIDE_VIEW
from learning.perception_geometry import near_geometry
from learning.perception_replay import analyze


def scene(shift=0):
    """두 회전축이 안쪽으로 움직일 때 아래로 내려오는 턱과 고정된 기둥."""
    rgb = np.full((240, 320, 3), 190, np.uint8)
    rgb[5:34, 122:198] = (190, 150, 30)
    rgb[112:216, 129:191] = (240, 35, 94)
    for sign in (1, -1):
        x, y = 160-sign*(105-shift), 58+shift
        cv2.line(rgb, (x, y), (160, 36), (45,)*3, 15)
        cv2.circle(rgb, (x, y), 15, (45,)*3, -1)
        cv2.circle(rgb, (x, y), 7, (125,)*3, -1)
        polygon = [(x+sign*dx, y+dy) for dx, dy in (
            (-5, 12), (24, 12), (40, 101), (34, 109), (26, 109), (19, 101))]
        cv2.fillPoly(rgb, [np.array(polygon)], (45,)*3)
    return Image.fromarray(rgb)


class LinkedJawTests(unittest.TestCase):
    def test_gap_and_object_offset_follow_both_jaws(self):
        for shift in (0, 12, 16):
            with self.subTest(shift=shift):
                im = scene(shift)
                g, mask = near_geometry(im)
                self.assertEqual(g['nearMethod'], 'linked_jaws_v1')
                self.assertEqual(g['pivots'], [[55+shift, 58+shift], [265-shift, 58+shift]])
                self.assertEqual(g['tipBottomY'], [167+shift]*2)
                self.assertAlmostEqual(g['gap'], 150-2*shift, delta=1)
                self.assertLess(g['innerGap'], g['gap'])
                self.assertAlmostEqual(g['objectOffsetFromBottomPx'][0], -.5, delta=.1)
                self.assertEqual(g['objectOffsetFromBottomPx'][1], -3.5-shift)
                self.assertEqual(int(mask.sum()), 62*104)

    def test_reject_occlusions_wrong_linkage_and_ambiguous_target(self):
        for case, rect, color in [
            ('mount', (120, 0, 200, 33), 'white'),
            ('missing_pivot', (46, 49, 64, 68), 'black'),
            ('second_pivot', (70, 49, 81, 60), 'white'),
            ('missing_jaw', (40, 100, 114, 200), 'white'),
            ('severed_link', (35, 90, 115, 95), 'white'),
            ('severed_ring', (20, 67, 120, 69), 'white'),
            ('split', (35, 120, 115, 140), 'white'),
            ('side_obstruction', (35, 130, 115, 145), 'black'),
            ('hanging_fragment', (110, 135, 121, 152), 'black'),
            ('second_object', (105, 135, 120, 186), (240, 35, 94)),
            ('object_hidden', (125, 106, 198, 223), 'white'),
            ('object_strip', (120, 120, 200, 219), 'white'),
            ('object_clipped', (129, 215, 191, 238), (240, 35, 94)),
        ]:
            with self.subTest(case=case):
                im = scene()
                im.paste(color, rect)
                with self.assertRaises(ValueError):
                    near_geometry(im)

    def test_attached_line_is_not_an_inner_edge(self):
        im = scene()
        im.paste('black', (85, 165, 118, 166))
        im.paste('black', (202, 165, 235, 166))
        with self.assertRaisesRegex(ValueError, 'near_linkage_(edge_unsupported|tip_obscured)'):
            near_geometry(im)

    def test_symmetric_cuts_cannot_replace_the_tips(self):
        for y in (156, 163):
            im = scene()
            for x in (20, 200):
                im.paste('white', (x, y, x+100, 200))
            with self.subTest(y=y), self.assertRaisesRegex(ValueError, 'near_linkage_(length|tip_obscured)'):
                near_geometry(im)

    def test_replay_recovery_does_not_change_policy_or_allow_close(self):
        class Policy:
            def observe(self, side, near):
                raw = cv2.imencode('.png', np.asarray(near)[:, :, ::-1])[1].tobytes()
                NearGripperTipObserver(policy_version=3).observe(raw)
                raise AssertionError('policy unexpectedly accepted linked jaws')

        p = Policy()
        p.view_id = LEGACY_SIDE_VIEW
        p.anchor = dict(sideBox=[900, 600, 55, 195])
        vote = dict(action='hold', reason='two_view_landmarks_unavailable', eligibleActions=['gripper/close'])
        g, _, _, features, failure, verdict = analyze(p, Image.new('RGB', (1920, 1080)), scene(), vote, True)
        self.assertEqual(g['primaryNearFailure'], 'near_tip_missing_or_ambiguous')
        self.assertEqual(failure, g['primaryNearFailure'])
        self.assertIsNone(features)
        self.assertTrue(verdict['unmeasured'])
        self.assertNotIn('beforeRegistration', verdict)

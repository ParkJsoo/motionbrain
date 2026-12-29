"""합성 원본에서 후반 판독과 기존 접근 관측을 구분한다."""
import copy
import unittest

import cv2
import numpy as np

from learning import postclose_cycle as cycle
from learning.near_gripper_tip_observer import (NearGripperTipObserver, POSTCLOSE_SCHEMA,
                                                 validate_observation)
from learning.stationary_pick_policy import stationary_pick_evidence


def near_image(*, left=131, right=189, end=182):
    image = np.full((240, 320, 3), 180, np.uint8)
    image[98:160, 140:180] = (100, 20, 240)
    for x in (left, right):
        image[10:end, x-8:x+8] = 30
    return image


def jpeg(image):
    return cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 99])[1].tobytes()


def side_image(*, offset=32, groove=85, mark=True, rise=0):
    rgb = np.full((1080, 1920, 3), 180, np.uint8)
    rgb[650-rise:830-rise, 900:954] = (240, 20, 100)
    x = 900-offset
    for u, v in ((x+392, 593), (x+456, 562)):
        cv2.circle(rgb, (u, v-rise), 15, (85, 150, 97), -1)
    rgb[700-rise:736-rise, x:x+268] = 30
    if groove:
        rgb[700-rise:736-rise, x+5:x+7] = groove
    if mark:
        cv2.circle(rgb, (x+20, 718-rise), 7, (205, 166, 40), -1)
    return rgb


def decode(t, rgb, raw):
    clock = dict(sourceEarliest=t, sourceLatest=t+.02, availableAt=t+.05)
    sample = dict(frameId=f's:{round(t*100)}', nearFrameId=f'n:{round(t*100)}',
                  decidedAt=t+.1, extClock=clock, nearClock=clock.copy())
    return cycle.prism_pair(rgb, raw, 180, cycle.LEGACY_SIDE_VIEW, sample)


class ClosedGripperTests(unittest.TestCase):
    def test_postclose_profile_is_separate_from_existing_observers(self):
        raw = jpeg(near_image())
        for version, binding in (
            (3, '2a50c4c61385482c41941f8b5b037957cd5539ec7bdcdd4ce6ca642acf454f39'),
            (4, 'b3b2e3cf8c9424be10bcdd6d8861d0a6b5a465f4a1022f1f94cf53377f7fed81'),
        ):
            observer = NearGripperTipObserver(policy_version=version)
            self.assertEqual(observer.binding, binding)
            with self.assertRaisesRegex(ValueError, 'near_tip_missing_or_ambiguous'):
                observer.observe(raw)
        observer = NearGripperTipObserver(policy_version=5)
        obs = observer.observe(raw)
        self.assertEqual(obs['schemaVersion'], POSTCLOSE_SCHEMA)
        self.assertEqual(validate_observation(obs)[2], 58)
        self.assertFalse(obs['contactVerified'] or obs['graspVerified'] or obs['forceVerified'])
        for key in ('policySha256', 'observationContractSha256', 'landmarkContract'):
            with self.assertRaises(ValueError):
                validate_observation(dict(obs, **{key: binding}))
        short = NearGripperTipObserver(policy_version=3).observe(jpeg(near_image(end=125)))
        forged = dict(obs)
        for key in ('schemaVersion', 'policySha256', 'observationContractSha256', 'landmarkContract'):
            forged[key] = short[key]
        with self.assertRaisesRegex(ValueError, 'near_profile_component_changed'):
            validate_observation(forged)
        for box in ([123, 35, 16, 145], [30, 35, 16, 147], [123, 56, 16, 126]):
            moved = copy.deepcopy(obs)
            moved['components']['left']['bbox'] = box
            with self.assertRaisesRegex(ValueError, 'near_profile_component_changed'):
                validate_observation(moved)

    def test_center_mount_is_not_a_jaw_or_an_inferred_tip(self):
        image = near_image()
        image[8:33, 130:190] = (10, 165, 210)
        image[47:60, 150:163] = 30
        raw = jpeg(image)
        with self.assertRaisesRegex(ValueError, 'near_tip_missing_or_ambiguous'):
            NearGripperTipObserver(policy_version=5).observe(raw)
        obs = decode(2., side_image(), raw)['near']
        self.assertEqual(obs['excludedMountBox'], [150, 47, 13, 13])
        self.assertEqual(validate_observation(obs)[2], 58)
        self.assertFalse(obs['contactVerified'] or obs['graspVerified'])
        for box in ([150, 47, 13, 19], [145, 47, 17, 13], [150, 47, 9, 13], [159, 47, 2, 2]):
            with self.assertRaisesRegex(ValueError, 'near_mount_geometry_changed'):
                validate_observation(dict(obs, excludedMountBox=box))
        observer = NearGripperTipObserver(policy_version=6)
        for y, yy, x, xx, value in (
            (8, 33, 130, 190, 180), (45, 60, 144, 163, 30), (47, 60, 145, 163, 30),
            (47, 60, 160, 163, 180), (70, 90, 50, 64, 30), (35, 190, 180, 200, 180),
            (55, 70, 150, 163, 30), (35, 190, 40, 55, 30),
        ):
            changed = image.copy()
            changed[y:yy, x:xx] = value
            with self.subTest(region=(y, yy, x, xx)), self.assertRaises(ValueError):
                observer.observe(cv2.imencode('.png', changed)[1].tobytes())
        image[100:, :140] = 180
        image[100:, 180:] = 180
        shallow = observer.observe(cv2.imencode('.png', image)[1].tobytes())
        self.assertFalse(shallow['nearClosingVisibilityGate']['passed'])

    def test_rejects_clipped_long_asymmetric_or_ambiguous_fingers(self):
        asymmetric = near_image()
        asymmetric[140:, :140] = 180
        orphan = near_image()
        orphan[173:194, 56:70] = 30
        duplicate = near_image()
        duplicate[10:184, 55:70] = 30
        for image in (near_image(end=204), near_image(end=201), asymmetric, orphan, duplicate):
            with self.assertRaises(ValueError):
                NearGripperTipObserver(policy_version=5).observe(jpeg(image))

    def test_wider_projection_requires_closed_contours_mark_and_full_edge(self):
        raw = jpeg(near_image())
        for offset in (10, 27, 32):
            for groove in (None, 75, 85):
                rgb = side_image(offset=offset, groove=groove)
                row = decode(2., rgb, raw)
                self.assertEqual(row['jawEvidence']['sideOverlapDepthPx'], [86]*3)
                cycle._jaw_transition(row, released=False)
                original = stationary_pick_evidence(rgb, raw, row['external']['object']['bbox'], row['near'])
                if offset > 25:
                    self.assertFalse(original['sideJawComponentVerified'])
        duplicate = side_image()
        cv2.circle(duplicate, (905, 718), 6, (205, 166, 40), -1)
        for rgb in (side_image(mark=False), side_image(offset=45), side_image(offset=55), duplicate):
            row = decode(2., rgb, raw)
            self.assertFalse(row['jawEvidence']['sideJawComponentVerified'])
            with self.assertRaisesRegex(ValueError, 'postclose_side_overlap_unverified'):
                cycle._jaw_transition(row, released=False)

    def test_one_sided_and_open_views_do_not_extend_projection(self):
        for left, right, reason in ((131, 198, 'one_sided_close'), (112, 208, 'both_jaws_distant')):
            row = decode(2., side_image(), jpeg(near_image(left=left, right=right)))
            self.assertFalse(row['jawEvidence']['sideJawComponentVerified'])
            with self.assertRaisesRegex(ValueError, reason):
                cycle._jaw_transition(row, released=False)

    def test_marker_chroma_is_checked_without_extending_the_contact_face(self):
        raw = jpeg(near_image())
        for groove in (None, 85):
            rgb = side_image(groove=groove)
            rgb[728:736, 868:1136] = 180
            expected = decode(2., rgb, raw)['jawEvidence']
            self.assertEqual(expected['sideOverlapDepthPx'], [78]*3)
            # RGB 최댓값은 높고 휘도는 낮은 표식 가장자리. 밝은 틈과 구별한다.
            rgb[725:728, 890:892] = (130, 18, 32)
            self.assertEqual(decode(2., rgb, raw)['jawEvidence'], expected)
            rgb[725:728, 890:892] = 125
            self.assertFalse(decode(2., rgb, raw)['jawEvidence']['sideJawComponentVerified'])
            rgb[725:728, 883:894] = (130, 18, 32)
            self.assertFalse(decode(2., rgb, raw)['jawEvidence']['sideJawComponentVerified'])

    def test_edge_fragment_must_rejoin_and_cannot_supply_the_mark(self):
        raw = jpeg(near_image())
        for groove in (93, 125):
            rgb = side_image(groove=None)
            rgb[700:723, 868:876] = groove
            rgb[709:722, 864:872] = 30
            evidence = decode(2., rgb, raw)['jawEvidence']
            self.assertEqual(evidence['sideJawComponentVerified'], groove == 93)
            if groove == 93:
                self.assertEqual(evidence['sideOverlapDepthPx'], [86]*3)
            rgb[710:726, 880:896] = 30
            self.assertFalse(decode(2., rgb, raw)['jawEvidence']['sideJawComponentVerified'])

    def test_tip_fragment_is_never_projected_into_the_object(self):
        rgb = side_image(groove=None, mark=False)
        rgb[700:703, 868:875] = 180
        rgb[726:736, 868:1136] = 180
        rgb[715:726, 868:914] = 93
        rgb[715:719, 880:914] = 30
        rgb[716:730, 864:874] = 30
        rgb[720:730, 864:912] = 30
        cv2.circle(rgb, (888, 709), 7, (205, 166, 40), -1)
        result = decode(2., rgb, jpeg(near_image()))['jawEvidence']
        self.assertEqual(result['sideOverlapDepthPx'], [76]*3)

    def test_colored_object_edge_cannot_supply_overlap_depth(self):
        rgb = side_image(groove=None)
        rgb[731:736, 900:954] = (91, 42, 63)
        result = decode(2., rgb, jpeg(near_image()))['jawEvidence']
        self.assertEqual(result['sideOverlapDepthPx'], [81]*3)
        # 색을 뺀 뒤 가는 선만 남거나 끊어진 인쇄를 같은 턱의 연장으로 세면 안 된다.
        for width in (0, 1, 5):
            split = rgb.copy()
            split[700:736, 896:900] = (52, 20, 30)
            split[714:714+width, 896:900] = 30
            row = decode(2., split, jpeg(near_image()))
            with self.assertRaisesRegex(ValueError, 'postclose_side_overlap_unverified'):
                cycle._jaw_transition(row, released=False)

    def test_wire_to_dark_print_cannot_extend_jaw_into_object(self):
        raw = jpeg(near_image())
        for width in (0, 1, 2, 3, 5, 6):
            rgb = side_image(rise=100, groove=None)
            rgb[550:730, 900:954] = 180
            rgb[600:636, 900:954] = 30
            rgb[650:830, 900:954] = (240, 20, 100)
            rgb[700:736, 900:954] = 30
            rgb[636:700, 920:920+width] = 30
            row = decode(2., rgb, raw)
            self.assertEqual(row['external']['object']['bbox'], [900, 650, 54, 180])
            if width < 6:
                self.assertTrue(row['jawEvidence']['sideJawComponentVerified'])
            self.assertIsNone(row['jawEvidence']['sideOverlapDepthPx'])
            with self.assertRaisesRegex(ValueError, 'postclose_side_overlap_unverified'):
                cycle._jaw_transition(row, released=False)

    def test_mark_on_a_separate_piece_cannot_identify_a_nearby_dark_face(self):
        rgb = side_image(groove=None, mark=False)
        rgb[700:736, 889:895] = 180
        cv2.circle(rgb, (878, 718), 7, (205, 166, 40), -1)
        for width in (0, 1, 5):
            rgb[714:714+width, 889:895] = 30
            row = decode(2., rgb, jpeg(near_image()))
            self.assertFalse(row['jawEvidence']['sideJawComponentVerified'])
            with self.assertRaisesRegex(ValueError, 'postclose_side_overlap_unverified'):
                cycle._jaw_transition(row, released=False)

    def test_same_contract_across_close_lift_return_and_open(self):
        opened = jpeg(near_image(left=110, right=210, end=125))
        held = jpeg(near_image())
        table = decode(1., side_image(offset=10, groove=None), opened)
        grip = [decode(2.+i*.25, side_image(), held) for i in range(2)]
        air = [decode(4.+i*.3, side_image(offset=27, rise=50), held) for i in range(12)]
        returned = [decode(9.+i*.3, side_image(), held) for i in range(12)]
        release = [decode(14.+i*.25, side_image(offset=10, groove=None), opened) for i in range(2)]
        for stage, base, rows, after, options in (
            ('close', table, grip, 1.5, {}),
            ('lift', grip[-1], air, 3., {}),
            ('lower', table, returned, 7.5, dict(hold_references=(grip[-1], air[-1]))),
            ('release', table, release, 13., dict(before_open=returned[-1])),
        ):
            result = cycle.assess_transition(stage, base, rows, after=after, **options)
            self.assertTrue(result['accepted'], result)
        result = cycle.assess_load_return(table, returned, after=7.5, decision_at=12.5,
                                          table_deg=200., stopped_degrees=[200.26, 200.26])
        self.assertEqual(result['position'], 'table_height_between_jaws')
        self.assertEqual(result['blockers'], ['load_transfer_unverified'])
        self.assertFalse(result['releaseAllowed'] or result['controlEligible'])
        swapped = copy.deepcopy(table)
        swapped['near'] = NearGripperTipObserver(policy_version=3).observe(opened)
        swapped['jawBinding'] = cycle._jaw_binding(swapped)
        mixed = cycle.assess_transition('close', swapped, grip, after=1.5)
        self.assertEqual(mixed['reason'], 'near_observation_contract_changed')
        short = jpeg(near_image(end=125))
        ref = decode(2., side_image(), short)
        short_return = [decode(9.+i*.3, side_image(), short) for i in range(12)]
        self.assertTrue(cycle.assess_window('lower', table, short_return, after=7.5,
                                            hold_references=(ref,))['accepted'])
        ref['near'] = NearGripperTipObserver(policy_version=3).observe(short)
        ref['jawBinding'] = cycle._jaw_binding(ref)
        mixed = cycle.assess_window('lower', table, short_return, after=7.5, hold_references=(ref,))
        self.assertEqual(mixed['reason'], 'near_observation_contract_changed')

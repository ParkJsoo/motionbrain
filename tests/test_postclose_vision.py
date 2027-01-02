"""후반 영상 원본의 단일 반례가 전체 재생을 중단하는지 검사한다. 명령과 투표는 합성이다."""
from copy import deepcopy
import unittest

import cv2

from learning import postclose_cycle as cycle
from tests.test_closed_gripper_perception import jpeg, near_image, side_image
from tests.test_postclose_cycle import PROFILES, episode


def originals(stage, index, *, fault=None):
    rise = {'lift': 30, 'retreat': 125}.get(stage, 0)
    side = side_image(offset=-44, groove=0, rise=rise)
    if fault == 'object_only':
        side = side_image(offset=-44, groove=0)
        side[620:650, 900:954] = (240, 20, 100)
        side[800:830, 900:954] = 180
    if stage == 'retreat':
        if fault == 'overlap':
            rise = 88
            side = side_image(offset=-44, groove=0, rise=rise)
        side[650-rise:830-rise, 900:954] = 180
        side[650:830, 900:954] = (240, 20, 100)
        if fault == 'overlap':
            side[604:656, 944:1212] = 30
            cv2.circle(side, (964, 630), 7, (205, 166, 40), -1)
        if fault == 'reentry':
            # 끝점 밖에서 이어진 턱이 기둥 우측 5열로 다시 들어온다.
            side[575:611, 944:954] = 30
            side[604:656, 956:971] = 30
            side[640:656, 949:956] = 30
    if stage in ('close', 'lift', 'lower'):
        image = near_image(left=130, right=190, end=130)
        if fault in ('thin', 'red'):
            for x in (130, 190):
                image[10:130, x-8:x+8] = 180
                image[10:130, x-4:x+4] = 30
            if fault == 'red':
                for x in (136, 180):
                    image[105:115, x:x+4] = (0, 0, 255)
    else:
        image = near_image(left=94, right=226, end=112)
        if fault == 'shift':
            image[98:160, 140:180] = 180
            image[150:212, 140:180] = (100, 20, 240)
    # 테스트용 일련번호는 두 영상의 검출 영역 밖에 둔다.
    side[0, 0] = index
    image[:8, :8] = 4*index
    return side, jpeg(image)


def render(row, stage, index, *, fault=None):
    return cycle.prism_pair(*originals(stage, index, fault=fault), 180, cycle.LEGACY_SIDE_VIEW, row,
                            retreat=stage == 'retreat')


class PostcloseVisionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = start, steps = episode(simulation=True)
        index = 0
        for stage, window in zip(('start', *cycle.STAGES), (start, *steps)):
            for i, row in enumerate(window['pairs']):
                window['pairs'][i] = render(row, stage, index)
                index += 1

    def setUp(self):
        self.start, self.steps = deepcopy(self.source)

    def check_hold(self, stage, reason):
        out = cycle.replay_postclose(PROFILES, self.start, self.steps)
        self.assertEqual((out['stage'], out['reason'], out['action']), (stage, reason, 'hold'))
        self.assertFalse(out['complete'] or out['controlEligible'])

    def test_visible_joint_rise_still_release_and_clear_lower_edge(self):
        out = cycle.replay_postclose(PROFILES, self.start, self.steps)
        self.assertTrue(out['complete'], out['reason'])
        self.assertFalse(out['loadTransferVerified'] or out['controlEligible'])
        self.assertEqual(out['checks'][1]['metrics']['jawRisePx'], [[30]*3]*14)
        self.assertEqual(out['checks'][4]['metrics']['minLowerEdgeClearancePx'], 40)

    def test_red_neighbor_cannot_bridge_a_visible_gap(self):
        rows = self.steps[0]['pairs']
        rows[0] = render(rows[0], 'close', 50, fault='thin')
        self.check_hold('close', 'both_jaws_distant')
        rows[0] = render(rows[0], 'close', 51, fault='red')
        evidence = rows[0]['jawEvidence']
        self.assertEqual(evidence['nearContourDistancesPx'], [3., 3.])
        self.assertTrue(all(d > 4 for d in evidence['nearProfileDistancesPx']))
        self.check_hold('close', 'jaw_profile_not_close')
        del evidence['nearProfileDistancesPx']
        self.check_hold('close', 'jaw_evidence_unbound')
        rows[0]['jawBinding'] = cycle._jaw_binding(rows[0])
        self.check_hold('close', 'jaw_profile_unverified')

    def test_one_frame_without_matching_jaw_motion_vetoes_lift(self):
        rows = self.steps[1]['pairs']
        rows[6] = render(rows[6], 'lift', 50, fault='object_only')
        self.check_hold('lift', 'jaw_object_rise_disagreement')
        rows[6]['jawEvidence']['sideDistalDepthPx'] = None
        rows[6]['jawBinding'] = cycle._jaw_binding(rows[6])
        self.check_hold('lift', 'jaw_depth_unverified')

    def test_opening_cannot_move_the_near_or_side_object(self):
        rows = self.steps[3]['pairs']
        original = rows[0]
        rows[0] = render(original, 'release', 50, fault='shift')
        self.check_hold('release', 'release_scene_changed')
        rows[0] = original
        obj = original['external']['object']
        obj['center'][0] += 3
        obj['bbox'][0] += 3
        original['jawBinding'] = cycle._jaw_binding(original)
        self.check_hold('release', 'release_scene_changed')

    def test_tip_center_clear_but_jaw_still_overlaps(self):
        rows = self.steps[4]['pairs']
        for i, row in enumerate(rows):
            rows[i] = render(row, 'retreat', i, fault='overlap')
        self.assertEqual(rows[0]['tipY'], 629.5)
        self.assertEqual(rows[0]['retreatDepthPx'], [5]*3)
        self.check_hold('retreat', 'retreat_lower_edge_unverified')

    def test_retreat_requires_bound_stable_lower_edge(self):
        row = self.steps[4]['pairs'][4]
        row['retreatDepthPx'] = [-34]*3
        self.check_hold('retreat', 'retreat_lower_edge_unverified')
        row['jawBinding'] = cycle._jaw_binding(row)
        self.check_hold('retreat', 'retreat_lower_edge_unstable')
        del row['retreatDepthPx']
        self.check_hold('retreat', 'retreat_lower_edge_unverified')

    def test_jaw_connected_outside_prism_width_still_overlaps(self):
        rows = self.steps[4]['pairs']
        for i, row in enumerate(rows):
            rows[i] = render(row, 'retreat', 32+i, fault='reentry')
        self.assertEqual((rows[0]['tipX'], rows[0]['tipY']), (944, 592.5))
        self.check_hold('retreat', 'retreat_lower_edge_unverified')
        self.assertEqual(rows[0]['retreatDepthPx'], [5]*3)

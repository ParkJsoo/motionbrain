"""닫은 뒤의 가로 위치와 기존 탁상 높이를 분리하고 불완전한 관측을 보류한다."""
from copy import deepcopy
import unittest

from learning import postclose_cycle as cycle
from tests.test_m3_fusion import check, set_angle, shifted_views
from tests.test_m3_load_return import record
from tools.replay_m3_load_return import align


def move(row, dx=0, rise=0):
    box = row['external']['object']
    for key in ('center', 'bbox'):
        box[key][0] += dx
        box[key][1] -= rise
    box['bottom'] -= rise
    row['jawBinding'] = cycle._jaw_binding(row)


class Position(unittest.TestCase):
    def setUp(self):
        self.stops = align(*record())
        self.rows = deepcopy(shifted_views())
        for r in self.rows:
            if 104 < r['decidedAt'] < 106.5:
                move(r, 15.5)
            if r['decidedAt'] > 115:
                move(r, 16)

    def replay(self):
        out = check(self, self.stops, self.rows)
        return out, out['positionEvidence'][-1]

    def test_adjusts_x_without_altering_the_pregrasp_observation(self):
        originals = deepcopy(self.rows)
        out, end = self.replay()
        self.assertEqual(out['assessment'], 'load_transfer_candidate')
        self.assertEqual(out['preLift']['shiftFromOpenPx'], 15.5)
        self.assertEqual(end['external'], dict(state='at_table_height', shiftFromOpenPx=16,
                                               shiftFromClosePx=.5, risePx=0))
        self.assertEqual(end['nearComparison'], 'separated')
        self.assertEqual(end['m4Comparison'], 'separated')
        self.assertEqual(self.rows, originals)
        # 일반 전이 판정은 여전히 원래 탁상 기준을 쓴다.
        prior = cycle.assess_transition('close', self.rows[2], self.rows[3:6], after=104)
        self.assertEqual(prior['reason'], 'object_not_at_saved_table_image_position')

    def test_height_is_never_rebased_to_gripper(self):
        for row in self.rows:
            if 104 < row['decidedAt'] < 106.5:
                move(row, rise=5)
            if row['decidedAt'] > 115:
                move(row, rise=8)
        out, end = self.replay()
        self.assertEqual(end['external']['risePx'], 8)
        self.assertEqual(end['external']['state'], 'above_table')
        self.assertEqual(out['assessment'], 'above_table')

    def test_cannot_pick_a_better_reference_after_lowering(self):
        for row in self.rows:
            if row['decidedAt'] > 115:
                move(row, -16)
        out, end = self.replay()
        self.assertEqual(end['external']['state'], 'position_unverified')
        self.assertEqual(out['assessment'], 'return_unverified')
        for row in self.rows:
            if 104 < row['decidedAt'] < 106.5:
                move(row, 15)
        out = check(self, self.stops, self.rows)
        self.assertEqual(out['preLift']['state'], 'hold')
        self.assertEqual(out['positionEvidence'], [])

    def test_single_count_and_off_gap_are_not_confirmation(self):
        set_angle(self.stops[-1], 2689)
        _, end = self.replay()
        self.assertEqual(end['m4Comparison'], 'one_count')
        del self.stops[2]['samples'][7:9]
        out, end = self.replay()
        self.assertEqual(out['reason'], 'off_sensor_gap')
        self.assertEqual(out['assessment'], 'unknown')
        self.assertEqual(end['external']['state'], 'at_table_height')
        self.assertEqual(end['m4Comparison'], 'unverified')
        self.assertTrue(end['oneCountMargin'])
        self.assertEqual(out['positionEvidence'][0]['m4']['blockers'], ['off_sensor_gap'])

    def test_missing_near_cannot_be_imputed_from_external(self):
        r = self.rows[-3]
        r['perceptionIssue'] = 'near_tip_missing_or_ambiguous'
        del r['near'], r['jawEvidence'], r['jawBinding']
        out, end = self.replay()
        self.assertEqual(out['reason'], r['perceptionIssue'])
        self.assertEqual(end['external']['state'], 'at_table_height')
        self.assertEqual(end['nearComparison'], 'unverified')
        self.assertEqual(end['near']['validY'], end['count']-1)
        del r['external']
        out, end = self.replay()
        self.assertEqual(end['unavailable'], 'external_object_unavailable')
        self.assertNotIn('external', end)

    def test_unstable_return_and_incomplete_pause(self):
        move(self.rows[-3], 9)
        out, end = self.replay()
        self.assertEqual(end['external']['state'], 'unstable')
        self.assertEqual(out['positionEvidence'][1]['external']['state'], 'insufficient_observation')
        self.assertEqual(out['positionEvidence'][1]['m4Comparison'], 'unverified')

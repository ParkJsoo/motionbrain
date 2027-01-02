"""개방 전 위치 단서, 시간 부족과 수동 M3 후보의 적용 범위를 분리한다."""
from copy import deepcopy
import unittest

from learning.m3_load_return import assess_m3_return
from learning.postclose_cycle import assess_load_return
from learning.table_support import assess_table_support
from tests.test_m3_fusion import shifted_views
from tests.test_m3_load_return import record, views
from tests.test_postclose_cycle import sample
from tools.replay_m3_load_return import align


def lowered(rise, *, times=None, angles=(191.77, 191.77)):
    table = sample(1.2, 100, 0, 'close', None)
    if times is None:
        times = [4.4+.25*i for i in range(15)]
    rows = [sample(t, 60, rise, 'hold', 'lower') for t in times]
    return assess_load_return(table, rows, after=3., decision_at=8., table_deg=191.77,
                              stopped_degrees=angles)


class Support(unittest.TestCase):
    def assess(self, report, state):
        saved = deepcopy(report)
        result = assess_table_support(report)
        self.assertEqual(report, saved)
        self.assertEqual(result['state'], state)
        self.assertEqual(result['reason'], 'load_transfer_unverified')
        self.assertEqual((result['support'], result['action']), ('unknown', 'hold'))
        for k in ('releaseAllowed', 'controlEligible', 'loadTransferVerified'):
            self.assertIs(result[k], False)
        return result

    def test_same_angle_and_one_pixel_difference_cannot_prove_contact(self):
        for rise in (0, 1):
            out = self.assess(lowered(rise), 'table_height_only')
            self.assertTrue(out['windowComplete'])
            self.assertEqual(out['heightMarginPx'], 6-rise)
            self.assertEqual(out['candidateBlockers'], ['near_table_suspension_not_excluded'])

    def test_tolerance_boundary_and_direction(self):
        for rise, robust in ((-6, False), (5, True), (6, False), (7, False), (8, True)):
            out = self.assess(lowered(rise), 'above_table' if rise > 6 else 'table_height_only')
            self.assertIs(out['heightRobustToOnePixel'], robust)
        self.assess(lowered(-7), 'unknown')

    def test_one_pair_is_only_a_position_hint(self):
        out = self.assess(lowered(8, times=[3.6], angles=(192.47,)), 'above_table')
        self.assertFalse(out['windowComplete'])
        self.assertIsNone(out['spanSeconds'])
        self.assertEqual(out['settledPairs'], 0)
        self.assertIn('table_pose_lost', out['windowBlockers'])
        self.assertIn('two_new_pairs_required', out['windowBlockers'])

    def test_conflicting_position_and_counts_cannot_confirm_window(self):
        table = lowered(0)
        self.assess(dict(table, blockers=['above_table', *table['blockers']]), 'unknown')
        self.assess(dict(lowered(8), blockers=table['blockers']), 'unknown')
        self.assess(dict(table, angleCount=1), 'unknown')
        table['pairs'][0]['frames'].append('side:999')
        self.assess(table, 'unknown')

    def test_observation_span_gap_and_angle_drift_are_independent(self):
        out = self.assess(lowered(0, times=[6., 7.9], angles=(191.77, 192.)),
                          'table_height_only')
        self.assertFalse(out['windowComplete'])
        self.assertGreater(out['maximumGapSeconds'], .69)
        for reason in ('observation_gap', 'observation_span_too_short', 'post_stop_drift'):
            self.assertIn(reason, out['windowBlockers'])

    def test_missing_reference_angle_preserves_position_only(self):
        report = dict(lowered(0), angleCount=2)
        del report['angleDeltaDeg']
        report['blockers'].append('return_angle_unavailable')
        out = self.assess(report, 'table_height_only')
        self.assertFalse(out['windowComplete'])
        self.assertEqual(out['angleCount'], 2)
        self.assertEqual(out['windowBlockers'], ['return_angle_unavailable'])

    def test_middle_outlier_reused_frame_or_missing_reference(self):
        for key, val in (('risePx', 7), ('shiftXPx', -13), ('contoursPx', [0, 30])):
            report = lowered(0)
            report['pairs'][5][key] = val
            self.assess(report, 'unknown')
        report = lowered(0)
        report['pairs'][5]['frames'][1] = report['pairs'][4]['frames'][1]
        self.assess(report, 'unknown')
        for value in (None, {}, dict(lower=[lowered(0)]),
                      dict(lowered(0), releaseAllowed=True), dict(lowered(0), motor=3)):
            self.assess(value, 'unknown')

    def test_m3_candidate_is_bound_to_its_own_lower_and_lift(self):
        report = assess_m3_return(align(*record()), shifted_views())
        self.assess(report, 'load_transfer_candidate')
        for key, val in (('liftCursor', -1), ('m4MarginAboveRestCounts', 0),
                         ('nearComparison', 'unverified')):
            bad = deepcopy(report)
            bad['positionEvidence'][-1][key] = val
            self.assess(bad, 'unknown')
        self.assess(dict(report, motor=4), 'unknown')
        self.assess(dict(report, manualOpening={'imageTransitionAccepted': True}), 'unknown')
        out = self.assess(assess_m3_return(align(*record()), views()), 'table_height_only')
        self.assertIn('near_y_not_separated_downward', out['candidateBlockers'])

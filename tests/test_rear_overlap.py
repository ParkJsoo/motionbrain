"""가려진 턱의 모의 투영과 실제 닫기 거부 경계를 따로 검사한다."""
from unittest import TestCase
from unittest.mock import patch

import numpy as np

from learning.rear_overlap import RearContour, RearOverlap
from learning.table_grip import CLOSE, close_geometry_blockers, overlap
from tests.test_occluded_jaw import scene
from tests.test_table_grip import held, opened, plan, policy


class ProjectionTest(TestCase):
    def setUp(self):
        self.rgb = scene(901, 659)
        with patch('learning.occluded_jaw.observe_side_tip', return_value=((901, 659), 'paired_markers')):
            refs = [self.rgb.copy() for _ in range(7)]
            for i, rgb in enumerate(refs):
                rgb[650, 916] = 30+i
            self.estimator = RearOverlap(refs)
        self.box = [868, 651, 65, 199]

    def test_visible_only(self):
        with self.assertRaisesRegex(ValueError, 'duplicate_rear_reference'):
            RearOverlap([self.rgb]*7)
        with patch('learning.occluded_jaw.observe_side_tip', return_value=((901, 659), 'paired_markers')):
            with self.assertRaisesRegex(ValueError, 'visible_rear_required'):
                RearContour.visible(scene(901, 659, cover=True))

    def test_matches_two_column_mask(self):
        ref = self.estimator.refs[0]
        for x in range(896, 910):
            box = [x-65, 605, 65, 199]
            expected = []
            for threshold in (65, 80, 95):
                mask = self.rgb[605:804, x-65:x].max(axis=2) < threshold
                ys = np.where(mask[:, :-1] & mask[:, 1:])[0]
                expected.append(int(ys.max()+1) if len(ys) else 0)
            self.assertEqual(ref.depths([901, 659], box), expected)

    def test_margin_is_separate_from_depth(self):
        r = self.estimator.envelope([[929, 703], [928, 703]], self.box)
        self.assertTrue(r['depthRobust'])
        self.assertFalse(r['edgeRobust'])
        self.assertLess(r['stressedPx'][0], r['nominalPx'][0])
        r = self.estimator.envelope([[927, 703], [928, 703]], self.box)
        self.assertTrue(r['edgeRobust'] and r['depthRobust'])
        for y in (665, 847):
            self.assertFalse(self.estimator.envelope([[927, y]]*2, self.box)['depthRobust'])
        with self.assertRaisesRegex(ValueError, 'disagree'):
            self.estimator.envelope([[927, 703], [924.99, 703]], self.box)

    def test_half_pixel_does_not_skip_columns(self):
        ref = self.estimator.refs[0]
        with patch.object(RearContour, 'depths', side_effect=ref.depths) as lookup:
            self.estimator.envelope([[927.5, 703]]*2, self.box)
        self.assertEqual({call.args[0][0] for call in lookup.call_args_list}, set(range(926, 931)))

    def test_no_promotion_of_missing_depth(self):
        f = dict(opened(), sx=32.5, sy=52, sideBox=self.box, width=65, height=199,
                 edgeOverlapDepth=None)
        comp = dict(agreed=True, original=f, outsideMotionWindow=True,
                    flow=dict(f, sx=27), body=dict(f, sx=26))
        evidence = self.estimator.check(comp, f)
        self.assertTrue(evidence['projection']['depthRobust'])
        self.assertFalse(evidence['controlEligible'])
        self.assertCountEqual(evidence['blockers'], ['outside_motion_window', 'direct_edge_overlap',
                                                    'side_edge_clearance'])
        self.assertIsNone(f['edgeOverlapDepth'])
        with self.assertRaisesRegex(ValueError, 'different_table_observation'):
            self.estimator.check(comp, dict(f, sy=54))

    def test_failed_pair_never_reused(self):
        pair = ({}, dict(agreed=False, reason='missing'), opened())
        result = self.estimator.pair(pair, pair)
        self.assertIn('settled_pair_unverified', result['blockers'])
        self.assertFalse(result['geometryConsistent'] or result['controlEligible'])

    def test_each_direct_level_must_agree(self):
        f = dict(opened(), sx=27, sy=52, sideBox=self.box, width=65, height=199)
        comp = dict(agreed=True, original=f, outsideMotionWindow=False, flow=f, body=f)
        bounds = self.estimator.check(comp, f)['projection']['byLevelPx']
        depths = [(lo+hi)//2 for lo, hi in bounds]
        for values, expected in [(depths, []), ([110]*3, ['projection_direct_disagreement'])]:
            measured = dict(f, edgeOverlapDepth=values)
            raw = dict(f)
            del raw['edgeOverlapDepth']
            result = self.estimator.check(dict(comp, original=raw), measured)
            self.assertEqual(result['blockers'], expected)
            self.assertFalse(result['controlEligible'])


class CloseGateTest(TestCase):
    def test_missing_visibility_and_depth_hold(self):
        p = policy(plan())
        for key in ('bothVisible', 'contourDistances', 'sideOverlapDepth'):
            f = held()
            del f[key]
            self.assertFalse(p._held(f))
        for key in ('bothVisible', 'contourDistances', 'edgeOverlapDepth'):
            f = opened()
            del f[key]
            self.assertFalse(p._ready(f))
            self.assertEqual(p.decide(f, active_action=dict(label=CLOSE, startFeatures=opened()))['reason'],
                             'grip_motion_unverified')

    def test_independent_measurements(self):
        p = policy(plan())
        self.assertEqual(p.decide(opened(), eligible=[CLOSE])['action'], CLOSE)
        for bad in (None, [62, 62], [61, float('nan'), 62], [61, 67, 61]):
            self.assertFalse(overlap(bad, 180))
            f = dict(opened(), edgeOverlapDepth=bad, projectedDepth=[62]*3)
            self.assertIn('direct_edge_overlap', close_geometry_blockers(f))
            self.assertEqual(p.decide(f, eligible=[CLOSE])['action'], 'hold')
            v = p.decide(f, active_action=dict(label=CLOSE, startFeatures=opened()))
            self.assertEqual(v['reason'], 'grip_motion_unverified')

    def test_corrupt_contours_never_suffice(self):
        p = policy(plan())
        for bad in (None, [12], [12, float('nan')], [12, float('inf')], [-1, 1]):
            f = dict(opened(), contourDistances=bad)
            self.assertFalse(p._ready(f))
            self.assertFalse(p._held(dict(held(), contourDistances=bad)))
            v = p.decide(f, active_action=dict(label=CLOSE, startFeatures=opened()))
            self.assertEqual(v['reason'], 'grip_motion_unverified')

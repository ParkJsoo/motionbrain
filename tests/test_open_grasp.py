"""접근 투표·양안 단면·닫기 허가를 분리한 원본 재생."""
import unittest
from unittest.mock import patch

import numpy as np

from learning.close_observation import observe_close
from learning.open_grasp import _bracket, _depth
from tests.test_close_observation import approach, images, table
from tests.test_close_transition import assess, samples


class ProjectionTest(unittest.TestCase):
    def test_requires_clear_contours_on_the_same_consecutive_rows(self):
        pink = np.array([(x, y) for x in (15, 25) for y in range(5)])
        left = np.array([(10, y) for y in range(5)])
        right = np.array([(30, y) for y in range(5)])
        self.assertEqual(_bracket(pink, left, right), (5, [0, 4]))
        # 간격 4px인 행은 경계가 분해되지 않으며, 떨어진 두 구간을 더하지 않는다.
        right[2, 0] = 29
        self.assertEqual(_bracket(pink, left, right), (2, [0, 1]))
        self.assertEqual(_bracket(pink, right, left), (0, None))
        self.assertEqual(_bracket(pink, left[:2], right[2:]), (0, None))

    def test_equal_span_lengths_do_not_hide_motion_relative_to_object(self):
        frames = [images(), images()]
        for (_, near), y in zip(frames, (98, 109)):
            near.paste((240, 20, 100), (105, 98, 215, 160))
            for x in (105, 214):
                near.paste((180, 180, 180), (x, y, x+1, y+3))
        p = approach()
        check = assess(p, samples(p, frames), frames)['openProjection']
        self.assertEqual([v['near']['bracketRows'] for v in check['pairs']], [3, 3])
        self.assertEqual(check['state'], 'inconsistent_projection')

    def test_missing_and_measured_shallow_depth_differ(self):
        self.assertEqual(_depth(None, 180), 'unobserved')
        self.assertEqual(_depth([35, 35, 35], 180), 'out_of_range')
        self.assertEqual(_depth([36, 37, 37], 180), 'in_range')

    def test_red_stripe_above_object_cannot_supply_a_bracket(self):
        side, near = images()
        near.paste((110, 45, 80), (105, 98, 215, 160))
        near.paste((255, 0, 0), (140, 94, 180, 97))
        result = observe_close(approach(), side, near, eligible=[])
        self.assertEqual(result['projection']['near']['bracketRows'], 0)
        self.assertEqual(result['projection']['state'], 'bracket_unverified')

    def test_edge_uncertainty_is_not_a_negative_or_a_close_vote(self):
        p = approach()
        frames = [images(offset=-53), images(offset=-53, shift=1)]
        rows = samples(p, frames)
        report = assess(p, rows, frames)
        self.assertEqual(report['state'], 'hold')
        evidence = report['openProjection']
        self.assertEqual(evidence['state'], 'side_unobserved')
        self.assertEqual(evidence['policyReasons'], ['preclose_ready']*2)
        for pair in evidence['pairs']:
            self.assertEqual(pair['side']['edgeMarginPx'], 1.)
            self.assertTrue(pair['side']['edgeWithinJitter'] and pair['near']['bracketed'])
            self.assertEqual(pair['side']['threeColumn'], 'unobserved')
            profile = pair['side']['profile']
            self.assertEqual(profile['widthPx'], [1]*3)
            self.assertEqual(profile['oneColumnDepthPx'], [86]*3)
            self.assertEqual(profile['twoColumnDepthPx'], [None]*3)
            self.assertEqual(profile['supportedDepthPx'], [None]*3)
            self.assertFalse(pair['controlEligible'] or pair['trainingEligible'] or pair['evaluationEligible'])
        self.assertNotIn('action', evidence)
        self.assertFalse(evidence['controlEligible'])

    def test_threshold_specific_width_does_not_fill_in_missing_depth(self):
        side, near = images(offset=-51)
        # 가장 안쪽 열이 밝기 65 미만일 때만 판독되지 않는다.
        side.paste((70, 70, 70), (951, 700, 952, 736))
        result = observe_close(approach(), side, near, eligible=[])
        f, p = result['features'], result['projection']
        self.assertEqual(f['sideProjectionProfile']['widthPx'], [2, 3, 3])
        self.assertEqual(f['edgeOverlapDepth'], [86]*3)
        self.assertIsNone(f['sideOverlapDepth'])
        self.assertEqual(p['side']['profile']['threeColumnDepthPx'], [None, 86, 86])
        self.assertEqual(p['side']['profile']['supportedDepthPx'], [None, 86, 86])
        self.assertFalse(p['side']['faceSupported'])

    def test_centering_is_independent_of_bracketing(self):
        p = approach()
        frames = [images(shift=7)]*2
        report = assess(p, samples(p, frames), frames)
        self.assertEqual(report['state'], 'hold')
        self.assertIn('center_offset', report['blockers'])
        self.assertEqual(report['openProjection']['state'], 'two_view_projection')
        self.assertFalse(report['openProjection']['pairs'][1]['near']['centered'])

    def test_mixed_or_unverified_windows_do_not_inherit_a_good_pair(self):
        p = approach()
        frames = [images(offset=-53), images()]
        rows = samples(p, frames)
        self.assertEqual(assess(p, rows, frames)['openProjection']['state'], 'inconsistent_projection')
        frames = [images(), images(shift=1)]
        rows = samples(p, frames)
        for report in (assess(p, rows, frames, at=12.), assess(p, rows, frames, settled_after=10.2)):
            self.assertEqual(report['openProjection']['state'], 'unverified_window')
        rows[0]['modelAction'] = 'wrist/up'
        self.assertEqual(assess(p, rows, frames)['openProjection']['state'], 'unverified_window')

    def test_projection_failure_blocks_both_review_and_standalone_close(self):
        p = approach()
        frames = [images(), images(shift=1)]
        with patch('learning.open_grasp._pixels', side_effect=ValueError):
            report = assess(p, samples(p, frames), frames)
            vote = table().predict(*images(), eligible=['gripper/close'])
        self.assertEqual(report['openProjection']['state'], 'unverified_window')
        self.assertEqual(report['state'], 'hold')
        self.assertIn('close_projection_unverified', report['blockers'])
        self.assertEqual((vote['action'], vote['reason']), ('hold', 'close_projection_unverified'))

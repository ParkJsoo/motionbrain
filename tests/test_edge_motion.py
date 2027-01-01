"""두 영상의 시간과 이동 근거가 일치해야 정지 후 이격을 인정한다."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from learning.edge_motion import compare, review
from tests.test_edge_clearance import edge_scene, withdrawn
from tools.run_dual_view_policy import review_edge_motion


class EdgeMotionTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.a = dict(edge_scene(), sideBox=[100, 120, 60, 180])
        self.b = dict(withdrawn(self.a), sx=91, sy=-19, distalDepth=[7]*3)
        rng = np.random.default_rng(207)
        self.before = cv2.GaussianBlur(rng.integers(0, 256, (360, 360, 3), dtype=np.uint8), (7, 7), 2)
        self.before[120:300, 100:160] = (224, 58, 131)
        self.after = self.before.copy()
        self.after[:, 190:] = cv2.warpAffine(self.before, np.float32([[1, 0, -3], [0, 1, -5]]),
                                             (360, 360))[:, 190:]

        def row(i, f, boundary):
            return dict(frameId=f'{self.root.name}:{i}', nearFrameId=f'near:{i}', action='elbow/up',
                        features=f, candidateVerifiedOffAt=boundary,
                        extClock=dict(sourceEarliest=i), nearClock=dict(sourceEarliest=i+.01))
        self.starts = (row(1, self.a, .5), row(2, self.a, .5))
        self.ends = (row(4, self.b, 3), row(5, self.b, 3))

    def review(self, ends=None):
        with patch('learning.edge_motion._frame', side_effect=[self.before]*2+[self.after]*2):
            return review(self.root, {}, self.starts, ends or self.ends)

    def test_strict_consensus_distinguishes_translation_and_stillness(self):
        self.assertFalse(compare(self.before, self.before, self.a, self.a)['upLeft'])
        # 정수 판독의 가로 경계 2px와 영상 정합 결과는 별도로 기록한다.
        self.b['sx'] = 92
        r = self.review()
        self.assertTrue(r['motionVerified'], r)
        self.assertEqual(len(r['comparisons']), 4)
        self.assertFalse(r['controlEligible'] or r['trainingEligible'])
        for vote in r['comparisons']:
            for key in ('flowPx', 'eccPx'):
                np.testing.assert_allclose(vote[key], [-3, -5], atol=.3)
        self.assertFalse(compare(self.after, self.before, self.b, self.a)['upLeft'])

    def test_dissent_and_uncertain_observation(self):
        self.after[:, :190] = np.roll(self.before[:, :190], 2, axis=0)
        self.b['sideBox'] = [100, 122, 60, 180]
        self.assertEqual(self.review()['error'], 'edge_pillar_moved')
        self.b['sideBox'] = self.a['sideBox']
        self.after[:, :190] = self.before[:, :190]
        with patch('learning.edge_motion._flow', return_value=(np.array([0., -5.]), 32)):
            self.assertEqual(self.review()['error'], 'edge_motion_disagreement')
        self.after[:] = 0
        self.assertFalse(self.review()['motionVerified'])

    def test_pink_pillar_moves_against_equal_luminance_background(self):
        for im, x in ((self.before, 100), (self.after, 103)):
            im[120:300, 100:163] = 116
            im[120:300, x:x+60] = (224, 58, 131)
        self.b['sideBox'] = [103, 120, 60, 180]
        self.assertEqual(self.review()['error'], 'edge_pillar_moved')
        self.b['sideBox'] = self.a['sideBox']
        self.assertEqual(self.review()['error'], 'edge_pillar_unverified')

    def test_motion_requires_all_combinations_and_valid_off_epoch(self):
        first, last = self.ends
        # 2px 증가한 한 쌍만으로는 충분하지 않다.
        self.b['nearBottomMargin'] = 7
        for change in (dict(features=dict(self.b, nearBottomMargin=5)), dict(activeCommandId='running'),
                       dict(nearFrameId=first['nearFrameId']), dict(extClock=dict(sourceEarliest=3)),
                       dict(candidateVerifiedOffAt=4)):
            self.assertFalse(self.review((first, dict(last, **change)))['motionVerified'])
        self.assertFalse(review(self.root, {}, self.starts, self.ends)['motionVerified'])

    def test_runner_cannot_promote_a_hold_and_vetoes_missing_evidence(self):
        catalog = SimpleNamespace(edge_observations=('c', self.starts, self.ends))
        with patch('learning.edge_motion._frame', side_effect=[self.before]*2+[self.after]*2):
            self.assertEqual(review_edge_motion(self.root, {}, catalog, 'edge_clearance_unverified'),
                             'edge_clearance_unverified')
        report = json.loads((self.root/'edge-motion.json').read_text())
        self.assertTrue(report['motionVerified'])
        self.assertEqual(report['commandId'], 'c')
        self.assertEqual(review_edge_motion(self.root, {}, SimpleNamespace(), 'phase1_m3_observed'),
                         'edge_precision_unverified')

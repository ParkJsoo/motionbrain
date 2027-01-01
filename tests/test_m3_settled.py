"""M3 정지 재관측의 사후 판정과 출력 경계."""
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from learning.jaw_body_flow import _body
from learning.m3_settled import SettledComparison, _StillBody, settled_neighbors
from tests.test_m3_agreement import start
from tests.test_occluded_jaw import scene


def sample(i=1):
    t = 1+i*.16
    clock = dict(sourceEarliest=t, sourceLatest=t+.02, availableAt=t+.06)
    f = dict(start(), sx=32.5, sy=52., nx=0., ny=28., distalDepth=[84]*3)
    return dict(frameId=f'cam:{i}', nearFrameId=f'near:{i}', extClock=clock, nearClock=clock,
                activeCommandId=None, closeCommandId=None, decidedAt=t+.12,
                features=f, reason='preclose_ready', action='hold', profile='observed_deep')


class SettledTest(unittest.TestCase):
    def setUp(self):
        self.judge = j = SettledComparison.__new__(SettledComparison)
        j.policy = Mock()
        j.start, j.off_at = start(), 1.
        j.flow = Mock(rear=np.array([901., 659.]))
        j.policy.observe.return_value = sample()['features']
        j.policy.decide.return_value = dict(action='hold', reason='preclose_ready',
                                            profile='observed_deep')
        j._locate = Mock(return_value=(np.array([929., 703.]), np.array([928., 704.]), 6))
        self.im = scene(928, 701, cover=True)
        self.a, self.b = sample(), dict(sample(2), previousPair=sample())

    def compare(self, row):
        result = self.judge.compare(row, Image.fromarray(self.im).convert('RGBA'), None)
        self.assertEqual(result['action'], 'hold')
        self.assertFalse(result['controlEligible'] or result['trainingEligible'])
        return result

    def test_larger_displacement_is_diagnostic_only(self):
        first, second = self.compare(self.a), self.compare(self.b)
        self.assertEqual(self.judge._locate.call_args.args[0].shape, (1080, 1920, 3))
        self.assertTrue(first['agreed'] and first['outsideMotionWindow'])
        self.assertTrue(settled_neighbors(self.a, self.b, first, second))
        self.assertEqual(self.judge.policy.decide.call_count, 6)

    def test_mismatches_never_bridge(self):
        first, second = self.compare(self.a), self.compare(self.b)
        for change in [dict(nearFrameId='near:1'), dict(frameId='cam:3'), dict(frameId='new:2'),
                       dict(previousPair=None), dict(extClock=self.a['extClock'])]:
            row = dict(self.b, **change)
            self.assertFalse(settled_neighbors(self.a, row, first, self.compare(row)))
        self.assertFalse(settled_neighbors(self.a, self.b, second, first))
        second['body']['nx'] += 3
        self.assertFalse(settled_neighbors(self.a, self.b, first, second))

    def test_rejects_expired_active_and_vetoed_observations(self):
        for change in [dict(decidedAt=2.), dict(activeCommandId='a'), dict(closeCommandId='b'),
                       dict(reason='unknown'), dict(fault=True), dict(features=start()),
                       dict(nearClock=sample(0)['nearClock'])]:
            self.assertFalse(self.compare(dict(self.a, **change))['agreed'])
        self.judge._locate.assert_not_called()

    def test_policy_disagreement_and_missing_occlusion(self):
        self.judge.policy.decide.side_effect = [self.judge.policy.decide.return_value]*2 + [
            dict(action='hold', reason='uncertain')]
        self.assertEqual(self.compare(self.a)['reason'], 'settled_policy_disagreement')
        self.im[:] = 0
        self.assertEqual(self.compare(self.a)['reason'], 'settled_occlusion_unverified')

    def test_threshold_and_failure_do_not_reuse_previous_vote(self):
        self.judge._locate.return_value[1][0] = 927.
        first = self.compare(self.a)
        self.assertTrue(first['agreed'])
        self.judge._locate.return_value[1][0] -= .001
        second = self.compare(self.b)
        self.assertEqual(second['reason'], 'm3_estimates_disagree')
        self.assertFalse(settled_neighbors(self.a, self.b, first, second))

    def test_mark_core_and_full_resolution_coordinates(self):
        im = scene(901, 659)
        np.testing.assert_allclose(_body(im, np.array([939, 662]), min_saturation=85).mark,
                                   [939, 662], atol=.1)
        with self.assertRaises(ValueError):
            _body(scene(901, 659, marker=False), np.array([939, 662]), min_saturation=85)
        with patch('learning.m3_settled._features', return_value=(
                np.tile([20.5, 40.5], (10, 1)), np.ones((10, 128)))):
            points, _ = _StillBody._crop(im)
            np.testing.assert_allclose(points[0], [965, 410])

    @patch('learning.m3_settled._StillBody._crop', return_value=(None, None))
    @patch('learning.m3_settled._flow', return_value=(np.array([973, 713]), 60))
    @patch('learning.m3_settled._body', return_value=Mock(bottom=734, mark=np.array([973, 713])))
    def test_quorum_and_flow_spread(self, body, flow, crop):
        j = self.judge
        del j._locate
        j.flow.anchors = [Mock() for _ in range(3)]
        j.flow.origin, j.flow.slope = np.array([941, 665]), np.array([.067, .096])
        j.bodies = [Mock() for _ in range(7)]
        for m, x in zip(j.bodies, [929, 929, 929, 929, 932, 933, 934]):
            m.project.return_value = [x, 703]
        self.assertEqual(self.compare(self.a)['support'], 4)
        j.bodies[0].project.return_value = [920, 703]
        self.assertEqual(self.compare(self.a)['reason'], 'settled_body_disagreement')
        flow.return_value = (np.array([970, 713]), 60)
        self.assertEqual(self.compare(self.a)['reason'], 'settled_flow_disagreement')

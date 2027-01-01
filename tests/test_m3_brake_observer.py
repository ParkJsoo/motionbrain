"""제동 비교 판정은 저장만 가능하며 원래의 제어 판정을 대체하지 않는다."""
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
from threading import Lock
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from learning.dual_view_capture import capture
from learning.m3_brake_observer import M3BrakeObserver
from learning.occluded_jaw import JawCorrespondence
from tests.test_jaw_body_flow import pair, scene
from tools.run_dual_view_policy import main


class ObserverTest(unittest.TestCase):
    def setUp(self):
        self.policy = Mock()
        self.policy.decide.return_value = dict(action='elbow/down', reason='visual_direction_gain')
        self.observer = M3BrakeObserver(self.policy, JawCorrespondence(pair(850, 600), pair(865, 630)),
                                        Mock(slope=np.array([.06, .1])))
        self.plan = dict(maxAge=.69, maxSkew=.69, external={}, m3BrakeObserver={},
                         controllerProfile='dual_view_sequence_v2', responsePolicy={})
        self.features = dict(sideBox=[822, 620, 55, 190], sideTracking='paired_markers',
                             sx=0, sy=-2, distalDepth=[35]*3)
        clock = dict(sourceEarliest=1., sourceLatest=1.05, availableAt=1.1)
        self.vote = dict(action='hold', reason='approach_depth_unverified', features=self.features,
                         eligibleActions=['elbow/down'], extClock=clock, nearClock=clock)
        self.camera = Mock(lock=Lock(), frames=[dict(frameId=str(i), frameIndex=i) for i in range(6)])
        self.read = Mock(return_value=Image.fromarray(pair(865, 630)))

    def observe(self, index=3, now=1.2):
        with patch('learning.m3_brake_observer.time.monotonic', return_value=now):
            return self.observer.observe(self.camera, self.camera.frames[index],
                Image.fromarray(scene(865, 630, cover=True)), self.vote, self.plan, self.read)

    def test_intervening_frames_and_single_use(self):
        first = self.observe()
        self.assertEqual(self.read.call_count, 3)
        self.assertFalse(first['controlEligible'] or first['trainingEligible'])
        self.assertEqual(first['action'], 'elbow/down')
        self.assertEqual(self.vote['action'], 'hold')
        self.assertAlmostEqual(first['features']['sy'], 10., delta=.5)
        self.assertEqual(self.features['sy'], -2)
        with self.assertRaisesRegex(ValueError, 'await_m3_references'):
            self.observer.compare(self.features, ['elbow/down'])
        self.assertEqual(self.observe(4, 1.8)['reason'], 'expired_m3_pair')

    def test_invalid_depth_and_missing_frame(self):
        self.features['distalDepth'] = [30]*3
        self.assertEqual(self.observe()['reason'], 'm3_depth_disagreement')
        self.policy.decide.assert_not_called()
        self.camera.frames[4]['frameIndex'] = 5
        self.assertEqual(self.observe(5)['reason'], 'body_frame_gap')
        self.assertEqual(self.observe(5)['action'], 'hold')

    def test_replay_brake_is_observation_only_thereafter(self):
        start = self.observe()['features']
        self.policy.decide.return_value = dict(action='hold', reason='visual_brake',
                                               motionDecision='planned_stop')
        for i, dy in [(4, 8), (5, 20)]:
            self.observer.advance(i, scene(865+dy//2, 630+dy, cover=True))
            f = dict(self.features, distalDepth=[35+dy]*3)
            result = self.observer.compare(f, ['elbow/down'], replay_action=dict(
                label='elbow/down', startFeatures=start))
            self.assertFalse(result['controlEligible'])
            self.assertEqual(result['reason'], 'visual_brake' if i == 4 else 'after_brake_observation')
        self.assertEqual(self.policy.decide.call_count, 2)

    def test_no_execution_or_memory_only_mode(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'plan.json'
            path.write_text(json.dumps(self.plan))
            for args in (['--execute'], ['--observe', '--live-observation']):
                with redirect_stderr(io.StringIO()) as err, self.assertRaises(SystemExit):
                    main(['--plan', str(path), *args])
                self.assertIn('m3BrakeObserver requires', err.getvalue())
            for kw in ({}, dict(observe_only=True, gripper_gate=Mock())):
                with self.assertRaisesRegex(ValueError, 'm3_requires_stationary_observation'):
                    capture(self.plan, tmp, 's', Mock(), Mock(), candidate_mailbox=Mock(), **kw)

    def test_stop_without_mark_never_reopens_replay(self):
        for reason in ('visual_waypoint', 'visual_preclose', 'visual_alignment', 'visual_brake'):
            with self.subTest(reason=reason):
                observer = M3BrakeObserver(self.policy, self.observer.idle, self.observer.motion)
                for i in range(3):
                    observer.advance(i, pair(865, 630))
                self.policy.decide.return_value = dict(action='hold', reason=reason,
                                                       motionDecision='planned_stop')
                observer.advance(3, scene(865, 630, cover=True))
                observer.compare(self.features, ['elbow/down'], replay_action=dict(
                    label='elbow/down', startFeatures=dict(self.features, sy=10)))
                self.assertIsNone(observer.flow.brake)
                observer.advance(4, scene(865, 630, cover=True))
                result = observer.compare(self.features, ['elbow/down'])
                self.assertEqual(result['reason'], 'after_brake_observation')
                self.assertEqual(result['action'], 'hold')

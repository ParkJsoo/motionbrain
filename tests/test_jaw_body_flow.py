"""몸체 광류의 독립 지지와 실패 후 중단을 합성 원본으로 재생한다."""
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from learning.jaw_body_flow import BodyFlow, M3BrakeFlow, _flow
from learning.occluded_jaw import JawCorrespondence
from tests.test_occluded_jaw import scene


def pair(x, y):
    rgb = scene(x, y)
    for i in range(2):
        cv2.circle(rgb, (x+376+60*i, y-150-24*i), 15, (80, 140, 80), -1)
    return rgb


class BodyFlowTest(unittest.TestCase):
    def setUp(self):
        self.calibration = JawCorrespondence(pair(850, 600), pair(865, 630))
        self.refs = [(i, pair(865, 630)) for i in range(3)]
        self.body = BodyFlow(self.calibration, self.refs)

    def braking(self):
        motion = unittest.mock.Mock(slope=np.array([.06, .1]))
        return M3BrakeFlow(self.calibration, self.refs, motion=motion)

    def test_post_brake_parallax_and_total_limit(self):
        flow = self.braking()
        for i, dy in enumerate([6, 20, 34, 41, 41], 3):
            r = flow.observe(i, scene(865+dy//2, 630+dy, cover=True))
            self.assertEqual(r['afterBrake'], i > 3)
            self.assertFalse(r['controlEligible'])
            self.assertAlmostEqual(r['estimatedRear'][1], 630+.9*dy, delta=.5)
            if i == 3:
                flow.mark_brake(i)
        with self.assertRaisesRegex(ValueError, 'outside_m3_rear_segment'):
            flow.observe(8, scene(887, 675, cover=True))
        with self.assertRaisesRegex(ValueError, 'body_track_ended'):
            flow.observe(9, scene(885, 671, cover=True))

    def test_no_brake_preserves_mark_limit(self):
        flow = self.braking()
        for i, dy in enumerate([6, 20, 34], 3):
            flow.observe(i, scene(865+dy//2, 630+dy, cover=True))
        with self.assertRaisesRegex(ValueError, 'outside_body_segment'):
            flow.observe(6, scene(885, 671, cover=True))

    def test_fixed_reference_rotation_after_brake(self):
        flow = self.braking()
        flow.observe(3, scene(869, 638, cover=True))
        flow.mark_brake(3)
        for i, angle in enumerate((1., 2., 3.), 4):
            dy = 8 + (i-3)*9
            x, y = 865+dy//2, 630+dy
            mat = cv2.getRotationMatrix2D((x+38, y+3), angle, 1.)
            rgb = cv2.warpAffine(scene(x, y, cover=True), mat, (1920, 1080),
                                 borderValue=(238, 238, 238))
            result = flow.observe(i, rgb)
            self.assertGreaterEqual(result['references'], 2)
            self.assertLess(result['planarRear'][0], x+1)
            self.assertAlmostEqual(result['planarRear'][1], y+38*np.sin(np.deg2rad(angle)), delta=.6)

    def test_no_early_late_or_repeated_brake(self):
        for order in [(2,), (4,), (3, 3)]:
            flow = self.braking()
            flow.observe(3, scene(869, 638, cover=True))
            with self.assertRaisesRegex(ValueError, 'invalid_m3_brake_frame'):
                for index in order:
                    flow.mark_brake(index)
            self.assertTrue(flow.stopped)
        with self.assertRaisesRegex(ValueError, 'invalid_m3_brake_frame'):
            self.braking().mark_brake(2)

    def test_after_brake_still_needs_consecutive_frames_and_reference_support(self):
        for index, reason in [(5, 'body_frame_gap'), (4, 'insufficient_body_references')]:
            flow = self.braking()
            flow.observe(3, scene(869, 638, cover=True))
            flow.mark_brake(3)
            with patch.object(flow, '_reference', side_effect=ValueError('lost')):
                with self.assertRaisesRegex(ValueError, reason):
                    flow.observe(index, scene(875, 650, cover=True))
            self.assertTrue(flow.stopped)

    def test_relative_motion_beyond_static_window(self):
        for index, dy in enumerate([10, 20, 30, 38, 38], 3):
            x, y = 865+dy//2, 630+dy
            rgb = scene(x, y, cover=True)
            out = self.body.observe(index, rgb)
            self.assertFalse(out['controlEligible'])
            self.assertNotIn('action', out)
            self.assertGreaterEqual(out['references'], 2)
            np.testing.assert_allclose(out['estimatedRear'], [x, y], atol=1)
        with self.assertRaisesRegex(ValueError, 'outside_body_segment'):
            self.body.observe(8, scene(886, 672, cover=True))

    def test_missing_marker_latches_stop(self):
        with self.assertRaisesRegex(ValueError, 'body_mark_missing'):
            self.body.observe(3, scene(865, 630, marker=False))
        with self.assertRaisesRegex(ValueError, 'body_track_ended'):
            self.body.observe(4, scene(865, 630))

    def test_cannot_skip_frames_or_reuse_one_index(self):
        with self.assertRaisesRegex(ValueError, 'reference_order'):
            BodyFlow(self.calibration, [self.refs[0]]*3)
        with self.assertRaisesRegex(ValueError, 'body_frame_gap'):
            self.body.observe(4, scene(865, 630))

    def test_needs_consecutive_flow_and_multiple_anchors(self):
        def limited(start, end, points, **kwargs):
            if start is not self.body.previous:
                raise ValueError('missing')
            return _flow(start, end, points, **kwargs)
        with patch('learning.jaw_body_flow._flow', side_effect=limited):
            with self.assertRaisesRegex(ValueError, 'insufficient_body_references'):
                self.body.observe(3, pair(865, 630))

    def test_reject_moving_reference(self):
        with self.assertRaisesRegex(ValueError, 'unstable_anchors'):
            BodyFlow(self.calibration, self.refs[:2]+[(2, pair(869, 635))])

    def test_rotation_around_stationary_mark_is_not_stationary(self):
        transform = cv2.getRotationMatrix2D((903, 633), 6, 1)
        rgb = cv2.warpAffine(pair(865, 630), transform, (1920, 1080),
                             borderValue=(238, 238, 238))
        with self.assertRaisesRegex(ValueError, 'rotation_without_translation'):
            self.body.observe(3, rgb)

    def test_visible_contour_conflict(self):
        rgb = pair(865, 630)
        rgb[620:644, 860:871] = 238
        with self.assertRaisesRegex(ValueError, 'body_tip_disagreement'):
            self.body.observe(3, rgb)

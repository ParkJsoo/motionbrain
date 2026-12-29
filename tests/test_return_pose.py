import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.instruction_guard import RETURN, UP
from learning.return_pose import audit_transition, compare, gains, improves, register
from learning.sequence_approach import SequenceApproachPolicy
from tools import replay_return_pose as replay


def sample(**updates):
    f = dict(sx=-13., sy=-70., nx=-4., ny=14., gap=133., sideTracking='paired_markers',
             bothVisible=True, leftMargin=37, rightMargin=46, contourDistances=[38., 46.],
             sideBox=[870, 653, 58, 182], distalDepth=None)
    f.update(updates)
    return dict(features=f, recordedAction='elbow/down')


def response(dy, ny):
    return dict(delta=[0., dy, 0., ny, 0.], progressChannels=[1, 3])


class ReturnPoseTests(unittest.TestCase):
    def setUp(self):
        self.goal = register([sample(ny=13.9), sample(ny=14.1)])
        self.responses = dict(zip(UP, [response(-26., -11.), response(-17., -4.), response(-24., -2.1)]))

    def test_register_requires_stable_visible_clear_centered_goal(self):
        self.assertEqual(self.goal, [-13., -70., -4., 14., 133.])
        for invalid in (dict(sy=-34.), dict(nx=4.26), dict(contourDistances=[10., 21.]), dict(gap=99.),
                        dict(distalDepth=[-1, 0, -1]), dict(bothVisible=False), dict(ny=float('nan'))):
            with self.assertRaises(ValueError):
                register([sample(**invalid), sample(**invalid)])
        for rows in ([sample()], [sample(), sample(ny=16.), sample(ny=17.)]):
            with self.assertRaises(ValueError):
                register(rows)

    def test_current_opposed_vertical_directions_and_instruction_veto(self):
        f = sample(sy=69., ny=-13., gap=122., nx=-1.4, sx=.5, distalDepth=[90, 91, 91])['features']
        r = compare(self.goal, f, self.responses, RETURN, UP)
        self.assertEqual(r['reason'], 'no_two_view_gain')
        self.assertEqual(r['remainingPx'][1:4:2], [-139., 27.])
        self.assertIsNone(r['directionCandidate'])
        for value in r['directions'].values():
            self.assertGreater(value['errorReductionPx'][1], 2)
            self.assertLess(value['errorReductionPx'][3], -2)
        r = compare(self.goal, f, {}, RETURN, ['wrist/up', 'elbow/down'])
        self.assertEqual(r['reason'], 'instruction_action_conflict')
        self.assertFalse(r['directions'])

    def test_unique_ambiguous_and_matched_remain_offline(self):
        f = sample(sy=-40, ny=18)['features']
        out = compare(self.goal, f, self.responses, RETURN, UP)
        self.assertEqual(out['reason'], 'ambiguous_directions')
        out = compare(self.goal, f, self.responses, RETURN, UP[:2])
        self.assertEqual(out['directionCandidate'], 'elbow/up')
        self.assertFalse(out['controlEligible'])
        self.assertEqual(compare(self.goal, sample()['features'], self.responses, RETURN, UP)['reason'],
                         'reference_match')
        with self.assertRaises(ValueError):
            compare(self.goal, f, {'elbow/up': response(1., 1.)}, RETURN, ['elbow/up'])

    def test_no_tradeoff_or_overshoot(self):
        self.assertFalse(improves([0, 4, -3, 5, 1]))
        self.assertFalse(improves([0, 4, 0, 2, 1]))
        self.assertEqual(gains([0.]*5, [0, 4, 0, 5, 1], [0, -5, 0, 1, 1]), [0, -1, 0, 4, 0])

    def test_actual_motion_is_scored_separately(self):
        before = [sample(sy=-40, ny=24), sample(sy=-40, ny=24)]
        after = [sample(sy=-58, ny=20), sample(sy=-58, ny=20)]
        yes = audit_transition(self.goal, 'elbow/up', self.responses, before, after)
        self.assertTrue(yes['agreement'])
        self.assertEqual(yes['observed'], [True]*4)
        self.assertFalse(audit_transition(self.goal, 'elbow/up', self.responses, before, before)['agreement'])
        with self.assertRaises(ValueError):
            audit_transition(self.goal, 'elbow/up', self.responses, before, after[:1])

    def test_displaced_pillar_does_not_count_as_correct_hold(self):
        before = [sample(sy=-40, ny=-13) for _ in range(2)]
        after = [sample(sy=-60, ny=-10, sideBox=[880, 653, 58, 182]) for _ in range(2)]
        with self.assertRaisesRegex(ValueError, 'return_scene_changed'):
            audit_transition(self.goal, 'elbow/up', self.responses, before, after)

    def test_replay_rejects_duplicate_stale_motion_and_mixed_boundary_before_reading_images(self):
        clock = dict(sourceEarliest=2., sourceLatest=2.01, availableAt=2.02)
        v = dict(frameId='a', nearFrameId='b', candidateVerifiedOffAt=1., extClock=clock, nearClock=clock,
                 decidedAt=2.1, eligibleActions=['elbow/down'])
        later = dict(sourceEarliest=2.2, sourceLatest=2.21, availableAt=2.22)
        w = dict(v, frameId='c', nearFrameId='d', decidedAt=2.3, extClock=later, nearClock=later, previousPair=v)
        plan = dict(controllerProfile=replay.SEQUENCE_V2, maxAge=.69, maxSkew=.69, minDispatchVisualReserve=.4,
                    profiles={'elbow/down': {}})
        with tempfile.TemporaryDirectory() as tmp, patch.object(
                replay, 'load_policy', return_value=object.__new__(SequenceApproachPolicy)), patch.object(
                replay, 'images', side_effect=ValueError('raw_frame_check')):
            root = Path(tmp)
            (root/'plan.json').write_text(json.dumps(plan))
            for change, reason in ((dict(nearFrameId='b'), 'repeated_image'), (dict(previousPair=None), 'broken_pair'),
                                   (dict(decidedAt=2.6), 'invalid_idle'), (dict(activeCommandId='x'), 'invalid_idle'),
                                   (dict(candidateVerifiedOffAt=1.1), 'invalid_idle'), ({}, 'raw_frame_check')):
                (root/'decisions.jsonl').write_text(json.dumps(v)+'\n'+json.dumps(dict(w, **change))+'\n')
                with self.assertRaisesRegex(ValueError, reason):
                    replay.observations(root)

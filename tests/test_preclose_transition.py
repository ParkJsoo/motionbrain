import unittest
from unittest.mock import patch

from PIL import Image

from learning import preclose_transition as tr
from learning.preclose_timing import compare_preclose_timing
from learning.relative_response_policy import RelativeResponsePolicy
from tests.test_preclose_timing import scene
from tests.test_relative_response_policy import artifact, features


YES = (0.1, 0.0, 0.0, -0.1, 0.2)
NO = (1.5, -1.0, 0.5, 0.6, -0.1)


def examples(group):
    return [tr.Example(group, 'aligned', YES, 'approach'),
            tr.Example(group, 'misaligned', NO, 'close')]


class TransitionTests(unittest.TestCase):
    def test_original_observer_and_policy_share_one_pair(self):
        policy = RelativeResponsePolicy(artifact(), approach_evaluation='close_coordinates')
        side, near = map(Image.fromarray, scene())
        result = tr.observe(policy, side, near, eligible=tr.MENU)
        original = compare_preclose_timing(policy, side, near, eligible=tr.MENU)
        for k in ('baseline', 'baselineReason', 'baselineAction'):
            self.assertEqual(result[k], original[k])
        self.assertEqual(result['vector'], tr.geometry(policy.observe(side, near)))
        missing = tr.observe(policy, side, Image.new('RGB', near.size), eligible=tr.MENU)
        self.assertIsNone(missing['vector'])
        self.assertEqual(missing['baseline'], 'hold')
        with self.assertRaises(ValueError):
            tr.observe(policy, side, near, eligible=tr.MENU[1:])

    def test_features_are_pre_action_geometry_only(self):
        f = dict(sx=-4, sy=-8, nx=-5, ny=4, width=40, height=160, gap=100,
                 leftMargin=15, rightMargin=25)
        self.assertEqual(tr.geometry(dict(f, action='hold', outcome='success')),
                         (.1, -.05, .05, .04, .15))
        for bad in (dict(gap=0), dict(height=-1), dict(sx=float('inf')),
                    dict(rightMargin=float('nan'))):
            with self.assertRaises(ValueError):
                tr.geometry({**f, **bad})

    def test_profile_uses_original_pixels_registered_goals_and_policy_option(self):
        def observe(data, state, **options):
            policy = RelativeResponsePolicy(data, **options)
            with patch.object(policy, 'observe', return_value=state) as read:
                vote = tr.observe(policy, None, None, eligible=tr.MENU)
                read.assert_called_once()
            return tr.Example.from_observation(0, 'aligned', vote)

        data = artifact()
        deep = dict(features(sx=6, sy=60, ny=8), distalDepth=[80]*3)
        self.assertIs(observe(data, deep).baseline_profile_match, False)
        data['closeGoals'][0]['profile'] = 'observed_deep'
        self.assertIs(observe(data, deep).baseline_profile_match, True)
        self.assertIs(observe(data, dict(deep, ny=7.99)).baseline_profile_match, False)
        self.assertIsNone(observe(data, deep, view_id='unregistered').baseline_profile_match)
        data['closeGoals'][0]['point'] = [1., .2, 0., .15]
        distant = observe(data, deep)
        self.assertIs(distant.baseline_profile_match, True)
        self.assertNotEqual(distant.baseline, 'close')
        shallow = dict(features(sx=6, sy=32, ny=14), distalDepth=[55]*3,
                       objectHeight=51, shallowColorCoreHeight=49)
        normal = observe(artifact(), shallow)
        enabled = observe(artifact(), shallow, check_shallow_color_core=True)
        self.assertEqual(normal.vector, enabled.vector)
        self.assertIs(normal.baseline_profile_match, False)
        self.assertIs(enabled.baseline_profile_match, True)
        self.assertEqual(enabled.baseline, 'close')

    def test_missing_distal_depth_is_unverified_not_outside_profile(self):
        policy = RelativeResponsePolicy(artifact())
        rows = []
        for depth, action, match in (([55]*3, 'close', True), ([73]*3, 'hold', False),
                                     (None, 'hold', None)):
            state = dict(features(sx=6, sy=32, ny=18), distalDepth=depth)
            with patch.object(policy, 'observe', return_value=state):
                vote = tr.observe(policy, None, None, eligible=tr.MENU)
            row = tr.Example.from_observation(0, 'aligned', vote)
            self.assertEqual(row.baseline, action)
            self.assertIs(row.baseline_profile_match, match)
            rows.append(row)
        metrics = tr.compare(rows, ['hold'] * len(rows))
        self.assertEqual(metrics['readable']['count'], 3)
        self.assertEqual(metrics['baseline']['opticalProfileByTruth']['aligned'],
                         dict(total=3, observationFailure=0, unverified=1,
                              outsideProfile=1, matched=dict(close=1, hold=0, approach=0)))

    def test_incomplete_raw_measurements_do_not_imply_profile_mismatch(self):
        policy = RelativeResponsePolicy(artifact())
        for key, value in (('distalDepth', []), ('distalDepth', [55, None, 55]),
                           ('nearTop', None), ('objectWidth', float('nan')), ('objectHeight', None)):
            state = dict(features(sx=6, sy=32, ny=18), distalDepth=[55]*3)
            state[key] = value
            vote = dict(action='hold', reason='outside_demonstrated_visual_extent', features=state)
            with self.subTest(key=key), patch.object(policy, 'predict', return_value=vote):
                result = tr.observe(policy, None, None, eligible=tr.MENU)
                self.assertIsNone(result['baselineProfileMatch'])

    def test_profile_breakdown_preserves_misses_unknowns_and_matched_actions(self):
        rows = [tr.Example(0, 'aligned', None, 'hold'),
                tr.Example.from_observation(0, 'aligned', dict(vector=YES, baseline='approach')),
                tr.Example(1, 'aligned', YES, 'hold', False),
                *(tr.Example(1, 'aligned', YES, action, True) for action in tr.CHOICES),
                tr.Example(2, 'unreadable', NO, 'hold', False)]
        result = tr.compare(rows, ['hold'] * len(rows))
        table = result['baseline']['opticalProfileByTruth']
        self.assertEqual(table['aligned'], dict(total=6, observationFailure=1, unverified=1,
                         outsideProfile=1, matched=dict(close=1, hold=1, approach=1)))
        self.assertEqual(table['unreadable']['outsideProfile'], 1)
        self.assertEqual(table['boundary']['total'], 0)
        self.assertEqual(result['baseline']['missedClose'], dict(count=5, total=6, rate=5/6))
        self.assertNotIn('opticalProfileByTruth', result['candidate'])
        for vector, action, match in ((None, 'hold', False), (YES, 'hold', 1),
                                      (YES, 'close', False)):
            with self.assertRaisesRegex(ValueError, 'invalid_baseline_profile_match'):
                tr.Example(0, 'aligned', vector, action, match)

    def test_linked_origins_stay_together_even_with_late_bridge(self):
        keys = [['session:1', 'frame:x'], ['placement:2'], ['camera:3'],
                ['session:1', 'demo:4'], ['demo:4', 'hash:h'],
                ['frame:x', 'placement:2'], ['camera:3', 'hash:h'], ['arm:5']]
        self.assertEqual(tr.connected_groups(keys), [0]*7 + [7])
        for missing in ([], [''], 'session:1'):
            with self.assertRaises(ValueError):
                tr.connected_groups([missing])

    def test_fit_ignores_uncertain_truth_missing_geometry_and_baseline(self):
        model = tr.fit(examples(0))
        extras = [tr.Example(1, lab, YES, 'hold') for lab in ('boundary', 'unreadable')]
        extras.append(tr.Example(1, 'misaligned', None, 'hold'))
        self.assertEqual(tr.fit(examples(0) + extras), model)
        self.assertEqual(tr.fit([tr.Example(0, r.truth, r.vector, 'hold')
                                 for r in examples(0)]), model)
        for x, expected in ((YES, 'close'), (NO, 'approach'), (None, 'hold'),
                            ((10.,)*5, 'hold')):
            self.assertEqual(model.propose(x, eligible=tr.MENU), expected)
        with self.assertRaises(ValueError):
            model.propose(YES, eligible=['wrist/down'])
        repeated = tr.fit(examples(0) + [examples(0)[0]]*10)
        self.assertAlmostEqual(repeated.score(YES), model.score(YES))

    def test_fold_excludes_all_held_rows_and_preserves_indices(self):
        rows = [examples(0)[0], *examples(1), examples(0)[0]]
        first, second = tr.leave_one_group_out(rows, eligible=tr.MENU)
        self.assertEqual(first, (0, [0, 3], tr.fit(examples(1)), ['close', 'close'], 'hold'))
        self.assertEqual(second[1:], ([1, 2], tr.Transition((), ()), ['hold', 'hold'], 'close'))
        with self.assertRaises(ValueError):
            list(tr.leave_one_group_out(examples(0), eligible=tr.MENU))

    def test_no_broadcast_or_invalid_model_inputs(self):
        model = tr.fit(examples(0))
        for bad in ((0.,), (), YES + (1.,), [YES], (True,)*5, ('0',)*5,
                    (float('nan'),)*5, (float('inf'),)*5, (1j,)*5):
            with self.subTest(vector=bad):
                with self.assertRaises(ValueError):
                    tr.Example(0, 'aligned', bad, 'hold')
                with self.assertRaises(ValueError):
                    model.propose(bad, eligible=tr.MENU)
                with self.assertRaises(ValueError):
                    tr.Transition((bad,), (1.,))
        for invalid in ((), (1., 2.), (float('nan'),)):
            with self.assertRaises(ValueError):
                tr.Transition((YES,), invalid)
        mutable = list(YES)
        row = tr.Example(0, 'aligned', mutable, 'hold')
        mutable.clear()
        self.assertEqual(row.vector, YES)

    def test_one_score_per_evaluation_including_cutoff(self):
        model = tr.fit(examples(0))
        for score, expected in ((None, 'hold'), (0., 'hold'), (tr.CUTOFF, 'close'),
                                (-tr.CUTOFF, 'approach')):
            with patch.object(tr.Transition, 'score', return_value=score) as compute:
                self.assertEqual(model.evaluate(YES, eligible=tr.MENU), (score, expected))
                compute.assert_called_once_with(YES)

    def test_counts_distinguish_reference_uncertainty_and_detector_failure(self):
        rows = [*examples(0), tr.Example(1, 'aligned', None, 'hold'),
                tr.Example(1, 'boundary', YES, 'hold'),
                tr.Example(1, 'unreadable', YES, 'hold')]
        result = tr.compare(rows, ['close', 'approach', 'hold', 'close', 'close'])
        self.assertEqual(result['baseline']['falseClose']['count'], 1)
        self.assertEqual(result['candidate']['falseClose'], dict(count=0, total=1, rate=0))
        self.assertEqual(result['candidate']['missedClose'], dict(count=1, total=2, rate=.5))
        self.assertEqual(result['candidate']['unreadableHold'], 1)
        self.assertEqual(result['candidate']['byTruth']['unreadable']['close'], 1)
        self.assertEqual(result['readable'], dict(count=4, total=5, rate=.8))
        self.assertEqual(result['changed']['count'], 4)
        self.assertEqual(result['transitions']['hold']['close'], 2)
        self.assertIsNone(tr.compare([], [])['candidate']['missedClose']['rate'])
        with self.assertRaises(ValueError):
            tr.compare(rows, [])
        with self.assertRaises(ValueError):
            tr.Example(1, 'missing', None, 'hold')

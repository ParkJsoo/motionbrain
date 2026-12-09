import unittest
from unittest.mock import patch

from PIL import Image

from learning import preclose_transition as tr
from learning.preclose_timing import compare_preclose_timing
from learning.relative_response_policy import RelativeResponsePolicy
from tests.test_preclose_timing import scene
from tests.test_relative_response_policy import artifact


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

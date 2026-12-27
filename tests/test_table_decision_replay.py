"""구동·학습 없이 사전 후보, 정합 가정, 실제 관측의 분리를 검사한다."""
from copy import deepcopy
import json
import unittest
from unittest.mock import patch

from learning.action_journal import digest
from learning.perception_replay import candidates
from learning.table_decision_replay import (after_output, check_history, compare, consensus, summarize, _step)
from learning.table_depth import SHOULDER
from learning.table_grip import CLOSE
from tests import test_table_regrip as regrip
from tests.test_perception_replay import vote
from tests.test_table_grip import opened, held, plan, policy

TIMING = dict(maxAge=.69, maxSkew=.69)


def score(p, f, menu, registered=None, **options):
    # 당시 결과값과 사후 정보는 채점 입력과 분리한다.
    facts = candidates(p, f, dict(eligibleActions=menu, action='hold', reason='unused'))
    if f:
        facts['beforeRegistration'] = dict(proposal=p.decide(f, eligible=menu)['action'])
    if registered is not None:
        facts['registeredFingers'] = dict(passed=registered)
    settings = dict(fresh=True, context_clear=True, registration_state='stable')
    result = compare(p, f, facts, menu, **dict(settings, **options))
    json.dumps(result, allow_nan=False)
    return result


def pair(f, result, menu, *, previous=None, adjacent='stable', **overrides):
    first = dict(vote(1), eligibleActions=menu)
    v = dict(vote(1.2), eligibleActions=menu)
    v.update(overrides)
    return consensus((first, f, previous or result), (v, f, result), dict(maxAge=.69, maxSkew=.69),
                     adjacent_state=adjacent)


class CloseTests(unittest.TestCase):
    def setUp(self):
        self.policy = policy(plan())

    def test_supported_close_requires_current_menu_and_two_views(self):
        f = opened()
        d = score(self.policy, f, [CLOSE])
        self.assertTrue(d['close']['supported'])
        self.assertEqual(pair(f, d, [CLOSE])['choice'], 'close')
        self.assertEqual(d['close']['physicalResult'], 'unknown')
        self.assertFalse(d['controlEligible'])
        for state in (None, 'changed', 'unknown'):
            item = pair(f, d, [CLOSE], adjacent=state)
            self.assertEqual((item['choice'], item['ifRegistered']), ('hold', 'hold'))
            self.assertEqual(item['reason'], 'adjacent_scene_unverified')
        excluded = score(self.policy, f, [])
        self.assertTrue(excluded['close']['geometryMatch'])
        self.assertFalse(excluded['close']['supported'])
        for options in (dict(fresh=False), dict(context_clear=False), dict(within_state='unknown'),
                        dict(within_state='changed')):
            blocked = score(self.policy, f, [CLOSE], **options)
            self.assertFalse(blocked['close']['ifRegistered'])
            self.assertTrue(blocked['hold']['requiredByFrame'])
            self.assertEqual(pair(f, d, [CLOSE], previous=blocked)['choice'], 'hold')

    def test_missing_outside_and_unbalanced_are_distinct(self):
        blank = score(self.policy, None, [CLOSE])
        self.assertEqual(blank['close']['blockers'][0], 'observation_missing')
        self.assertNotIn('outside_profile', blank['close']['blockers'])
        f = dict(opened(), distalDepth=[62]*3, sy=40, edgeOverlapDepth=None, sideOverlapDepth=[62]*3)
        d = score(self.policy, f, [CLOSE])['close']
        self.assertIsNone(d['overlap'])
        self.assertIn('overlap_unmeasured', d['blockers'])
        self.assertIn('outside_profile', d['blockers'])
        self.assertLess(d['scales']['current']['deepDistance'], 1)
        f = dict(opened(), contourDistances=[28., 41.])
        self.assertIn('off_center', score(self.policy, f, [CLOSE])['close']['blockers'])

    def test_preclose_overlap_flips_and_postclose_one_sided(self):
        f = dict(opened(), edgeOverlapDepth=[48, 52, 52])
        prior = score(self.policy, f, [CLOSE])
        d = score(self.policy, dict(f, edgeOverlapDepth=[48, 52, 53]), [CLOSE])
        self.assertTrue(prior['close']['overlap'])
        self.assertFalse(pair(f, d, [CLOSE], previous=prior)['bothOverlap'])
        evidence = dict(offLatest=1, label=CLOSE)
        v = vote(2)
        for distances, one, both in (([1., 12.], True, False), ([12., 1.], True, False),
                                     ([1., 2.], False, True)):
            result = after_output(self.policy, dict(held(), contourDistances=distances), v, evidence, TIMING)
            self.assertEqual((result['oneNear'], result['bothNear'], result['heldShape']), (one, both, both))

    def test_recorded_decision_does_not_select_candidate(self):
        f = opened()
        d = score(self.policy, f, [CLOSE])
        for fields in (dict(action='hold', reason='mismatch', features=None),
                       dict(action=SHOULDER, reason='changed')):
            self.assertEqual(pair(f, d, [CLOSE], **fields)['choice'], 'close')
        for fields in (dict(frameId='s:1'), dict(nearFrameId='boot:1'), dict(decidedAt=1.8),
                       dict(candidateVerifiedOffAt=.2), dict(activeCommandId='motion')):
            self.assertEqual(pair(f, d, [CLOSE], **fields)['choice'], 'hold')


class ApproachTests(unittest.TestCase):
    def setUp(self):
        fixture = regrip.RegripTest()
        self.addCleanup(fixture.doCleanups)
        fixture.setUp()
        self.f = fixture.onset_start()
        self.p = fixture.policy

    def test_registration_is_a_separate_assumption(self):
        f = self.f
        result = score(self.p, f, [SHOULDER], False)
        self.assertEqual(result['approach']['blockers'], ['fixed_registration_failed'])
        self.assertFalse(result['close']['inMenu'])
        self.assertEqual(set(result['close']['scales']), {'current', 'opposite', 'raw'})
        item = pair(f, result, [SHOULDER])
        self.assertEqual((item['choice'], item['ifRegistered']), ('hold', 'approach'))
        for options in (dict(registration_state='unknown'), dict(registration_state='changed'),
                        dict(context_clear=False), dict(fresh=False)):
            d = score(self.p, f, [SHOULDER], False, **options)
            self.assertEqual(pair(f, d, [SHOULDER])['ifRegistered'], 'hold')
        missing = score(self.p, f, [SHOULDER])
        self.assertFalse(missing['approach']['ifRegistered'])
        match = score(self.p, f, [SHOULDER], True)
        self.assertEqual(pair(f, match, [SHOULDER])['choice'], 'approach')
        self.assertFalse(match['controlEligible'])

    def test_prior_no_progress_is_not_averaged_with_deeper_step(self):
        d = score(self.p, self.f, [SHOULDER], False)['approach']
        self.assertTrue(d['possibleNoProgress'])
        self.assertEqual(d['remainingPx'], 9)
        self.assertEqual(d['scenarios']['settledOnset']['gainPx'], [0, 0])
        self.assertFalse(d['scenarios']['settledOnset']['reachesDeepBand'])
        self.assertGreater(d['scenarios']['settledDescent']['gainPx'][0], 9)

    def test_one_step_can_exceed_remaining_room(self):
        f = dict(self.f, distalDepth=[62]*3, sx=19., sy=40., width=58)
        start, end = [dict(distalDepth=[36]*3)], [dict(distalDepth=[54]*3)]
        result = _step(f, (.23, 1., 2.), start, end)
        self.assertEqual(result['depthPx'], [80, 80])
        self.assertTrue(result['fits'])
        self.assertAlmostEqual(result['sideRoomPx'], 29-2-19-.23*18)
        self.assertFalse(_step(dict(f, sx=24.), (.23, 1., 2.), start, end)['fits'])
        self.assertFalse(_step(f, (.23, 2., 2.), start, end)['fits'])
        self.assertFalse(_step(f, (.23, 1., 2.), start, [dict(distalDepth=[72]*3)])['fits'])

    def test_labeling_after_off_uses_slower_view_and_separate_delay(self):
        v = dict(vote(2.5), nearClock=vote(2.1)['nearClock'])
        evidence = dict(offLatest=1, label=SHOULDER)
        shoulder = after_output(self.p, self.f, v, evidence, TIMING)
        self.assertFalse(shoulder['delayMet'])
        after = after_output(self.p, self.f, vote(2.5), evidence, TIMING)
        self.assertTrue(after['delayMet'])
        stale = after_output(self.p, self.f, dict(vote(2.5), decidedAt=4.), evidence, TIMING)
        skew = after_output(self.p, self.f, dict(vote(2.6), nearClock=vote(2.4)['nearClock']),
                            evidence, dict(TIMING, maxSkew=.1))
        for o in (stale, skew):
            self.assertTrue(o['delayMet'])
            self.assertFalse(o['freshAfterOff'] or o['measured'])
            self.assertNotIn('depthPx', o)
        s = summarize([], [shoulder, after, stale, skew], [])
        self.assertEqual(s['counts']['afterOff'], 4)
        self.assertEqual(s['counts']['delayMet'], 3)
        self.assertEqual(s['counts']['delayed_measured'], 1)
        self.assertFalse(s['trainingEligible'])
        no_late_pair = summarize([], [shoulder], [])['counts']
        self.assertEqual((no_late_pair['afterOff'], no_late_pair['delayMet']), (1, 0))
        self.assertEqual(no_late_pair['choice_close'], 0)

    def test_observed_gain_is_separate_from_prior_samples(self):
        v = score(self.p, self.f, [SHOULDER], False)
        v['pair'] = pair(self.f, v, [SHOULDER])
        before = deepcopy(v)
        admission = [dict(index=0, depthPx=[61]*3)]
        outcome = after_output(self.p, dict(self.f, distalDepth=[85]*3), vote(3),
                               dict(offLatest=1, label=SHOULDER), TIMING)
        self.assertIsNone(summarize([v], [outcome], admission)['observedResponse'])
        response = summarize([v], [outcome], admission, SHOULDER)['observedResponse']
        self.assertEqual(response['depthChangePx'], [24, 24])
        self.assertLess(response['priorGainBoundsPx'][1], 24)
        self.assertEqual(v, before)

    def test_future_and_unverified_responses_are_excluded(self):
        p = deepcopy(self.p)
        p.contract = dict(closeId='prior', closedReference=held(), priorBoot='past')
        with self.assertRaisesRegex(ValueError, 'not_verified'):
            check_history(p, {}, 10.)
        row = dict(phase='known_terminal', commandId='prior', request=dict(createdMonotonic=3.), result={})
        p.contract['historySha256'] = digest([row])
        with patch('learning.table_decision_replay.validate_row', return_value=dict(bootId='past')), patch(
                'learning.table_decision_replay.transition_output', return_value=dict(off=5.)):
            check_history(p, {'prior': row}, 6.)
            for t in (4., 5.):
                with self.assertRaisesRegex(ValueError, 'not_prior'):
                    check_history(p, {'prior': row}, t)
            p.contract['priorBoot'] = 'different'
            with self.assertRaisesRegex(ValueError, 'boot_changed'):
                check_history(p, {'prior': row}, 6.)
            p.contract['priorBoot'] = 'past'
            p.contract['historySha256'] = 'changed'
            with self.assertRaisesRegex(ValueError, 'history_changed'):
                check_history(p, {'prior': row}, 6.)

    def test_prior_and_settled_source_swap_is_not_valid(self):
        p = deepcopy(self.p)
        p.contract = dict(depthRoute=dict(samples=[dict(source='second')], settledDescent=dict(source='first'),
                                          releaseBoot='other'))
        rows = {k: dict(commandId=k, phase='known_terminal', request=dict(createdMonotonic=t),
                        result=dict(off=t+1)) for k, t in [('first', 1), ('second', 4)]}
        p.contract['historySha256'] = digest(list(rows.values()))
        with patch('learning.table_decision_replay.validate_row', return_value=dict(bootId='past')), patch(
                'learning.table_decision_replay.transition_output', side_effect=lambda r, *args: r):
            with self.assertRaisesRegex(ValueError, 'not_prior'):
                check_history(p, rows, 10.)

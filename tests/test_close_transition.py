"""원본에 기초한 형상, 시간, 실제 제출과 사후 종료를 서로 대신할 수 없다."""
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from learning.close_transition import assess_close_window
from learning.close_transition_replay import _window, replay_close_transition
from learning.table_grip import CLOSE
from tests.test_close_observation import approach, images, table
from tests.test_dual_view_policy import pair
from tests.test_table_grip import plan
from tools.replay_close_transition import main


def samples(policy, frames, *, closing=False):
    rows = []
    for i, (side, near) in enumerate(frames):
        menu = [CLOSE] if closing else []
        vote = policy.predict(side, near, eligible=menu)
        stamp = 10.1 + i*.14
        row = dict(pair(vote['action'], stamp, i), **vote, frameId=f'capture:{i}', nearFrameId=f'camera:{i}',
                   decidedAt=stamp+.08, modelAction=vote['action'], lastUnsafeHold=0.,
                   previousPair=rows[-1] if rows else None, eligibleActions=menu, candidateVerifiedOffAt=10.)
        rows.append(row)
    return rows


def assess(policy, rows, frames, *, at=10.4, settled_after=None):
    return assess_close_window(policy, rows, frames, decision_at=at, max_age=.69, max_skew=.69,
                               dispatch_reserve=.4, settled_after=settled_after)


class TransitionTest(unittest.TestCase):
    def test_open_observation_cannot_supply_its_own_reference(self):
        frames = [images(), images(shift=1)]
        policy = approach()
        rows = samples(policy, frames)
        report = assess(policy, rows, frames)
        self.assertEqual(report['state'], 'geometry_only')
        self.assertFalse(report['referenceBound'] or report['controlEligible'] or report['trainingEligible'])
        p = table()
        bound = samples(p, frames, closing=True)
        report = assess(p, bound, frames)
        self.assertEqual(report['state'], 'close_candidate')
        self.assertTrue(report['referenceBound'])
        self.assertFalse(report['controlEligible'] or report['trainingEligible'])
        self.assertNotIn('action', report)
        self.assertEqual(assess(p, rows, frames)['state'], 'hold')

    def test_early_approach_reports_geometry_even_when_unsettled(self):
        p, frames = approach(), [images(shift=7), images(shift=7)]
        rows = samples(p, frames)
        self.assertTrue(all(r['reason'] == 'preclose_ready' for r in rows))
        report = assess(p, rows, frames, settled_after=10.1)
        self.assertEqual(report['state'], 'hold')
        self.assertCountEqual(report['blockers'], ['not_settled', 'center_offset', 'contour_imbalance'])
        self.assertTrue(all(m['contourImbalancePx'] > 10 for m in report['measurements']))

    def test_bad_epoch_dissent_and_late_decision_cannot_promote_good_images(self):
        p, frames = table(), [images(), images(shift=1)]
        clean = samples(p, frames, closing=True)
        for case in ('active', 'fault', 'old_off', 'repeated', 'overlap', 'withdrawn', 'veto', 'edited',
                     'late', 'lost_reserve', 'profile'):
            with self.subTest(case=case):
                a, b = deepcopy(clean)
                at = 10.4
                if case == 'active':
                    a['activeCommandId'] = 'other'
                elif case == 'fault':
                    b['fault'] = True
                elif case == 'old_off':
                    a['candidateVerifiedOffAt'] -= .1
                elif case == 'repeated':
                    b['nearFrameId'] = a['nearFrameId']
                elif case == 'overlap':
                    a['extClock'] = dict(a['extClock'], sourceLatest=10.24)
                elif case == 'withdrawn':
                    b['eligibleActions'] = []
                elif case == 'veto':
                    b['lastDissent'][CLOSE] = 10.2
                elif case == 'edited':
                    del a['features']['sideBox']
                elif case == 'late':
                    at = 11.
                elif case == 'lost_reserve':
                    at = 10.54
                else:
                    a['modelAction'] = 'hold'
                self.assertEqual(assess(p, [a, b], frames, at=at)['state'], 'hold')

    def test_pair_must_be_stable_even_when_both_individually_match(self):
        p, frames = table(), [images(shift=-2), images(shift=2)]
        rows = samples(p, frames, closing=True)
        self.assertEqual([r['action'] for r in rows], [CLOSE, CLOSE])
        self.assertIn('unstable_close_geometry', assess(p, rows, frames)['blockers'])

    def test_reproduced_hold_is_not_a_vote_or_profile_change(self):
        p, frames = table(), [images(shift=7), images(shift=7)]
        rows = samples(p, frames, closing=True)
        self.assertEqual([r['action'] for r in rows], ['hold', 'hold'])
        report = assess(p, rows, frames)
        self.assertIn('close_not_selected', report['blockers'])
        self.assertNotIn('vote_mismatch', report['blockers'])
        rows[0].update(action=CLOSE, modelAction=CLOSE, reason='table_close_trial')
        self.assertIn('vote_mismatch', assess(p, rows, frames)['blockers'])
        p = approach()
        p.goals[0]['point'][0] = -1
        rows = samples(p, frames)
        result = assess(p, rows, frames)
        self.assertIn('approach_not_ready', result['blockers'])
        self.assertNotIn('approach_profile_changed', result['blockers'])
        self.assertNotIn('vote_mismatch', result['blockers'])

    def test_use_only_last_approach_and_exact_close_admission(self):
        p, frames = approach(), [images(), images(shift=1), images(shift=7)]
        rows = samples(p, frames)
        action = dict(actionLabel='shoulder/down', action=dict(record=dict(state='completed'),
                      request=dict(motor=4), outputOffHostBounds=dict(latest=9.)))
        selected, _, settle = _window(rows, [action], False)
        self.assertEqual(selected, rows[-2:])
        self.assertAlmostEqual(settle, 10.2)
        action['action']['record']['state'] = 'cancelled'
        with self.assertRaises(ValueError):
            _window(rows, [action], False)
        close = dict(actionLabel=CLOSE, action=dict(startHostBounds=dict(earliest=10.38)),
                     admissionPairs=[['capture:0', 'camera:0'], ['capture:1', 'camera:1']], offConfirmedAt=10.)
        self.assertEqual(_window(rows, [close], True)[0], rows[:2])
        close['admissionPairs'][1] = ['capture:2', 'camera:2']
        with self.assertRaises(ValueError):
            _window(rows, [close], True)


class CaptureTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)/'capture'
        self.root.mkdir()
        frames = [images(), images(shift=1)]
        p = table()
        self.rows = samples(p, frames, closing=True)
        (self.root/'plan.json').write_text(json.dumps(dict(plan(), gripperBootId='camera')))
        self.save()
        self.enterContext(patch('learning.close_transition_replay.load_policy', return_value=p))
        self.raw = self.enterContext(patch('learning.close_transition_replay.images'))
        self.raw.side_effect = [(*f, dict(side=str(i), near=str(i))) for i, f in enumerate(frames)]

    def save(self):
        (self.root/'decisions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in self.rows))

    def test_observation_is_never_an_executed_transition(self):
        out = io.StringIO()
        with redirect_stdout(out):
            self.assertEqual(main([str(self.root)]), 0)
        result = json.loads(out.getvalue())
        self.assertEqual(result['source'], 'observation')
        self.assertEqual(result['commandCount'], 0)
        self.assertFalse(result['approachToCloseVerified'] or result['controlEligible'])

    def test_repeated_content_and_session_splice_rejected(self):
        self.raw.side_effect = [(*images(), dict(side=str(i), near='duplicate')) for i in range(2)]
        with self.assertRaisesRegex(ValueError, 'duplicate_image'):
            replay_close_transition(self.root)
        self.rows[1]['frameId'] = 'other:1'
        self.save()
        with self.assertRaisesRegex(ValueError, 'foreign_frame'):
            replay_close_transition(self.root)

    def test_missing_command_or_journal_cannot_become_an_observation(self):
        self.rows[0]['activeCommandId'] = 'prior'
        self.save()
        with self.assertRaises(ValueError):
            replay_close_transition(self.root)
        (self.root/'actions.jsonl').write_text('{}\n')
        with self.assertRaisesRegex(ValueError, 'execution_evidence_required'):
            replay_close_transition(self.root)

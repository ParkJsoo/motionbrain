"""동일한 원본 두 쌍으로 접근 정지와 닫기 투표의 거부 조건을 대조한다."""
from copy import deepcopy
import json
from types import SimpleNamespace
import unittest

from learning.close_gate import verified_window
from learning.dual_view_capture import _previous_vote, response_vote
from learning.dual_view_policy import VisualControl, _VisualStep
from learning.table_grip import CLOSE
from tests.test_dual_view_policy import pair as sample
from tests.test_close_observation import approach, images, table
from tests.test_close_transition import assess, samples


def vote(policy, pair, menu):
    return response_vote(policy, *pair, 10.1, None, None, candidates=dict(labels=menu, after=10.))


class GateTest(unittest.TestCase):
    def test_fragment_disallows_standalone_close_even_with_matching_goal(self):
        frames = [images(), images()]
        frames[1][1].paste((180, 180, 180), (140, 108, 180, 109))
        for policy, menu in [(approach(), []), (table(), [CLOSE])]:
            a, b = [vote(policy, pair, menu) for pair in frames]
            self.assertEqual(a['reason'], 'table_close_trial' if menu else 'preclose_ready')
            self.assertEqual(b['reason'], 'close_projection_unverified' if menu else 'preclose_ready')
            self.assertEqual(b['action'], 'hold')
            self.assertEqual(b['closeEvidence']['projection']['state'], 'bracket_unverified')
            self.assertFalse(verified_window([a['closeEvidence'], b['closeEvidence']]))
            report = assess(policy, samples(policy, frames, closing=bool(menu)), frames)
            self.assertEqual(report['state'], 'hold')

    def test_projection_drift_or_absence_never_inherits_an_earlier_vote(self):
        for policy, menu in [(approach(), []), (table(), [CLOSE])]:
            rows = [vote(policy, images(shift=i), menu)['closeEvidence'] for i in (0, 1)]
            self.assertTrue(verified_window(rows))
            self.assertFalse(verified_window([rows[0], None]))
            for change in [dict(threeColumnPx=[80]*3), dict(threeColumn='unobserved')]:
                copy = deepcopy(rows)
                copy[0]['projection']['side'].update(change)
                self.assertFalse(verified_window(copy))

    def test_live_terminal_uses_current_evidence_and_dispatch_reserve(self):
        frames = [images(), images(shift=1)]
        for policy, menu in [(approach(), []), (table(), [CLOSE])]:
            rows = []
            for i, pair in enumerate(frames):
                row = vote(policy, pair, menu)
                stamp = 10.1 + .14*i
                row.update(sample(row['action'], stamp, i), decidedAt=stamp+.08, modelAction=row['action'],
                           previousPair=_previous_vote(rows[-1], measure_m3=False, session='test', response=True,
                                                       sequence_v2=True, candidates=True, agreement=False) if rows else None)
                rows.append(row)
            catalog = SimpleNamespace(sequence_v2=True, table_grip=bool(menu), regrip=False,
                                      label=CLOSE, profiles=menu, eligible_at=lambda angle: menu)
            control = VisualControl(lambda: rows[-1], .69, .69, clock=lambda: now, dispatch_reserve=.4)
            step = _VisualStep(control, catalog, lambda: (214., 10.), None, lambda *args: None,
                               None, None, None, False, False, False, False, None)
            payload = json.dumps(rows[-1], allow_nan=False).encode()
            self.assertLess(len(payload), 8192)
            rows[-1] = json.loads(payload)
            rows[0] = rows[-1]['previousPair']
            self.assertNotIn('previousPair', rows[0])
            now = 10.4
            self.assertEqual(step.select(None, set(), None), None if menu else 'preclose_ready')
            if menu:
                step._check_sequence_scene(rows)
                for key in ('unsafeMotionCommandId', 'observationExpiredAt', 'motionDecision'):
                    rows[0][key] = 'cancel'
                    with self.assertRaisesRegex(ValueError, 'scene_unstable_before_dispatch'):
                        step._check_sequence_scene(rows)
                    del rows[0][key]
                del rows[0]['closeEvidence']
                with self.assertRaisesRegex(ValueError, 'scene_unstable_before_dispatch'):
                    step._check_sequence_scene(rows)
            else:
                now = 10.55
                self.assertEqual(step.select(None, set(), None), 'insufficient_dispatch_reserve')
                now = 10.4
                rows[0]['closeEvidence']['features']['nx'] += .1
                self.assertEqual(step.select(None, set(), None), 'close_projection_unverified')

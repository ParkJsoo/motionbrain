"""접근을 별도 실행하거나 영수증을 주입하지 않고 같은 모의 원장에서 이격까지 진행한다."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from learning.action_execution import BoundedActionExecutor
from learning.dual_view_policy import ACTIONS, Catalog
from learning.postclose_cycle import LABELS, _jaw_binding
from learning.postclose_simulation import simulate_full_cycle
from tests.test_dual_view_policy import command
from tests.test_postclose_cycle import PROFILES, sample, set_jaws
from tests.test_postclose_simulation import CycleFixture


class FullCycleFixture(CycleFixture):
    def __init__(self, label):
        super().__init__(offset=1.5)
        self.world.now = .05
        if label == 'shoulder/down':
            self.shoulder_zero = 220.005
        self.capacity = 6
        pairs = [sample(t, 116, 0, label, None) for t in (.1, .23)]
        for row in pairs:
            set_jaws(row, 116, top=80)
            row['jawEvidence'].update(sideOverlapDepthPx=None, sideDistalDepthPx=None)
            row.update(stage='approach', candidateVerifiedOffAt=.05, bankSha256=self.start['bankSha256'],
                       eligibleActions=[label], lastDissent={}, lastUnsafeHold=0)
            row['jawBinding'] = _jaw_binding(row)
        self.initial = self.window = dict(bootId=self.boot, clockId=self.host_clock_id, cursor=0,
                                          bankSha256=self.start['bankSha256'], off=self.off(), pairs=pairs)
        self.world.now = .34

    def capability(self):
        return dict(recordCount=self.submit_count, recordCapacity=self.capacity)

    def settle(self, stage, result):
        if stage != 'approach':
            return super().settle(stage, result)
        for window in [self.start, *self.steps]:
            for key in ('off', 'endOff'):
                if key in window:
                    proof = window[key]['state']['outputProof']
                    proof['sequenceBefore'] += len(self.entries)
                    proof['sequenceAfter'] += len(self.entries)
        for row in self.start['pairs']:
            row['previousCommandId'] = result['commandId']
        self.advance()
        self.start['endOff'] = self.off()
        return self.start


class FullCycleTest(unittest.TestCase):
    def setup_cycle(self, label='shoulder/down'):
        self.port = FullCycleFixture(label)
        self.profiles = deepcopy(PROFILES)
        if label == 'elbow/down':
            self.profiles[label] = dict(command=dict(command(*ACTIONS[label]), durationMs=300))
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.executor = BoundedActionExecutor(Path(directory.name)/'journal.db', self.port,
                                              Catalog(self.profiles), clock=self.port)
        self.addCleanup(self.executor.close)

    def run_cycle(self):
        return simulate_full_cycle(self.profiles, self.port.initial, self.executor, self.port)

    def test_one_owner_from_empty_approach_to_final_stop(self):
        for label in ('shoulder/down', 'elbow/down'):
            with self.subTest(label=label):
                self.setup_cycle(label)
                report = self.run_cycle()
                self.assertTrue(report['sameEpisodeSimulationComplete'], (report['stage'], report['reason']))
                self.assertTrue(report['approachBound'] and report['virtualSupportAssumed'])
                self.assertEqual(report['supportReview']['state'], 'table_height_only')
                self.assertFalse(report['supportReview']['releaseAllowed'])
                self.assertFalse(report['controlEligible'] or report['loadTransferVerified'])
                self.assertEqual([r['actionLabel'] for r in report['actions']], [label, *LABELS])
                self.assertTrue(all(v == 0 for v in self.port.world.speeds.values()))
                self.assertFalse(self.run_cycle()['complete'])
                self.assertEqual(self.port.submit_count, 6)

    def test_refuse_before_first_output(self):
        for case in ('capacity', 'unclear', 'overlap', 'changed_tip', 'depth', 'dissent',
                     'missing_return', 'virtual_table', 'stale'):
            with self.subTest(case=case):
                self.setup_cycle()
                row = self.port.initial['pairs'][0]
                if case == 'capacity':
                    self.port.capacity = 5
                elif case == 'unclear':
                    row['tipY'] = 631
                    row['jawBinding'] = _jaw_binding(row)
                elif case == 'changed_tip':
                    row['tipY'] += 1
                elif case == 'depth':
                    row['jawEvidence']['sideDistalDepthPx'] = [5, 5, 5]
                    row['jawBinding'] = _jaw_binding(row)
                elif case == 'overlap':
                    row['jawEvidence']['sideOverlapDepthPx'] = [20]*3
                    row['jawBinding'] = _jaw_binding(row)
                elif case == 'dissent':
                    row['modelAction'] = 'hold'
                elif case == 'missing_return':
                    self.executor.limits = Catalog({k:v for k, v in self.profiles.items() if k != 'shoulder/up'})
                elif case == 'virtual_table':
                    self.port.virtual_table = False
                else:
                    self.port.sleep(.3)
                out = self.run_cycle()
                self.assertFalse(out['complete'])
                self.assertEqual((out['stage'], self.port.submit_count), ('approach', 0))

    def test_cancelled_approach_never_closes(self):
        self.setup_cycle()
        self.port.change_active = True
        out = self.run_cycle()
        self.assertEqual((out['reason'], self.port.submit_count, self.port.cancel_count),
                         ('approach_not_completed', 1, 1))

    def test_shoulder_requires_full_settle_time_before_close(self):
        self.setup_cycle()
        row = self.port.start['pairs'][0]
        for key in ('extClock', 'nearClock'):
            row[key].update(sourceEarliest=1.95, sourceLatest=1.97)
        row['jawBinding'] = _jaw_binding(row)
        self.port.start['off']['at'] = 1.9
        for p in self.port.start['pairs']:
            p['candidateVerifiedOffAt'] = 1.9
        out = self.run_cycle()
        self.assertEqual((out['reason'], self.port.submit_count), ('approach_not_settled', 1))

    def test_no_open_without_independent_simulated_support(self):
        self.setup_cycle()
        settle = self.port.settle

        def omit_support(stage, result):
            window = settle(stage, result)
            window.pop('virtualSupport', None)
            return window

        self.port.settle = omit_support
        out = self.run_cycle()
        self.assertTrue(out['supportReview']['windowComplete'])
        self.assertEqual((out['reason'], self.port.submit_count), ('virtual_support_unconfirmed', 4))

    def test_manual_reposition_or_lost_progress_ends_approach(self):
        for case in ('moved', 'no_progress', 'other_policy', 'stale_stop', 'drift'):
            with self.subTest(case=case):
                self.setup_cycle()
                if case == 'drift':
                    self.port.start['off']['state']['shoulderAngle']['angleDeg'] += .3
                for row in self.port.start['pairs']:
                    if case == 'moved':
                        obj = row['external']['object']
                        obj['bbox'][0] += 10
                        obj['center'][0] += 10
                    elif case == 'no_progress':
                        set_jaws(row, 116, top=80, depth=74)
                    elif case == 'other_policy':
                        row['bankSha256'] = 'a'*64
                    elif case == 'stale_stop':
                        row['nearClock']['sourceEarliest'] -= 1.
                    row['jawBinding'] = _jaw_binding(row)
                out = self.run_cycle()
                self.assertFalse(out['complete'])
                self.assertEqual(self.port.submit_count, 1)

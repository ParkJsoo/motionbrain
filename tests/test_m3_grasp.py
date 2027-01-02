"""분할 닫기, 하강 전 중단과 들기 전 관측의 인과 경계를 검사한다."""
from copy import deepcopy
from pathlib import Path
import unittest
from unittest.mock import patch

from learning import postclose_cycle as cycle
from learning.device_adapter import DeviceReadError
from tests.test_m3_fusion import check, shifted_views
from tests.test_m3_load_return import reading, record
from tests.test_m3_repeat_input import repeated
from tests.test_postclose_cycle import sample, set_jaws
from tools.replay_m3_load_return import align, replay


def split():
    before, ring, reads = record()
    entries = ring['entries']
    entries[1:1] = [dict(entries[1], atMs=2810), dict(entries[2], atMs=2870)]
    for i, entry in enumerate(entries, 1):
        entry['sequence'] = i
    for r in reads:
        proof = r['state']['outputProof']
        if r['state']['uptimeMs'] == 2950:
            r.update(reading(2950, 3))
        elif proof['sequenceAfter'] > 1:
            proof['sequenceBefore'] += 2
            proof['sequenceAfter'] += 2
    return before, ring, reads


class PreLift(unittest.TestCase):
    def setUp(self):
        self.before, self.ring, self.reads = split()
        self.stops = align(self.before, self.ring, self.reads)
        self.rows = deepcopy(shifted_views())

    def test_pre_lift_replay_bounds_image_selection_before_decoding(self):
        def decode(folder, plan, stops, height):
            self.assertEqual(stops, self.stops[:3])
            return [r for r in self.rows if r['decidedAt'] <= stops[-1]['until']]

        plan = dict(controllerBootId=self.before['boot'], controllerProfile='dual_view_sequence_v2')
        args = (Path('synthetic'), self.before, self.ring, self.reads, 180)
        with patch('tools.replay_m3_load_return.capture.read', return_value=plan), \
                patch('tools.replay_m3_load_return._rows', side_effect=decode):
            result = replay(*args, pre_lift_only=True)
            with self.assertRaisesRegex(ValueError, 'incompatible_replay_stages'):
                replay(*args, pre_lift_only=True, manual_opening=True)
        self.assertEqual(result['scope'], 'pre_lift_only')
        self.assertEqual(result['reason'], 'before_lift')
        self.assertEqual(result['preLift'], check(self, self.stops, self.rows)['preLift'])
        self.assertFalse(result['windows'])

    def test_near_proximity_does_not_replace_missing_side_evidence(self):
        for depth, reason in [(None, 'unobserved'), ([10]*3, 'out_of_range'), ([], 'invalid_measurement')]:
            rows = deepcopy(self.rows)
            row = rows[4]
            row['jawEvidence']['sideOverlapDepthPx'] = depth
            row['jawBinding'] = cycle._jaw_binding(row)
            pre = check(self, self.stops, rows)['preLift']
            self.assertEqual(pre['state'], 'hold')
            self.assertEqual(pre['pairIssues'], {'postclose_side_overlap_unverified': 1})
            channels = pre['channels']
            self.assertEqual(channels['nearProximity'], {'both': pre['count']})
            self.assertEqual(channels['sideOverlap'][reason], 1)
            self.assertFalse(channels['controlEligible'] or channels['trainingEligible']
                             or channels['evaluationEligible'])

    def test_reopening_is_chronological_and_does_not_include_lift(self):
        set_jaws(self.rows[3], 64)
        set_jaws(self.rows[4], 58)
        set_jaws(self.rows[5], 59)
        data = check(self, self.stops, self.rows)['preLift']['channels']
        self.assertEqual(data['maxReopeningPx'], 2)
        self.assertEqual(data['objectShiftXRangePx'], [0, 0])

    def test_close_prefix_is_independent_of_the_lift_and_return(self):
        self.reads.append(reading(6460, 5))
        self.reads.sort(key=lambda r: r['start'])
        report = check(self, align(self.before, self.ring, self.reads), self.rows)
        self.assertEqual(report['assessment'], 'load_transfer_candidate')
        self.assertEqual([(s['cursor'], s['offSamples']) for s in report['closeSegments']], [(3, 1), (5, 11)])
        self.assertEqual(report['preLift']['state'], 'lift_candidate')
        self.assertFalse(report['preLift']['controlEligible'])
        self.ring['entries'] = self.ring['entries'][:5]
        reads = [r for r in self.reads if r['state']['outputProof']['sequenceAfter'] <= 5]
        stops = align(self.before, self.ring, reads)
        rows = [r for r in self.rows if r['decidedAt'] <= stops[-1]['until']]
        partial = check(self, stops, rows)
        self.assertEqual(partial['reason'], 'before_lift')
        self.assertEqual(partial['preLift'], report['preLift'])

    def test_interrupted_lift_preserves_preceding_decision(self):
        entries = self.ring['entries'][:7]
        for axis in range(1, 6):
            entries.append(dict(entries[6], motor=axis, sequence=7+axis, atMs=9500))
        self.ring['entries'] = entries
        stops = align(self.before, self.ring, self.reads)
        report = check(self, stops, self.rows)
        self.assertEqual(report['reason'], 'interrupted_before_return')
        self.assertEqual(report['preLift']['state'], 'lift_candidate')
        self.assertFalse(report['windows'])
        entries.pop()
        with self.assertRaisesRegex(ValueError, 'incomplete_manual_stop'):
            align(self.before, self.ring, self.reads)

    def test_global_stop_during_motion_never_finishes_the_movement(self):
        for length, when in ((6, 6900), (8, 12900)):
            entries = self.ring['entries'][:length]
            for axis in range(1, 6):
                entries.append(dict(entries[4], motor=axis, sequence=length+axis, atMs=when))
            stops = align(self.before, dict(self.ring, entries=entries), self.reads)
            self.assertEqual(stops[-1]['cursor'], length-1)
            self.assertEqual(stops[2]['nextMs'], 6500)
            result = check(self, stops, self.rows)
            self.assertEqual(result['reason'], 'interrupted_before_return')
            self.assertEqual(result['preLift']['state'], 'lift_candidate')
            self.assertFalse(result['windows'])

    def test_no_reopening_other_axis_or_inconsistent_pause(self):
        for i, change in [(3, dict(pwm=100)), (3, dict(motor=2)), (5, dict(motor=1, pwm=100)),
                          (7, dict(motor=1, pwm=-100))]:
            ring = deepcopy(self.ring)
            ring['entries'][i].update(change)
            with self.subTest(i=i, change=change), self.assertRaises(ValueError):
                align(self.before, ring, self.reads)
        pause = next(r for r in self.reads if r['state']['uptimeMs'] == 2950)
        pause['state']['motorEnabled'] = True
        with self.assertRaises(DeviceReadError):
            align(self.before, self.ring, self.reads)

    def test_interrupted_second_lift_keeps_first_return(self):
        before, ring, reads = repeated()
        entries = ring['entries'][:11]
        for axis in range(1, 6):
            entries.append(dict(entries[10], motor=axis, sequence=11+axis, atMs=26000))
        stops = align(before, dict(ring, entries=entries), reads)
        for tick in range(2040, 2600, 25):
            self.rows.append(sample(100+tick/100, 60, 51 if tick > 2110 else 1, 'hold', None))
        prior = check(self, stops[:-1], self.rows)
        self.assertEqual(prior['assessment'], 'load_transfer_candidate')
        result = check(self, stops, self.rows)
        self.assertEqual(result['windows'], prior['windows'])
        self.assertEqual(result['assessment'], 'unknown')
        self.assertEqual(result['reason'], 'interrupted_before_return')

    def test_missing_or_unbound_jaw_not_dropped(self):
        for issue in ('near_tip_missing_or_ambiguous', 'jaw_evidence_unbound'):
            rows = deepcopy(self.rows)
            r = rows[4]
            if issue == 'jaw_evidence_unbound':
                r['jawEvidence']['sideJawComponentVerified'] = False
            else:
                r['perceptionIssue'] = issue
                del r['near']
            pre = check(self, self.stops, rows)['preLift']
            self.assertEqual(pre['state'], 'hold')
            self.assertEqual(pre['pairIssues'], {issue: 1})
            self.assertEqual(pre['passedPairs'], pre['count']-1)
            self.assertEqual(pre['channels']['unverifiedPairs'], 1)
            self.assertNotIn('maxReopeningPx', pre['channels'])

    def test_late_pair_can_veto_before_lift(self):
        # 마지막 OFF 조회 뒤, 들기 전까지 들어온 한 쪽 턱 이탈도 제외하지 않는다.
        last = max((r for r in self.rows if r['decidedAt'] < self.stops[2]['until']),
                   key=lambda r: r['decidedAt'])
        self.assertGreater(last['decidedAt'], self.stops[2]['samples'][-1]['end'])
        set_jaws(last, 60, (8, 5))
        report = check(self, self.stops, self.rows)
        self.assertEqual(report['preLift']['pairIssues'], {'one_sided_close': 1})
        self.assertNotEqual(report['assessment'], 'load_transfer_candidate')

    def test_unreadable_moving_frame_is_preserved_and_blocks_fusion(self):
        row = next(r for r in self.rows if 106.5 < r['decidedAt'] < 107)
        for name in ('near', 'external', 'nearSha256', 'jawEvidence', 'jawBinding'):
            del row[name]
        row['perceptionIssue'] = 'near_tip_missing_or_ambiguous'
        result = check(self, self.stops, self.rows)
        self.assertEqual(result['assessment'], 'table_height_only')
        self.assertEqual(result['trajectory']['unverified'], [
            dict(frames=[row['frameId'], row['nearFrameId']], reason=row['perceptionIssue'])])
        self.assertIn('continuous_grip_unverified', result['windows'][-1]['fusion']['candidateBlockers'])

    def test_unstable_grip_or_stale_sensor_cannot_propose_lift(self):
        row = self.rows[3]
        obj = row['external']['object']
        obj['center'][0] += 9
        obj['bbox'][0] += 9
        row['jawBinding'] = cycle._jaw_binding(row)
        self.assertIn('unstable_grasp', check(self, self.stops, self.rows)['preLift']['blockers'])
        self.stops[2]['samples'] = self.stops[2]['samples'][:2]
        self.assertEqual(check(self, self.stops, self.rows)['preLift']['state'], 'hold')

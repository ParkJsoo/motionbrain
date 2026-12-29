"""동일한 파지에서 들기 기준 교체와 두 영상·M4의 불일치를 검증한다."""
from copy import deepcopy
from functools import lru_cache
import unittest

from learning import postclose_cycle as cycle
from learning.m3_load_return import assess_m3_return
from learning.m4_round_trip import sensor_degrees
from tests.test_m3_load_return import record, views
from tests.test_m3_repeat_input import repeated
from tests.test_postclose_cycle import sample, set_jaws
from tools.replay_m3_load_return import align


@lru_cache(maxsize=1)
def shifted_views():
    rows = deepcopy(views())
    for row in rows:
        if 107 < row['decidedAt'] < 112.5:
            set_jaws(row, 60, top=77)
    return rows


def set_angle(stop, raw):
    for sample in stop['samples']:
        sample.update(raw=raw, deg=round(sensor_degrees(raw), 2))


def check(test, stops, rows):
    result = assess_m3_return(stops, rows)
    test.assertEqual((result['action'], result['support']), ('hold', 'unknown'))
    for flag in ('releaseAllowed', 'loadTransferVerified', 'controlEligible'):
        test.assertIs(result[flag], False)
    return result


class PairedFusion(unittest.TestCase):
    def setUp(self):
        self.stops = align(*record())
        self.rows = deepcopy(shifted_views())

    def last(self, state, cause=None):
        output = check(self, self.stops, self.rows)
        self.assertEqual(output['assessment'], state, output['reason'])
        fusion = output['windows'][-1]['fusion']
        self.assertEqual(fusion['state'], state)
        if cause:
            self.assertIn(cause, fusion['candidateBlockers'])
        return fusion

    def test_agreement_is_only_a_candidate(self):
        fusion = self.last('load_transfer_candidate')
        self.assertEqual(fusion['candidateBlockers'], [])
        self.assertEqual(fusion['nearYSeparationPx'], 3)
        self.assertEqual(fusion['m4SeparationCounts'], 3)
        self.assertFalse(fusion['oneCountMargin'])
        set_angle(self.stops[-1], 2689)
        self.assertTrue(self.last('load_transfer_candidate')['oneCountMargin'])

    def test_m4_change_must_exceed_variation_within_either_pre_lift_stop(self):
        for i in (0, 1):
            self.stops = align(*record())
            set_angle(self.stops[-1], 2689)
            before = self.stops[i]
            before['samples'][-1].update(raw=2689, deg=round(sensor_degrees(2689), 2))
            state = self.last('table_height_only', 'm4_within_rest_variation')
            self.assertEqual(state['m4MarginAboveRestCounts'], 0)
            report = check(self, self.stops, self.rows)
            self.assertEqual(report['positionEvidence'][-1]['m4Comparison'], 'within_rest_variation')
            self.assertEqual(report['preLift']['m4Rest']['windows'][i]['spreadCounts'], 1)
            set_angle(self.stops[-1], 2690)
            self.assertEqual(self.last('load_transfer_candidate')['m4MarginAboveRestCounts'], 1)

    def test_old_rest_samples_only_veto_and_do_not_move_the_table_reference(self):
        self.stops[0]['after'] -= 1.
        set_angle(self.stops[-1], 2689)
        old = check(self, self.stops, self.rows)
        self.assertEqual(old['assessment'], 'load_transfer_candidate')
        self.stops[0]['samples'][-4].update(raw=2689, deg=round(sensor_degrees(2689), 2))
        changed = check(self, self.stops, self.rows)
        self.assertEqual(changed['assessment'], 'table_height_only')
        self.assertEqual(changed['windows'][0], old['windows'][0])
        self.assertEqual(changed['preLift']['m4Rest']['spreadCounts'], 1)

    def test_closing_shift_is_not_within_stop_variation(self):
        set_angle(self.stops[1], 2689)
        set_angle(self.stops[-1], 2689)
        self.stops[0]['samples'][0].update(raw=2690, deg=round(sensor_degrees(2690), 2))
        self.assertEqual(self.last('load_transfer_candidate')['m4MarginAboveRestCounts'], 1)

    def test_near_missing_reversed_or_only_one_pair_overlapping(self):
        for top in (80, 83, 77):
            self.rows = deepcopy(shifted_views())
            if top == 77:
                set_jaws(self.rows[-3], 60, top=top)
            else:
                for row in self.rows:
                    if 107 < row['decidedAt'] < 112.5:
                        set_jaws(row, 60, top=top)
            self.last('table_height_only', 'near_y_not_separated_downward')

    def test_shift_that_does_not_return_to_closed_position(self):
        for row in self.rows:
            if row['decidedAt'] > 115:
                set_jaws(row, 60, top=84)
        self.last('table_height_only', 'near_y_not_back_at_close')

    def test_crossing_closed_y_without_returning_to_it(self):
        lower = [r for r in self.rows if r['decidedAt'] > 115]
        for i, row in enumerate(lower):
            set_jaws(row, 60, top=78 if i == 2 else 86)
        self.last('table_height_only', 'near_y_not_back_at_close')
        # 두 값의 중앙값만 닫기 때와 일치하는 경우도 관측한 복귀가 아니다.
        for i, row in enumerate(lower):
            set_jaws(row, 60, top=78 if i % 2 else 82)
        self.last('table_height_only', 'near_y_not_back_at_close')

    def test_pair_during_last_read_can_only_veto(self):
        before, ring, reads = record()
        reads[-1]['end'] = 120.48
        self.stops = align(before, ring, reads)
        expected = check(self, self.stops, self.rows)['windows'][-1]
        self.rows.append(sample(120.39, 60, 1, 'hold', None))
        self.last('load_transfer_candidate')
        actual = check(self, self.stops, self.rows)['windows'][-1]
        for key in ('frames', 'spanSeconds', 'nearYRangePx', 'count'):
            self.assertEqual(actual[key], expected[key])
        set_jaws(self.rows[-1], 60, top=77)
        self.last('table_height_only', 'late_near_y_conflict')
        self.rows[-1] = sample(120.39, 60, 41, 'hold', None)
        self.last('return_unverified', 'late_external_conflict')
        self.rows[-1] = sample(120.44, 60, 41, 'hold', None)
        self.last('load_transfer_candidate')

    def test_m4_reversal_no_change_or_shared_endpoint(self):
        for raw in (2686, 2688):
            set_angle(self.stops[-1], raw)
            self.last('table_height_only', 'm4_not_separated_upward')
        set_angle(self.stops[-1], 2689)
        self.stops[-1]['samples'][-2].update(raw=2688, deg=round(sensor_degrees(2688), 2))
        self.last('table_height_only', 'm4_not_separated_upward')

    def test_external_offset_blocks_despite_other_cues(self):
        for row in self.rows:
            if row['decidedAt'] > 115:
                obj = row['external']['object']
                obj['center'][0] += 13
                obj['bbox'][0] += 13
                row['jawBinding'] = cycle._jaw_binding(row)
        self.last('return_unverified', 'table_position_unverified')

    def test_missed_jaw_during_motion_and_reused_lift(self):
        row = next(r for r in self.rows if 106.5 < r['decidedAt'] < 107)
        row['jawEvidence']['sideJawComponentVerified'] = False
        row['jawBinding'] = cycle._jaw_binding(row)
        self.last('table_height_only', 'continuous_grip_unverified')
        self.stops[3]['stage'] = 'lift'
        result = check(self, self.stops, self.rows)
        self.assertEqual(result['reason'], 'not_m3_return_sequence')
        self.assertEqual(result['assessment'], 'unknown')


class RepeatedFusion(unittest.TestCase):
    def test_short_table_stop_does_not_drop_later_repetitions(self):
        rows = deepcopy(shifted_views())
        for tick in range(2040, 4450, 25):
            up = 2110 < tick < 2650 or 3300 < tick < 3810
            row = sample(100+tick/100, 60, 51 if up else 1, 'hold', None)
            if up:
                set_jaws(row, 60, top=78)
            rows.append(row)
        for duration in (1100, 1200, 1250, 1375, 1550, 1700, 3000):
            with self.subTest(duration=duration):
                before, ring, reads = repeated()
                ring['entries'][9]['atMs'] = 15000 + duration
                stops = align(before, ring, [r for r in reads if not 115+duration/1000 <= r['start'] < 121])
                output = check(self, stops, rows)
                self.assertEqual(len(output['windows']), 9, output['reason'])
                item = output['windows'][4]
                short = item['fusion']
                self.assertEqual(item['settlingTimeElapsed'], duration > 1200)
                if duration < 1700:
                    self.assertEqual(short['state'], 'unsettled')
                    self.assertIn('settling_interval_missing', short['candidateBlockers'])
                else:
                    self.assertEqual(short['state'], 'table_height_only')
                reason = 'two_new_pairs_required' if duration == 1700 else 'observation_span_too_short'
                self.assertIn(reason, short['candidateBlockers'])
                for k in (6, 8):
                    self.assertEqual(output['windows'][k]['fusion']['state'], 'load_transfer_candidate')

    def test_missing_reads_in_full_stop_are_still_rejected(self):
        stops = align(*record())
        stops[-1]['samples'] = stops[-1]['samples'][:6]
        output = check(self, stops, deepcopy(shifted_views()))
        self.assertEqual(output['reason'], 'settled_observations_missing')
        self.assertEqual(output['assessment'], 'unknown')

    def test_next_lift_replaces_reference_and_short_lift_cannot_pass(self):
        before, ring, reads = repeated()
        # 세 번째 들기의 종료를 늦춰 공중 원본 간격을 3초 미만으로 만든다.
        ring['entries'][14]['atMs'] = 34100
        reads = [r for r in reads if not 133 <= r['start'] <= 134.1]
        stops = align(before, ring, reads)
        rows = deepcopy(shifted_views())
        for tick in range(2040, 4450, 25):
            up = 2110 < tick < 2650 or 3410 < tick < 3810
            row = sample(100+tick/100, 60, 51 if up else 1, 'hold', None)
            if up:
                set_jaws(row, 60, top=78 if tick < 2650 else 74)
            rows.append(row)
        output = check(self, stops, rows)
        first, middle, second, third = [w['fusion'] for w in output['windows'] if w['stage'] == 'lower']
        self.assertEqual([r['liftCursor'] for r in (first, middle, second, third)], [5, 5, 11, 15])
        self.assertEqual(first['state'], 'unsettled')
        self.assertEqual(middle['state'], 'load_transfer_candidate')
        self.assertEqual(second['state'], 'load_transfer_candidate')
        self.assertTrue(second['oneCountMargin'])
        self.assertEqual(second['nearYSeparationPx'], 2)
        self.assertEqual(third['candidateBlockers'], ['lift_observation_span_too_short'])
        self.assertEqual(output['assessment'], 'table_height_only')
        self.assertFalse(output['windows'][-2]['transitionAccepted'])
        # 마지막 창이 깨져도 이미 끝난 하강의 후보만 보존한다.
        stops[-1]['samples'] = []
        incomplete = check(self, stops, rows)
        self.assertEqual(incomplete['assessment'], 'unknown')
        self.assertEqual(incomplete['windows'][:7], output['windows'][:7])

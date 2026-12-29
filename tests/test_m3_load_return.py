"""수동 M3 하강의 시계·출력·영상 근거와 개방 보류 회귀 시험."""
from copy import deepcopy
from functools import lru_cache
import unittest

from learning import postclose_cycle as cycle
from learning.device_adapter import DeviceReadError
from learning.m3_load_return import assess_m3_return
from learning.m4_round_trip import STEP, sensor_degrees
from tests.test_postclose_cycle import BOOT, off, sample, set_jaws
from tools.replay_m3_load_return import align


def reading(ms, cursor, raw=2688):
    t = 100 + ms / 1000
    state = off(t, cursor, round(sensor_degrees(raw), 2))['state']
    state.update(uptimeMs=ms, state='IDLE' if cursor == 1 else 'ARMED')
    state['shoulderAngle'].update(raw=raw, rawDeg=round(raw*STEP, 2))
    return dict(start=t-.01, end=t+.01, state=state)


def record():
    outputs = [(500, 1, 0), (3000, 1, -100), (4000, 1, 0), (6500, 3, -100), (7000, 3, 0),
               (12500, 3, 100), (13000, 3, 0), (14040, 3, 100), (15000, 3, 0), (20500, 1, 100)]
    ring = dict(bootId=BOOT, dropped=0, clockDomain='controller_boot_millis', evidence='driver_write',
                entries=[dict(sequence=i, atMs=t, motor=m, pwm=p, actionOrdinal=0,
                              reason='driver_write' if p else 'forced_off')
                         for i, (t, m, p) in enumerate(outputs, 1)])
    before = dict(at=100.81, state=reading(800, 1)['state'], boot=BOOT, cursor=1,
                  ring=dict(ring, entries=deepcopy(ring['entries'][:1])))
    readings = [reading(t, k, 2691 if k == 9 else 2688)
                for k, start, end in [(1, 800, 3000), (3, 4000, 6500), (5, 7000, 12500),
                                      (7, 13000, 14040), (9, 15000, 20500)]
                for t in range(start+150, end-40, 250)]
    return before, ring, readings


@lru_cache(maxsize=1)
def views():
    rows = []
    for tick in [220, 245, 270, *range(540, 2040, 25)]:
        raised = 670 < tick < 1300
        row = sample(100+tick/100, 100 if tick < 300 else 60, 51 if raised else 1, 'hold', None)
        if raised:
            obj = row['external']['object']
            obj['center'][0] -= 38
            obj['bbox'][0] -= 38
            row['jawBinding'] = cycle._jaw_binding(row)
        rows.append(row)
    return rows


class ManualReturn(unittest.TestCase):
    def setUp(self):
        self.stops = align(*record())
        self.rows = deepcopy(views())

    def assess(self, reason='load_transfer_unverified'):
        result = assess_m3_return(self.stops, self.rows)
        self.assertEqual(result['reason'], reason)
        self.assertEqual((result['action'], result['support']), ('hold', 'unknown'))
        for key in ('releaseAllowed', 'controlEligible', 'loadTransferVerified'):
            self.assertIs(result[key], False)
        return result

    def test_height_precedes_m4_change_without_certifying_support(self):
        result = self.assess()
        _, _, lifted, first, second = result['windows']
        self.assertEqual((lifted['risePx'], lifted['shiftXPx']), (50, -38))
        self.assertEqual(first['position'], 'table_height_between_jaws')
        self.assertEqual((first['evidence'], first['pauseMs']), ('unsettled', 1040))
        self.assertIn('settling_interval_missing', first['blockers'])
        self.assertEqual(first['m4DeltaFromLiftDeg'], 0)
        self.assertEqual(second['nearDeltaFromLiftPx'], [0, 0, 0])
        self.assertEqual(second['m4DeltaFromLiftDeg'], .26)
        self.assertEqual(second['evidence'], 'return_with_m4_change')
        self.assertTrue(result['trajectory']['allPairsPassJawChecks'])
        moving = result['trajectory']['duringM3']
        self.assertEqual({p['offCursor'] for p in moving}, {5, 7, 9})
        for point in moving:
            row = next(r for r in self.rows if r['frameId'] == point['frames'][0])
            stop = next(s for s in self.stops if s['cursor'] == point['offCursor'])
            self.assertGreater(row['extClock']['sourceEarliest'], stop['driveAfter'])
            self.assertLess(row['nearClock']['sourceLatest'], stop['driveUntil'])
        self.assertEqual(result['position'], 'table_height_between_jaws')

    def test_no_later_stage_needed_for_first_pause(self):
        expected = self.assess()['windows'][:-1]
        self.stops.pop()
        self.rows = [r for r in self.rows if r['decidedAt'] <= self.stops[-1]['until']]
        self.assertEqual(self.assess('settling_interval_missing')['windows'], expected)

    def test_equal_one_count_and_reverse_angles_are_not_load_labels(self):
        for raw in (2688, 2689, 2685):
            for s in self.stops[-1]['samples']:
                s.update(raw=raw, deg=round(sensor_degrees(raw), 2))
            last = self.assess()['windows'][-1]
            self.assertEqual(last['m4RangesDisjoint'], raw != 2688)
            self.assertEqual(last['m4']['rawRange'], [raw, raw])

    def test_one_sided_return(self):
        set_jaws(self.rows[-3], 60, (8, 5))
        self.assertEqual(self.assess('one_sided_close')['position'], 'unknown')

    def test_elapsed_time_does_not_imply_stable_or_returned(self):
        for rises, reason in [((8, 44), 'external_object_not_stable'), ((20, 20), 'above_table')]:
            self.rows = deepcopy(views())
            for i, row in enumerate(self.rows):
                if row['decidedAt'] > 115:
                    obj = row['external']['object']
                    for key, dim in [('bbox', 1), ('center', 1)]:
                        obj[key][dim] -= rises[i % 2]
                    obj['bottom'] -= rises[i % 2]
                    row['jawBinding'] = cycle._jaw_binding(row)
            last = self.assess(reason)['windows'][-1]
            self.assertTrue(last['settlingTimeElapsed'])
            self.assertNotIn('settled', last)
            self.assertEqual(last['evidence'], 'return_unverified')

    def test_motion_gap_keeps_only_static_evidence(self):
        row = next(r for r in self.rows if 106.5 < r['decidedAt'] < 107)
        row['jawEvidence']['sideJawComponentVerified'] = False
        row['jawBinding'] = cycle._jaw_binding(row)
        result = self.assess('continuous_grip_unverified')
        self.assertEqual(result['position'], 'table_height_between_jaws')
        self.assertEqual(result['trajectory']['unverified'], [
            dict(frames=[row['frameId'], row['nearFrameId']], reason='postclose_side_overlap_unverified')])

    def test_missing_motion_interval(self):
        self.rows = [r for r in self.rows if not 106.5 < r['decidedAt'] < 107.5]
        self.assess('observation_gap')

    def test_repeated_or_unordered_observations(self):
        self.rows.insert(10, self.rows[10])
        self.assess('reused_frame_or_changed_session')
        self.rows.pop(10)
        self.stops[-1]['cursor'] = self.stops[-2]['cursor']
        self.assess('invalid_stop_clock')

    def test_stale_or_missing_stop_evidence(self):
        samples = self.stops[-1]['samples']
        last = samples[-1]
        last['raw'] = 2688
        self.assess('invalid_off_sample')
        last['deg'] = round(sensor_degrees(last['raw']), 2)
        self.assess('post_stop_drift')
        del samples[-5:]
        self.assess('expired_stop_observation')
        del samples[6:9]
        self.assess('off_sensor_gap')


class OutputTiming(unittest.TestCase):
    def test_even_matching_snapshots_must_agree_with_starting_idle(self):
        for change in [dict(atMs=7900), dict(pwm=-100, reason='driver_write')]:
            before, ring, rows = record()
            for log in [ring, before['ring']]:
                log['entries'][0].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'initial'):
                align(before, ring, rows)

    def test_mismatched_boot_history_motor_sign_or_action(self):
        for i, change in [(0, dict(pwm=1)), (3, dict(motor=4)), (5, dict(pwm=-10)),
                          (6, dict(actionOrdinal=1)), (7, dict(sequence=10)), (8, dict(pwm=100))]:
            before, ring, rows = record()
            ring['entries'][i].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                align(before, ring, rows)
        before, ring, rows = record()
        ring['bootId'] = 'a'*32
        with self.assertRaisesRegex(ValueError, 'wrong_output_source'):
            align(before, ring, rows)

    def test_no_use_of_late_response_or_post_open_state(self):
        before, ring, rows = record()
        stops = align(before, ring, rows)
        i = next(i for i, r in enumerate(rows) if r['state']['outputProof']['sequenceAfter'] == 7)
        rows[i-1]['end'] = 112.51
        rows.append(dict(start=120.51, end=120.52))
        actual = align(before, ring, rows)
        self.assertEqual(actual[2]['samples'], stops[2]['samples'][:-1])
        self.assertEqual(actual[3:], stops[3:])

    def test_status_in_motion_matches_driver(self):
        before, ring, rows = record()
        moving = reading(6700, 4)
        s = moving['state']
        s['motorEnabled'] = True
        s['motors']['M3'].update(enabled=True, speed=-100)
        expected = align(before, ring, rows)
        rows.insert(next(i for i, r in enumerate(rows) if r['start'] > moving['end']), moving)
        self.assertEqual(align(before, ring, rows), expected)
        s['motors']['M3']['speed'] = -50
        with self.assertRaisesRegex(ValueError, 'manual_drive_mismatch'):
            align(before, ring, rows)

    def test_readback_must_agree_with_clock_sensor_and_five_outputs(self):
        for change in [dict(uptimeMs=200), dict(motorEnabled=True), dict(shoulderAngle=dict(raw=0)),
                       dict(shoulderAngle=dict(ageMs=200)), dict(outputProof=dict(sequenceBefore=2))]:
            before, ring, rows = record()
            for key, value in change.items():
                state = rows[-1]['state']
                if isinstance(value, dict):
                    state[key].update(value)
                else:
                    state[key] = value
            with self.subTest(change=change), self.assertRaises((ValueError, DeviceReadError)):
                align(before, ring, rows)

    def test_no_common_clock_despite_individual_overlap(self):
        before, ring, rows = record()
        rows[-2]['start'] += .018
        rows[-1]['end'] -= .018
        with self.assertRaisesRegex(ValueError, 'status_time_mismatch'):
            align(before, ring, rows)

    def test_late_age_read_can_describe_the_same_sensor_update(self):
        before, ring, rows = record()
        i = next(i for i, r in enumerate(rows) if r['state']['uptimeMs'] == 17150)
        rows[i]['end'] = 117.211
        rows[i]['state']['shoulderAngle']['ageMs'] = 65
        rows.insert(i+1, reading(17250, 9, 2691))
        rows[i+1]['state']['shoulderAngle']['ageMs'] = 110
        result = assess_m3_return(align(before, ring, rows), views())
        self.assertEqual(result['reason'], 'unordered_m4_samples')
        self.assertFalse(result['releaseAllowed'])

"""기준 구도의 빈 집게 판정과 양자화된 왕복 각도 가설. 실제 영상이나 제어기 연결 없음."""
import unittest

from learning import m4_round_trip as review
from learning.action_execution import canonical_request
from learning.device_adapter import DeviceReadError
from learning.postclose_cycle import CLOCKS, M4_MIN_DELTA
from tests.test_action_port import status


def stationary(t=1., count=18):
    rows = []
    for i in range(count):
        at = t + .2*i
        stamp = dict(sourceEarliest=at, sourceLatest=at+.05, availableAt=at+.1)
        f = dict(review.REFERENCE, width=57, height=184, sideBox=list(review.BOX), distalDepth=None)
        index = round(at*10)
        rows.append(dict(features=f, frameId=f's:{index}', nearFrameId=f'n:{index}', candidateVerifiedOffAt=t-.2,
                         decidedAt=at+.12, extClock=stamp, nearClock=stamp.copy(), lastDissent={},
                         lastUnsafeHold=0., action='elbow/down', modelAction='elbow/down',
                         eligibleActions=['elbow/down']))
    return rows


class EmptySceneTest(unittest.TestCase):
    def test_stationary_start_does_not_authorize_control(self):
        rows = stationary()
        result = review.observation_window(rows, .8, 4.6)
        self.assertFalse(result['controlEligible'])
        self.assertAlmostEqual(result['spanSeconds'], 3.35)
        for count in (3, 5):
            with self.assertRaisesRegex(ValueError, 'insufficient'):
                review.observation_window(rows[:count], .8, rows[count-1]['decidedAt'])
        with self.assertRaisesRegex(ValueError, 'insufficient_span'):
            review.observation_window(rows[:12], .8, rows[11]['decidedAt'], phase='return')
        with self.assertRaisesRegex(ValueError, 'post_stop_candidate_changed'):
            review.observation_window(rows, .9, 4.6, phase='lower')
        with self.assertRaisesRegex(ValueError, 'insufficient_visual_time'):
            review.observation_window(rows, .8, 4.691)

    def test_no_changing_context_or_filling_gaps(self):
        for change in (dict(frameId='s:0'), dict(nearFrameId='new:3'), dict(lastUnsafeHold=1.2),
                       dict(candidateVerifiedOffAt=1.1), dict(action='hold'), dict(modelAction='hold'),
                       dict(activeCommandId='motion'), dict(nearObservationMode='open_start')):
            rows = stationary()
            rows[3].update(change)
            with self.assertRaises(ValueError, msg=change):
                review.observation_window(rows, .8, 4.6)
        rows = stationary()
        del rows[3:8]
        with self.assertRaisesRegex(ValueError, 'observation_gap'):
            review.observation_window(rows, .8, 4.6)
        for k in CLOCKS:
            rows = stationary()
            rows[2][k]['availableAt'] += .1
            with self.assertRaisesRegex(ValueError, 'invalid_observation_time'):
                review.observation_window(rows, .8, 4.6)

    def test_absolute_and_relative_coordinates_must_both_match(self):
        for change in (dict(sideBox=[822, 662, 57, 184]), dict(sx=25), dict(sy=-120), dict(ny=27),
                       dict(nx=float('nan')), dict(distalDepth=0), dict(sideObservationMode='open_start'),
                       dict(leftMargin=0), dict(objectWidth=28), dict(nearTop=20)):
            row = stationary()[0]
            row['features'].update(change)
            self.assertFalse(review.entry_matches(row), change)

    def test_displacement_and_reverse_ignore_neither_tip_nor_table(self):
        start, lowered, returned = stationary(), stationary(5.), stationary(10.)
        for row in lowered:
            row['features']['sy'] += 5
        review.observation_window(lowered, 4.8, 8.6, phase='lower')
        review.observation_window(returned, 9.8, 13.6, phase='return')
        self.assertEqual(review.empty_displacement(start, lowered)['tipY'], 5)
        self.assertEqual(review.empty_displacement(lowered, returned, returning=True)['sy'], -5)
        # 상자만 위로 2px 이동하면 상대 높이의 변화가 실제 턱의 이동처럼 보인다.
        for row in start:
            row['features']['sideBox'][1] = 644
        fake = stationary(5.)
        for row in fake:
            row['features']['sideBox'][1] = 642
            row['features']['sy'] += 2
        with self.assertRaisesRegex(ValueError, 'movement_not_observed'):
            review.empty_displacement(start, fake)
        with self.assertRaisesRegex(ValueError, 'reused_frame'):
            review.empty_displacement(start, start)

    def test_check_last_start_pair_and_reject_oscillation(self):
        start, lower = stationary(), stationary(5.)
        for row in start[-2:]:
            row['features']['sy'] += 1
        for row in lower:
            row['features']['sy'] += 2
        with self.assertRaisesRegex(ValueError, 'movement_not_observed'):
            review.empty_displacement(start, lower)
        for row in lower[::2]:
            row['features']['sy'] += 16
        with self.assertRaisesRegex(ValueError, 'unstable_observation'):
            review.observation_window(lower, 4.8, 8.6, phase='lower')
        with self.assertRaisesRegex(ValueError, 'unstable_observation'):
            review.empty_displacement(start, lower)


class EmptyAnglesTest(unittest.TestCase):
    def test_idle_gate_rejects_stale_or_unbound_samples(self):
        s = status()
        boot = 'a'*32
        s.update(schemaVersion='collection.v1', state='IDLE', motorEnabled=False, outputProof=dict(
            schemaVersion='driver_cursor.v1', bootId=boot, stable=True, sequenceBefore=7, sequenceAfter=7))
        a = s['shoulderAngle']
        a.update(active=False, manualCalibrationUnlock=False, manualGuardBlocked=False, ageMs=20, raw=2771,
                 angleDeg=219.19, manualDownBoundaryDeg=123.58, manualUpBoundaryDeg=300.12)
        self.assertEqual(review.idle_angle(s, boot, 7), 219.19)
        with self.assertRaises(DeviceReadError):
            review.idle_angle(s, boot, 8)
        for edit in (dict(ageMs=21), dict(raw=2772), dict(angleDeg=219.28),
                     dict(active=True), dict(sensorFresh=False), dict(manualDownBoundaryDeg=215)):
            with self.assertRaises(ValueError, msg=edit):
                review.idle_angle(dict(s, shoulderAngle=dict(a, **edit)), boot, 7)

    def test_all_settled_raw_values_and_prior_outlier(self):
        down, back = review.EMPTY_TARGETS
        possible = [review.sensor_degrees(r) for r in range(4096)]
        at_down = [v for v in possible if abs(v-down) <= .4]
        at_back = [v for v in possible if abs(v-back) <= .4]
        self.assertEqual((len(at_down), len(at_back)), (9, 9))
        for raw in review.OBSERVED_RAW:
            start = review.sensor_degrees(raw)
            self.assertGreater(round(start, 2)-down, M4_MIN_DELTA)
            for v in at_down:
                review.empty_stop_angles(start, v, v)
                self.assertGreater(back-round(v, 2), M4_MIN_DELTA)
            for v in at_back:
                review.empty_stop_angles(start, v, v, lower_end=at_down[4])
            with self.assertRaisesRegex(ValueError, 'post_stop_drift'):
                review.empty_stop_angles(start, at_down[0], at_down[-1])
            with self.assertRaisesRegex(ValueError, 'insufficient_movement'):
                review.empty_stop_angles(start, at_back[0], at_back[0], lower_end=at_down[-1])
        with self.assertRaisesRegex(ValueError, 'post_stop_target_unverified'):
            review.empty_stop_angles(219.19, 218.84, 218.76)

    def test_table_path_never_uses_the_empty_start_gate(self):
        self.assertEqual(review.table_targets(2772), (223.3125, 219.3125))
        for raw in (2466, 2700, 2771, 2772):
            base = review.sensor_degrees(raw)
            lift, table = review.table_targets(raw)
            self.assertLessEqual(abs(table-base), 1/32)
            self.assertEqual(lift-table, 4.)
            for target in (lift, table, *review.EMPTY_TARGETS):
                canonical_request(dict(kind='shoulder', motor=4, percent=75, durationMs=650, pwm=0,
                                       targetDegrees=target, bootId='0'*32, commandId='offline'))
        for invalid in (float('nan'), 90, 300, 219.28):
            with self.assertRaises(ValueError):
                review.table_targets(invalid)

    def test_displayed_drift_allows_equality_but_progress_requires_more(self):
        review.empty_stop_angles(219.19, 218.14, 218.32)
        with self.assertRaisesRegex(ValueError, 'insufficient_movement'):
            review.empty_stop_angles(219.19, 218.94, 218.94, lower_end=218.76)

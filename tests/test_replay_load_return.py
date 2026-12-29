"""저장된 실물 시연에서만 쓰는 시각·출력·M4 경계 검사."""
from copy import deepcopy
import unittest

from tools.replay_load_return import _idle_angles, _interval, _matches
from tests.test_postclose_cycle import off


class ManualReturnTest(unittest.TestCase):
    def test_armed_off_requires_ordered_nonoverlapping_sensor_samples(self):
        state = off(1., 12, 191.77)['state']
        state['shoulderAngle'].update(raw=2459, mountOffsetDeg=-24.35)
        first = dict(path='/status', startedAt=2., receivedAt=2.1, response=state)
        last = dict(first, startedAt=3., receivedAt=3.1)
        # 구간을 가로지른 표본과 개방 이후의 불완전한 응답은 하강 근거가 아니다.
        early = dict(first, startedAt=1.005, receivedAt=1.1)
        late = dict(first, startedAt=4., receivedAt=None, response={})
        self.assertEqual(_idle_angles([early, first, last, late], 1, 4), [191.77, 191.77])
        for invalid in (dict(late, startedAt=3.5), dict(late, startedAt=None)):
            with self.assertRaisesRegex(ValueError, 'invalid_status_time'):
                _idle_angles([first, last, invalid], 1, 4)
        for rows in ([first, first], [last, first], [first, dict(last, startedAt=2.104)]):
            with self.assertRaisesRegex(ValueError, 'unordered_m4_samples'):
                _idle_angles(rows, 1, 4)
        active = deepcopy(first)
        active.update(startedAt=2.5, receivedAt=2.6)
        active['response']['motors']['M4']['speed'] = 40
        with self.assertRaisesRegex(ValueError, 'manual_output_not_off'):
            _idle_angles([first, active, last], 1, 4)
        state['shoulderAngle']['raw'] += 1
        with self.assertRaisesRegex(ValueError, 'invalid_m4_reading'):
            _idle_angles([first], 1, 4)

    def test_future_press_cannot_extend_the_preopen_window(self):
        def write(seq, t, pwm):
            return dict(entry=dict(sequence=seq, motor=4, pwm=pwm), hostInterval=[t, t+.01])
        writes = [write(7, 1., -10), write(8, 2., 0)]
        actions = [dict(motor=4, command=dict(joint='shoulder', direction='down'),
                        evidence=dict(driverWrites=deepcopy(writes))),
                   dict(press=dict(domSequence=99, hostBounds=[4., 4.01]))]
        hit = dict(event=dict(sequence=99, eventType='mousedown'), estimatedHostInterval=[4., 4.01])
        audit = dict(driverWrites=writes+[write(9, 4.1, 10)], uiAssociations=[hit])
        self.assertEqual(_interval(actions, 0, audit), (2.01, 4.))
        actions[1]['press']['hostBounds'] = [4.2, 4.21]
        with self.assertRaisesRegex(ValueError, 'manual_press_changed'):
            _interval(actions, 0, audit)
        hit['estimatedHostInterval'] = [4.2, 4.21]
        with self.assertRaisesRegex(ValueError, 'invalid_manual_stop'):
            _interval(actions, 0, audit)
        writes[0]['entry']['pwm'] = 10
        with self.assertRaisesRegex(ValueError, 'manual_output_history_changed'):
            _interval(actions, 0, audit)
        actions[0]['evidence']['driverWrites'] = writes
        with self.assertRaisesRegex(ValueError, 'manual_drive_mismatch'):
            _interval(actions, 0, audit)

    def test_exclude_motion_and_late_delivery_without_reusing_side_frame(self):
        def frame(t):
            return dict(sourceHostBounds=[t, t+.02], availableHostTime=t+.1)
        frames = dict(external=[frame(1), frame(2), frame(3.95)], gripper=[frame(1), frame(2.01)])
        self.assertEqual(list(_matches(frames, 1., 4.)), [(frame(2), frame(2.01))])
        frames['gripper'].append(frame(2.2))
        with self.assertRaisesRegex(ValueError, 'external_pair_missing'):
            list(_matches(frames, 1., 4.))

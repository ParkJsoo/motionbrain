"""같은 수동 시연의 열기 전 판단과 열기 후 영상 판독을 분리한다."""
from copy import deepcopy
from pathlib import Path
import unittest
from unittest.mock import patch

from tests.test_m3_fusion import shifted_views
from tests.test_m3_load_return import reading, record
from tests.test_postclose_cycle import sample, set_jaws
from tools import replay_m3_load_return as replay


class ManualOpening(unittest.TestCase):
    def setUp(self):
        self.before, self.ring, self.reads = record()
        self.outputs = self.ring['entries']
        for seq, ms, pwm in ((11, 20800, 170), (12, 21000, 0), (13, 24000, 90)):
            self.outputs.append(dict(self.outputs[-1], atMs=ms, sequence=seq, pwm=pwm,
                                     reason='driver_write' if pwm else 'forced_off'))
        self.reads.extend(reading(ms, 12, 2691) for ms in range(21150, 24000, 250))
        self.rows = deepcopy(shifted_views())
        self.tail = [sample(100+i/100, 100 if i >= 2100 else 72, 1, 'hold', None)
                     for i in range(2054, 2390, 25)]
        self.original = replay.assess_m3_return(replay.align(self.before, self.ring, self.reads), self.rows)

    def opening(self):
        with patch.object(replay, 'load_observations', return_value=(
                replay.align(self.before, self.ring, self.reads), self.rows)), \
                patch.object(replay.capture, 'read', return_value={}), \
                patch.object(replay, '_rows', return_value=self.tail):
            out = replay.replay(Path('capture'), self.before, self.ring, self.reads, 180, manual_opening=True)
        result = out.pop('manualOpening')
        self.assertEqual(out, self.original)
        self.assertFalse(out['releaseAllowed'])
        self.assertFalse(out['controlEligible'])
        return result

    def test_only_image_transition_and_first_opening(self):
        self.reads.append(dict(start=124.02, end=124.05))
        result = self.opening()
        self.assertTrue(result['imageTransitionAccepted'], result)
        self.assertEqual((result['offCursor'], result['driverDurationMs'], result['peakPwm']), (12, 500, 170))
        self.assertEqual(result['minimumGapIncreasePx'], 40)
        self.assertGreaterEqual(result['minimumJawMarginPx'], 3)
        self.assertEqual([r['driverPwmRange'] for r in result['duringOpening']], [[100, 100], [100, 170]])
        self.assertEqual(result['count'], 7)
        self.assertLess(result['evidenceAvailableAt'], 124.)

    def test_wrong_motor_reversal_or_missing_stop_preserves_original(self):
        for edits in [dict(motor=2), dict(pwm=-1), dict(actionOrdinal=1), dict(atMs=20400)]:
            old = self.outputs[10]
            self.outputs[10] = dict(old, **edits)
            self.assertFalse(self.opening()['imageTransitionAccepted'])
            self.outputs[10] = old
        del self.outputs[11:]
        self.assertEqual(self.opening()['reason'], 'complete_manual_opening_required')

    def test_failed_camera_or_late_reclosing_cannot_confirm_release(self):
        self.tail[1]['perceptionIssue'] = 'near_tip_missing_or_ambiguous'
        self.assertEqual(self.opening()['reason'], 'near_tip_missing_or_ambiguous')
        del self.tail[1]['perceptionIssue']
        set_jaws(self.tail[-1], 60)
        self.assertEqual(self.opening()['reason'], 'release_gap_did_not_increase')
        self.tail[-1] = sample(123.79, 100, 1, 'hold', None)
        del self.tail[1:4]
        self.assertEqual(self.opening()['reason'], 'observation_gap')

    def test_displacement_during_opening_cannot_be_hidden_by_final_position(self):
        self.tail[0] = sample(120.54, 72, 40, 'hold', None)
        self.assertEqual(self.opening()['reason'], 'unstable_during_opening')

    def test_late_frames_cannot_extend_expired_bracketed_evidence(self):
        del self.reads[-2:]
        self.tail.append(sample(123.92, 100, 1, 'hold', None))
        self.tail.pop(-4)
        self.assertEqual(self.opening()['reason'], 'expired_opening_observation')

    def test_frame_after_final_off_read_can_only_veto(self):
        expected = self.opening()
        self.tail.append(sample(123.92, 100, 1, 'hold', None))
        actual = self.opening()
        self.assertTrue(actual['imageTransitionAccepted'])
        self.assertEqual(actual['frames'], expected['frames'])
        self.assertEqual(actual['evidenceAvailableAt'], self.tail[-1]['decidedAt'])
        set_jaws(self.tail[-1], 60)
        self.assertEqual(self.opening()['reason'], 'release_gap_did_not_increase')

    def test_mismatched_status_or_missing_off_samples(self):
        self.reads[-1]['state']['motors']['M3']['enabled'] = True
        self.assertFalse(self.opening()['imageTransitionAccepted'])
        del self.reads[-7:]
        self.assertFalse(self.opening()['imageTransitionAccepted'])

    def test_reject_reused_frame_and_unexpected_automatic_command(self):
        self.tail[0]['activeCommandId'] = 'unexpected'
        self.assertEqual(self.opening()['reason'], 'invalid_manual_observation')
        self.tail[0] = self.rows[-1]
        self.assertEqual(self.opening()['reason'], 'reused_frame_or_changed_session')

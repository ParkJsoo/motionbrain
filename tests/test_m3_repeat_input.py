"""한 번의 파지에 포함된 M3 반복 동작과 저장 원장의 수신 경계를 검사한다."""
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

from tests.test_m3_load_return import reading, record
from tools import replay_m3_load_return as replay


def repeated():
    before, ring, rows = record()
    entries = ring['entries']
    entries.pop()  # 첫 하강 뒤 개방하지 않고 같은 파지로 두 번 더 든다.
    for start, up, down, off, end in [(20500, 21100, 26500, 27000, 32500),
                                      (32500, 33000, 38100, 38900, 44500)]:
        for t, pwm in [(start, -100), (up, 0), (down, 100), (off, 0)]:
            entries.append(dict(sequence=len(entries)+1, atMs=t, motor=3, pwm=pwm, actionOrdinal=0,
                                reason='driver_write' if pwm else 'forced_off'))
        for t1, t2, k, raw in [(up, down, len(entries)-2, 2689), (off, end, len(entries), 2690)]:
            rows.extend(reading(t, k, raw) for t in range(t1+150, t2-40, 250))
    for axis in range(1, 6):
        entries.append(dict(sequence=len(entries)+1, atMs=44500, motor=axis, pwm=0,
                            actionOrdinal=0, reason='forced_off'))
    return before, ring, rows


def segment(ring, first, last):
    return dict(ring, dropped=first-1, entries=[e.copy() for e in ring['entries'][first-1:last]])


class RepeatedInput(unittest.TestCase):
    def setUp(self):
        self.before, self.ring, self.rows = repeated()
        self.older = segment(self.ring, 1, 8)
        self.newer = segment(self.ring, 6, 14)
        self.final = segment(self.ring, 14, 22)

    def align(self, *snapshots):
        return replay.align(self.before, self.final, self.rows, snapshots=iter(snapshots))

    def test_overlap_restores_all_stops_and_excludes_disarm(self):
        expected = replay.align(self.before, self.ring, self.rows)
        self.rows.append(dict(start=144.52, end=144.54))  # STOP 이후 상태는 참조하지 않는다.
        stops = self.align(self.older, self.newer)
        self.assertEqual(stops, expected)
        self.assertEqual([s['cursor'] for s in stops], list(range(1, 18, 2)))
        self.assertEqual([s['stage'] for s in stops],
                         ['table', 'close', 'lift', 'lower', 'lower', 'lift', 'lower', 'lift', 'lower'])
        self.assertEqual(stops[-1]['nextMs'], 44500)
        self.assertEqual(stops[3]['nextMs']-stops[3]['offMs'], 1040)
        self.assertTrue(all(s['samples'] and s['samples'][-1]['end'] <= s['until'] for s in stops))

    def test_previous_cycle_unchanged_by_next_lift_and_late_status(self):
        earlier = replay.align(self.before, segment(self.ring, 1, 9), record()[2])
        full = self.align(self.older, self.newer)
        self.assertEqual(earlier[:-1], full[:4])
        self.assertEqual(earlier[-1]['samples'], full[4]['samples'])
        self.rows[-1]['end'] = 144.51
        updated = self.align(self.older, self.newer)
        self.assertEqual(updated[-1]['samples'], full[-1]['samples'][:-1])
        self.assertEqual(updated[:-1], full[:-1])

    def test_no_inferred_history_across_gap_reorder_or_duplicate(self):
        for snapshots in [(), (self.older,), (self.newer, self.older),
                          (self.older, self.older, self.newer), (self.older, segment(self.ring, 9, 14))]:
            with self.assertRaisesRegex(ValueError, 'output_gap'):
                self.align(*snapshots)

    def test_changed_boot_and_shared_writes_rejected(self):
        with self.assertRaisesRegex(ValueError, 'wrong_output_source'):
            self.align(self.older, dict(self.newer, bootId='a'*32))
        for edits in [dict(atMs=12501), dict(actionOrdinal=False)]:
            self.newer['entries'][0] = dict(self.ring['entries'][5], **edits)
            with self.assertRaisesRegex(ValueError, 'output_history_changed'):
                self.align(self.older, self.newer)
        self.final['entries'][0]['pwm'] = -10
        with self.assertRaisesRegex(ValueError, 'output_history_changed'):
            self.align(self.older, segment(self.ring, 6, 14))

    def test_invalid_drive_in_an_intermediate_snapshot(self):
        for seq, edits in [(10, dict(motor=1)), (10, dict(motor=4)), (10, dict(atMs=10000)),
                           (11, dict(pwm=100, reason='driver_write')), (12, dict(pwm=-100)),
                           (12, dict(actionOrdinal=2))]:
            middle = segment(self.ring, 6, 14)
            middle['entries'][seq-6].update(edits)
            with self.subTest(seq=seq, edits=edits), self.assertRaises(ValueError):
                self.align(self.older, middle)
        with self.assertRaisesRegex(ValueError, 'incomplete_m3_return'):
            replay.align(self.before, segment(self.ring, 1, 15), self.rows)

    def test_single_zero_write_cannot_stand_in_for_all_five_axes(self):
        for edits in [dict(motor=1), dict(atMs=44000), dict(pwm=100, reason='driver_write')]:
            self.final = segment(self.ring, 14, 22)
            self.final['entries'][-1].update(edits)
            with self.assertRaises(ValueError):
                self.align(self.older, self.newer)
        self.final = segment(self.ring, 14, 21)
        with self.assertRaisesRegex(ValueError, 'incomplete_manual_stop'):
            self.align(self.older, self.newer)

    def test_cli_accepts_ordered_repeated_snapshot_options(self):
        argv = ['replay', 'capture', '--before', 'start', '--intermediate-snapshot', 'one',
                '--intermediate-snapshot', 'two', '--output-snapshot', 'end', '--readback', 'reads',
                '--reference-height', '186']
        files = {'start': self.before, 'one': self.older, 'two': self.newer, 'end': dict(ring=self.final),
                 'plan.json': dict(controllerProfile=replay.SEQUENCE_V2, controllerBootId=self.before['boot'])}
        payload = b'\n'.join(json.dumps(r).encode() for r in self.rows)
        with patch('sys.argv', argv), patch('sys.stdout', new_callable=io.StringIO) as output, \
                patch.object(replay.capture, 'read', side_effect=lambda path: files[path.name]), \
                patch.object(Path, 'read_bytes', return_value=payload), patch.object(Path, 'exists', return_value=False), \
                patch.object(replay, '_rows', return_value=[]), \
                patch.object(replay, 'assess_m3_return', return_value=dict(action='hold')) as assess:
            replay.main()
        assess.assert_called_once_with(self.align(self.older, self.newer), [])
        self.assertEqual(json.loads(output.getvalue()), dict(action='hold'))

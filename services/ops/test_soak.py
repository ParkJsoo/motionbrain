import unittest

from .soak import cursor_for, verify


class Integrity(unittest.TestCase):
    def test_cursor(self):
        pending = [{'id': 17}]
        for cursor in ('worker:7', 'worker:9', 'worker:18', 'other:10'):
            with self.assertRaises(RuntimeError):
                cursor_for(dict(type='snapshot', board={'cursor': cursor}), 'worker:9', pending)
        self.assertEqual(cursor_for(dict(type='snapshot', board={'cursor': 'worker:10'}),
                                    'worker:9', pending), 'worker:10')
        with self.assertRaises(RuntimeError):
            cursor_for(dict(type='current', cursor='worker:7'), 'worker:9', None)

    def test_output_mismatch(self):
        receipts = []
        events = []
        for i, kind in enumerate(('enqueue', 'assign', 'check', 'start', 'stage', 'command', 'output', 'succeed')):
            fields = dict(kind=kind, version=i+1, state='succeeded', actor='operator', attempt=1)
            payload = dict(kind=kind)
            if kind == 'output':
                payload.update(command_id='new', five_axes_off=True, mechanical_stop=None)
            receipts.append(dict(id=i, job_id='job', payload=payload, **fields))
            events.insert(0, dict(event_id=str(i), payload=payload.copy(), **fields))
        totals = dict(jobs=1, devices=1, running=0, queued=0, incidents=0, warnings=0)
        board = dict(totals=totals, jobs=[dict(id='job', state='succeeded', events=events)])
        verify(board, receipts, 1)
        for change in (dict(command_id='old'), dict(five_axes_off=False), dict(mechanical_stop=True)):
            events[1]['payload'] = receipts[-2]['payload'] | change
            with self.assertRaisesRegex(RuntimeError, 'history'):
                verify(board, receipts, 1)

import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from learning.action_journal import BoundedActionJournal, digest, read_journal
from learning.m3_maintenance_review import inspect_maintenance, read_before, verify_before
from tests.test_m3_maintenance import before, after


class ReviewTest(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'test.sqlite'
        self.row, self.pre = before()
        r = self.row
        journal = BoundedActionJournal(self.path, 10)
        try:
            journal.insert(r['commandId'], r['fingerprint'], r['request'], r['expiresAt'], {})
            journal.save(r['commandId'], r['phase'], r['result'])
            self.assertEqual(journal.records(), [r])
        finally:
            journal.close()
        self.pre.update(snapshotSha256=digest([r]), resolutionSnapshotSha256=digest({}))

    def test_readonly_before_and_after_never_resolve_or_dispatch(self):
        original = self.path.read_bytes()
        first = inspect_maintenance(self.path, self.pre)
        self.assertIsNone(first['after'])
        reader = Mock()
        post = after()
        reader.capability.side_effect = [post['initialCapability'], post['capability']]
        reader.output_status.side_effect = [post['initialStatus'], post['outputStatus']]
        reader.outputs.return_value = post['outputs']
        with patch('learning.m3_maintenance.time') as clock:
            clock.monotonic.side_effect = [20., 20.3]
            second = inspect_maintenance(self.path, self.pre, reader)
        self.assertFalse(second['executionAuthorized'] or second['journalChanged'])
        self.assertEqual(second['after']['outputs'], post['outputs'])
        self.assertEqual(len(reader.mock_calls), 5)
        self.assertFalse(read_journal(self.path)['ready'])
        self.assertEqual(original, self.path.read_bytes())

    def test_file_and_both_snapshot_bindings_precede_device_io(self):
        path = self.path.with_suffix('.json')
        raw = json.dumps(self.pre).encode()
        path.write_bytes(raw)
        sha = hashlib.sha256(raw).hexdigest()
        self.assertEqual(read_before(path, sha), self.pre)
        path.write_bytes(raw + b' ')
        with self.assertRaisesRegex(ValueError, 'file_changed'):
            read_before(path, sha)
        reader = Mock()
        for key in ('snapshotSha256', 'resolutionSnapshotSha256'):
            with self.assertRaisesRegex(ValueError, 'journal_changed'):
                inspect_maintenance(self.path, {**self.pre, key: '0'*64}, reader)
        self.assertEqual(reader.mock_calls, [])
        with self.assertRaises(ValueError):
            verify_before([self.row, self.row], {}, self.pre)

import fcntl
import hashlib
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest
from uuid import uuid4

import httpx

from .reconcile import SCHEMA, compare, history, report


def fixture(path, cid):
    action = dict(bootId='0'*32, commandId=cid, kind='pulse', motor=1,
                  pwm=30, durationMs=100, targetDegrees=0, percent=0)
    record = dict(action, requestedPwm=30, ordinal=1, state='completed', reason='duration_elapsed',
                  startedAtMs=20, endedAtMs=120, elapsedMs=100, overrunMs=0,
                  outputOff=True, targetReached=False)
    del record['pwm']
    result = dict(schemaVersion=SCHEMA, commandId=cid, executionState='known_terminal',
                  action=dict(request=action, record=record))
    fingerprint = hashlib.sha256(json.dumps(action, sort_keys=True).encode()).hexdigest()
    Path(str(path) + '.lock').touch()
    db = sqlite3.connect(path)
    try:
        db.execute('CREATE TABLE commands(command_id PRIMARY KEY,fingerprint,request_json,expires_at,phase,result_json)')
        db.execute('INSERT INTO commands VALUES (?,?,?,?,?,?)',
                   (cid, fingerprint, json.dumps(dict(executorSchema=SCHEMA, action=action)),
                    0, 'known_terminal', json.dumps(result)))
        db.commit()
    finally:
        db.close()


class Audit(unittest.TestCase):
    def setUp(self):
        self.path = Path(self.enterContext(tempfile.TemporaryDirectory())) / 'ledger.sqlite'
        self.job = str(uuid4())
        self.cid = str(uuid4())
        fixture(self.path, self.cid)
        self.events = [dict(id=i*2, version=i, kind='command', job_id=self.job,
                            payload=dict(command_id=cid, phase=phase)) for i, (cid, phase) in enumerate(
            [(self.cid, 'known_terminal'), ('absent', 'not_sent')], 1)]
        self.source = 'recording'

    def client(self):
        def get(req):
            self.assertEqual(req.method, 'GET')
            if req.url.path == '/v1/jobs/' + self.job:
                return httpx.Response(200, json=dict(id=self.job, version=2, source=self.source))
            self.assertEqual(req.url.path, '/v1/events')
            return httpx.Response(200, json=[self.events[int(req.url.params['after']) // 2]])
        return self.enterContext(httpx.Client(transport=httpx.MockTransport(get), base_url='http://test'))

    def test_pages_and_no_mutation(self):
        before = self.path.read_bytes()
        result = report(self.client(), self.job, self.path)
        self.assertEqual([i['status'] for i in result['items']], ['matched', 'missing'])
        self.assertNotIn(self.cid, json.dumps(result))
        self.events[0]['payload']['phase'] = 'not_sent'
        self.assertEqual(compare(self.path, self.events)[0]['status'], 'different')
        self.assertEqual(before, self.path.read_bytes())

    def test_missing_busy_and_invalid(self):
        with self.assertRaises(FileNotFoundError):
            compare(self.path.parent / 'absent', self.events)
        with Path(str(self.path) + '.lock').open('rb') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaises(BlockingIOError):
                compare(self.path, self.events)
        db = sqlite3.connect(self.path)
        db.execute("UPDATE commands SET fingerprint='incorrect'")
        db.commit()
        db.close()
        with self.assertRaises(ValueError):
            compare(self.path, self.events)

    def test_terminal_reply_for_another_request(self):
        db = sqlite3.connect(self.path)
        try:
            result = json.loads(db.execute('SELECT result_json FROM commands').fetchone()[0])
            result['action']['request'].update(commandId='other', motor=3)
            db.execute('UPDATE commands SET result_json=?', (json.dumps(result),))
            db.commit()
        finally:
            db.close()
        with self.assertRaisesRegex(ValueError, 'inconsistent terminal request'):
            compare(self.path, self.events)

    def test_refuse_simulation_and_gaps(self):
        self.source = 'simulation'
        with self.assertRaises(ValueError):
            history(self.client(), self.job)
        self.source = 'recording'
        self.events[-1]['version'] = 3
        with self.assertRaises(ValueError):
            history(self.client(), self.job)

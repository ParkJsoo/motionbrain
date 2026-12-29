"""End-to-end tests own a unique Compose project and disposable PostgreSQL volume."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from uuid import uuid4

import httpx

from .bootstrap import generate


def uid():
    return str(uuid4())


class Stack(unittest.TestCase):
    @classmethod
    def compose(cls, *args):
        return subprocess.run(['docker', 'compose', '-p', cls.project, '-f',
                               str(Path(__file__).with_name('compose.yaml')), *args],
                              env=cls.env, check=True, stdout=subprocess.PIPE, text=True).stdout

    @classmethod
    def connect(cls):
        address = cls.compose('port', 'api', '8000').strip()
        if not address.startswith('127.0.0.1:'):
            raise RuntimeError('non-local test service')
        cls.client = httpx.Client(base_url='http://' + address, trust_env=False, timeout=10)
        cls.addClassCleanup(cls.client.close)

    @classmethod
    def setUpClass(cls):
        cls.project = 'mbops-test-' + uuid4().hex
        directory = Path(cls.enterClassContext(tempfile.TemporaryDirectory())).resolve() / 'secrets'
        generate(directory)
        cls.env = dict(os.environ, OPS_SECRETS=str(directory), OPS_PORT='0')
        cls.users = json.loads((directory / 'actors.json').read_text())
        cls.addClassCleanup(cls.compose, 'down', '--volumes', '--rmi', 'local')
        # Start with the original audit-only volume, retaining a decision across upgrade.
        legacy = directory.parent / 'legacy.sql'
        legacy.write_text(Path(__file__).with_name('decisions.sql').read_text().split('-- Only decisions')[0])
        override = directory.parent / 'legacy.json'
        override.write_text(json.dumps({'services': {'db': {'volumes': [str(legacy) + ':/opt/decisions.sql:ro']}}}))
        cls.compose('-f', str(override), 'up', '--wait', '-d', 'db')
        cls.legacy_key = uid()
        cls.sql(f"""INSERT INTO ops.simulation_decisions(request_key,console_id,actor,actor_role,action,allowed)
                     VALUES ('{cls.legacy_key}',gen_random_uuid(),'viewer','viewer','{{"kind":"arm"}}',false)""")
        if cls.sql("SELECT to_regclass('ops.simulation_commands') IS NULL") != 't':
            raise AssertionError('legacy fixture already has command history')
        cls.compose('up', '--build', '--wait', '--wait-timeout', '75', '-d')
        cls.connect()

    @classmethod
    def sql(cls, statement):
        return cls.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                           '-v', 'ON_ERROR_STOP=1', '-Atc', statement).strip()

    def auth(self, role):
        return {'Authorization': 'Bearer ' + self.users[role]['token']}

    def post(self, path, payload, *, key=None, role='operator', status=200):
        headers = self.auth(role) | {'Idempotency-Key': key or uid()}
        response = self.client.post('/v1/' + path, headers=headers, json=payload)
        self.assertEqual(response.status_code, status, response.text[:200])
        return response.json()

    def get(self, path):
        return self.client.get('/v1/' + path, headers=self.auth('viewer')).raise_for_status().json()

    def new_job(self, device=None):
        if device is None:
            device = uid()
            self.post('devices', dict(id=device, label='기록', source='recording'), role='admin')
        return self.post('jobs', dict(title='기둥 집기', device_id=device))

    def step(self, job, kind, **kwargs):
        return self.post('jobs/' + job['job_id'] + '/events',
                         dict(kind=kind, version=job['version'], reason='테스트'), **kwargs)

    def advance(self, job, *steps):
        for kind in steps:
            job = self.step(job, kind)
        return job

    def test_upgrade_and_missing_history_permissions(self):
        self.assertEqual(self.sql(f"SELECT count(*) FROM ops.simulation_decisions "
                                  f"WHERE request_key='{self.legacy_key}'"), '1')
        self.assertEqual(self.get('simulation/commands?target=' + self.legacy_key), [])
        job = self.new_job()
        path = 'jobs/' + job['job_id'] + '/events'
        key = uid()
        payload = dict(kind='assign', reason='신규 시도', version=job['version'])
        assigned = self.post(path, payload, key=key)
        checking = self.step(assigned, 'check')
        self.sql('REVOKE INSERT ON ops.simulation_events FROM ops_writer')
        try:
            ready = self.client.get('/readyz')
            self.assertEqual(ready.status_code, 503)
            self.assertFalse(ready.json()['features']['history'])
            self.assertTrue(ready.json()['features']['operations'])
            self.assertEqual(self.post(path, payload, key=key), assigned)
            self.step(checking, 'start', status=503)
            self.post('jobs', dict(title='차단', device_id=job['device_id']), status=503)
            response = self.client.post('/v1/simulation/decisions', headers=self.auth('operator') |
                {'Idempotency-Key': uid(), 'X-Simulation-Gateway': self.users['gateway']['token']},
                json=dict(console_id=uid(), action=dict(kind='arm')))
            self.assertEqual(response.status_code, 503)
        finally:
            self.compose('run', '--rm', '--no-deps', 'migrate')
        self.sql('ALTER ROLE ops_writer SET default_transaction_read_only=on')
        try:
            ready = self.client.get('/readyz')
            self.assertEqual(ready.status_code, 503)
            self.assertFalse(any(ready.json()['features'].values()))
            self.assertEqual(self.client.get('/healthz').status_code, 200)
        finally:
            self.sql('ALTER ROLE ops_writer RESET default_transaction_read_only')
        self.sql('REVOKE INSERT ON ops.jobs FROM ops_writer')
        try:
            ready = self.client.get('/readyz')
            self.assertEqual(ready.status_code, 503)
            self.assertTrue(ready.json()['features']['history'])
            self.assertFalse(ready.json()['features']['authenticatedSimulation'])
        finally:
            self.sql('GRANT INSERT ON ops.jobs TO ops_writer')
        self.assertTrue(self.client.get('/readyz').json()['features']['authenticatedSimulation'])
        self.assertEqual(self.get('jobs/' + job['job_id'])['state'], 'checking')
        self.assertEqual(self.step(checking, 'start')['state'], 'running')

    def test_access(self):
        self.assertEqual(self.client.get('/v1/devices').status_code, 401)
        self.assertEqual(self.get('me')['role'], 'viewer')
        self.post('devices', dict(id='demo', label='demo', source='simulation'), status=403)
        self.post('devices', dict(id='demo', label='demo', source='live'), role='admin', status=422)
        self.post('jobs', dict(device_id='demo', title='test'), role='viewer', status=403)
        self.assertEqual(self.client.post('/v1/jobs', json={}, headers=self.auth('admin')).status_code, 422)
        self.assertFalse(self.client.get('/readyz').json()['hardwareAccess'])
        self.assertEqual(self.client.post('/actions').status_code, 404)

    def test_concurrent_replays_and_exclusive_assignment(self):
        job = self.new_job()
        key = uid()
        with ThreadPoolExecutor(8) as pool:
            replies = list(pool.map(lambda _: self.step(job, 'assign', key=key), range(8)))
        self.assertEqual(len({r['id'] for r in replies}), 1)
        self.step(job, 'assign', status=409)
        self.step(job, 'assign', key=key, role='admin', status=409)
        self.step(replies[0], 'check', key=key, status=409)
        other = self.new_job(job['device_id'])
        self.assertEqual(self.step(other, 'assign', status=409)['detail'], 'device_busy')
        self.assertEqual(self.get('jobs/' + other['job_id'])['attempts'], [])
        self.step(replies[0], 'skip')
        self.assertEqual(self.step(other, 'assign')['state'], 'assigned')
        self.assertEqual(len(self.get('jobs?device_id=' + job['device_id'])), 2)

    def test_holds_and_attempts(self):
        job = self.new_job()
        self.step(job, 'start', status=409)
        held = self.advance(job, 'assign', 'check', 'hold')
        self.assertIn(held['id'], [i['opened'] for i in self.get('incidents')])
        self.step(held, 'start', status=409)
        second = self.advance(held, 'skip', 'retry', 'assign', 'check', 'start', 'fail')
        attempts = self.get('jobs/' + job['job_id'])['attempts']
        self.assertEqual([a['outcome'] for a in attempts], ['not_started', 'failed'])
        self.assertIsNone(attempts[0]['started_at'])
        self.assertIsNotNone(attempts[1]['started_at'])
        self.assertEqual(second['attempt'], 2)
        self.assertNotIn(held['id'], [i['opened'] for i in self.get('incidents')])
        self.assertIn(held['id'], [i['opened'] for i in self.get('incidents?open_only=false')])

    def test_evidence_and_cursor(self):
        job = self.advance(self.new_job(), 'assign', 'check', 'start')
        path = 'jobs/' + job['job_id'] + '/events'
        stage = self.post(path, dict(kind='stage', name='lift', decision='들기', version=job['version']))
        base = dict(stage_id=stage['id'], observed_at='2026-12-28T13:00:00Z')
        detection = dict(sourceFrameId='s1', detectionSourceFrameId='stale', controlEligible=False,
                         imageSha256='a'*64, modelSha256='b'*64, pillarSource='yolo')
        obs = dict(base, version=stage['version'], kind='observation', camera='side',
                   frame_id='s1', image_sha256='a'*64, detection=detection)
        self.post(path, obs, status=422)
        detection['detectionSourceFrameId'] = 's1'
        self.post(path, dict(obs, stage_id=job['id']), status=409)
        observed = self.post(path, obs)
        self.assertEqual(self.get('jobs/' + job['job_id'])['source'], 'recording')
        cmd = dict(base, version=observed['version'], kind='command',
                   command_id='motion.' + uid(), phase='known_terminal')
        recorded = self.post(path, cmd)
        self.step(recorded, 'succeed', status=409)
        self.post(path, dict(cmd, version=recorded['version']), status=409)
        out = dict(base, version=recorded['version'], kind='output', command_id=cmd['command_id'],
                   response_received=True, five_axes_off=True, mechanical_stop=None, scene_stable=None)
        self.post(path, dict(out, observed_at='2026-12-27T13:00:00Z'), status=409)
        end = self.step(self.post(path, out), 'succeed')
        self.step(end, 'retry', status=409)
        events = self.get(f"events?job_id={job['job_id']}&after={stage['id']}")
        self.assertEqual([e['kind'] for e in events], ['observation', 'command', 'output', 'succeed'])
        self.assertIsNone(events[2]['payload']['mechanical_stop'])

    def test_command_warning_survives_window_and_clears_after_recovery(self):
        job = self.advance(self.new_job(), 'assign', 'check', 'start')
        path = 'jobs/' + job['job_id'] + '/events'

        def add(**data):
            nonlocal job
            job = self.post(path, dict(data, version=job['version']))
            return job['id']

        def warnings():
            return [w for w in self.get('monitor')['warnings'] if w['job_id'] == job['job_id']]

        stage = add(kind='stage', name='observe', decision='확인')
        base = dict(stage_id=stage, observed_at='2026-12-29T09:00:00Z')
        key = uid()
        add(kind='command', command_id=uid(), phase='not_sent', **base)
        add(kind='command', command_id=key, phase='known_terminal', **base)
        self.assertEqual([w['command_id'] for w in warnings()], [key])
        add(kind='output', command_id=key, response_received=True, five_axes_off=True,
            mechanical_stop=None, scene_stable=None, **base)
        self.assertEqual(warnings(), [])
        unknown = add(kind='command', command_id=uid(), phase='outcome_unknown', **base)
        for i in range(12):
            add(kind='stage', name='verify', decision=str(i))
        self.assertEqual([w['event_id'] for w in warnings()], [str(unknown)])
        self.step(job, 'succeed', status=409)
        job = self.step(job, 'interrupt')
        self.assertEqual(warnings()[0]['phase'], 'outcome_unknown')
        self.step(job, 'recover', role='admin')
        self.assertEqual(warnings(), [])

    def test_read_only_journal_comparison(self):
        from .reconcile import report
        from .test_reconcile import fixture

        job = self.advance(self.new_job(), 'assign', 'check', 'start')
        path = 'jobs/' + job['job_id'] + '/events'
        stage = self.post(path, dict(kind='stage', name='approach', decision='접근', version=job['version']))
        cid = uid()
        self.post(path, dict(kind='command', phase='known_terminal', command_id=cid, stage_id=stage['id'],
                             observed_at='2026-12-28T13:00:00Z', version=stage['version']))
        before = self.get('events?job_id=' + job['job_id'])
        with tempfile.TemporaryDirectory() as tmp, httpx.Client(
                base_url=self.client.base_url, headers=self.auth('viewer'), trust_env=False) as client:
            journal = Path(tmp) / 'test.sqlite'
            fixture(journal, cid)
            result = report(client, job['job_id'], journal)
        self.assertEqual((result['commands'], result['matched']), (1, 1))
        self.assertEqual(before, self.get('events?job_id=' + job['job_id']))

    def test_monitor_consistency_cursor_and_bounded_history(self):
        self.assertEqual(self.client.get('/v1/monitor').status_code, 401)
        job = self.advance(self.new_job(), 'assign', 'check')
        for i in range(14):
            job = self.post('jobs/' + job['job_id'] + '/events',
                            dict(kind='stage', version=job['version'], name='check', decision=str(i)))
        held = self.step(job, 'hold')
        board = self.get('monitor')
        first = board['jobs'][0]
        self.assertEqual(first['id'], job['job_id'])
        self.assertEqual((first['incident'], first['reason']), (str(held['id']), '테스트'))
        self.assertEqual(first['source'], 'recording')
        self.assertEqual([e['version'] for e in first['events']],
                         list(range(first['version'], first['version'] - 12, -1)))
        self.assertNotIn('fingerprint', json.dumps(board))
        path = '/v1/monitor?since=' + board['cursor']
        self.assertEqual(self.client.get(path, headers=self.auth('viewer')).status_code, 204)
        self.step(held, 'check')
        fresh = self.get('monitor?since=' + board['cursor'])
        self.assertNotEqual(fresh['cursor'], board['cursor'])
        self.assertEqual(fresh['totals']['incidents'], board['totals']['incidents'] - 1)
        changed = next(j for j in fresh['jobs'] if j['id'] == job['job_id'])
        self.assertIsNone(changed['incident'])
        self.assertEqual(changed['state'], 'checking')

    def test_recheck_rejects_previous_stage(self):
        job = self.advance(self.new_job(), 'assign', 'check')
        path = 'jobs/' + job['job_id'] + '/events'
        stage = dict(kind='stage', name='observe', decision='관측')
        previous = self.post(path, dict(stage, version=job['version']))
        again = self.advance(previous, 'hold', 'check')
        data = dict(kind='observation', observed_at='2026-12-28T13:00:00Z',
                    camera='near', frame_id='n1', image_sha256='a'*64)
        self.post(path, dict(data, version=again['version'], stage_id=previous['id']), status=409)
        new = self.post(path, dict(stage, version=again['version']))
        self.post(path, dict(data, version=new['version'], stage_id=new['id']))

    def test_fenced_worker_cannot_read_or_write(self):
        job = self.new_job()
        cursor = self.get('monitor')['cursor']
        try:
            self.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                         '-c', 'UPDATE ops.runtime SET instance=gen_random_uuid()')
            self.assertEqual(self.client.get('/readyz').status_code, 503)
            for path in ['me', 'events', 'devices', 'jobs', 'jobs/' + job['job_id'], 'incidents', 'monitor']:
                self.assertEqual(self.client.get('/v1/' + path, headers=self.auth('viewer')).status_code, 503)
            self.step(job, 'assign', status=503)
        finally:
            self.compose('up', '-d', '--no-deps', '--force-recreate', '--wait', 'api')
            type(self).connect()
        self.assertEqual(self.get('jobs/' + job['job_id'])['state'], 'queued')
        self.assertNotEqual(self.get('monitor?since=' + cursor)['cursor'], cursor)

    def test_restart_and_storage_outage(self):
        checking = self.advance(self.new_job(), 'assign', 'check')
        running = self.step(self.advance(self.new_job(), 'assign', 'check'), 'start')
        path = 'jobs/' + running['job_id'] + '/events'
        stage = self.post(path, dict(kind='stage', name='approach', decision='접근', version=running['version']))
        key = uid()
        payload = dict(kind='command', phase='outcome_unknown', command_id=uid(), stage_id=stage['id'],
                       observed_at='2026-12-28T13:00:00Z', version=stage['version'])
        receipt = self.post(path, payload, key=key)
        self.compose('stop', 'db')
        try:
            self.assertEqual(self.client.get('/readyz').status_code, 503)
            self.assertEqual(self.client.get('/healthz').status_code, 200)
            self.step(receipt, 'interrupt', status=503)
        finally:
            self.compose('up', '-d', '--wait', 'db')
        self.compose('up', '-d', '--no-deps', '--force-recreate', '--wait', 'api')
        type(self).connect()
        self.assertEqual(self.post(path, payload, key=key), receipt)
        self.assertEqual(self.get('jobs/' + checking['job_id'])['state'], 'held')
        events = self.get('events?job_id=' + running['job_id'])
        self.assertEqual(sum(e['kind'] == 'command' for e in events), 1)
        self.assertEqual(events[-1]['state'], 'unresolved')
        self.step(events[-1], 'start', status=409)
        self.step(events[-1], 'recover', status=403)
        closed = self.step(events[-1], 'recover', role='admin')
        self.assertEqual(closed['state'], 'aborted')
        self.assertEqual(self.get('jobs/' + running['job_id'])['attempts'][0]['outcome'], 'aborted')

    def test_simulation_decisions(self):
        path = 'simulation/decisions'
        console = uid()
        body = dict(console_id=console, action=dict(kind='jog', axis=3, direction=-1))
        self.assertEqual(self.client.get('/v1/' + path).status_code, 401)
        cursor = self.get('monitor')['cursor']
        denied = self.post(path, body, role='viewer', status=403)
        self.assertFalse(denied['allowed'])
        self.assertEqual(denied['actor'], 'viewer')
        self.assertEqual(denied, self.get(path + '?limit=1')[0])
        key = uid()
        grant = self.post(path, body, key=key)
        self.assertTrue(grant['allowed'])
        self.assertEqual(grant['action'], body['action'])
        self.assertEqual(grant['actor_role'], 'operator')
        self.post(path, body, key=key, status=409)
        self.post(path, body, key=key, role='viewer', status=409)
        self.post(path, dict(body, actor='operator'), role='viewer', status=422)
        for entry in [dict(kind='stop', token='x'), dict(kind='claim', mode='live'),
                      dict(kind='jog', axis=6, direction=1),
                      dict(kind='jog', axis=1, direction=True),
                      dict(kind='jog', axis=1, direction=0)]:
            self.post(path, dict(body, action=entry), status=422)
        last = self.post(path, dict(body, action=dict(kind='claim', mode='local')), role='admin')
        self.assertTrue(last['allowed'])
        self.assertEqual(self.get(path + '?before=' + str(last['id']) + '&limit=2'), [grant, denied])
        self.assertEqual(cursor, self.get('monitor')['cursor'])
        self.assertNotIn('token', json.dumps(self.get(path)))
        self.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                     '-v', 'ON_ERROR_STOP=1', '-f', '/opt/decisions.sql')
        self.assertEqual(self.get(path + '?limit=1'), [last])
        rights = self.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                              '-Atc', "SELECT has_table_privilege('ops_writer', "
                              "'ops.simulation_decisions', 'DELETE,UPDATE,TRUNCATE')")
        self.assertEqual(rights.strip(), 'f')

    def test_command_history(self):
        base = '/v1/simulation/'
        gateway = {'X-Simulation-Gateway': self.users['gateway']['token']}
        self.assertEqual(self.client.get('/v1/me', headers=self.auth('gateway')).status_code, 401)
        def command(kind, role='operator'):
            key = uid()
            response = self.client.post(base + 'decisions',
                headers=gateway | self.auth(role) | {'Idempotency-Key': key},
                json=dict(console_id=uid(), action=dict(kind=kind)))
            self.assertEqual(response.status_code, 403 if role == 'viewer' else 200)
            return key

        def trace(key):
            return self.get('simulation/commands?target=' + key)[0]

        def emit(key, pos, phase, elapsed=10, status=200, headers=gateway, **extra):
            result = self.client.post(base + 'commands/' + key + '/events', headers=headers,
                json=dict(position=pos, phase=phase, elapsed_ms=elapsed, detail='시험', **extra))
            self.assertEqual(result.status_code, status, result.text[:160])

        raw = self.post('simulation/decisions', dict(console_id=uid(), action=dict(kind='arm')))
        emit(raw['request_key'], 1, 'applied', status=404)
        denied = command('arm', 'viewer')
        self.assertEqual(trace(denied)['outcome'], 'denied')
        emit(denied, 1, 'applied', status=404)
        cycle = command('cycle')
        self.assertEqual(trace(cycle)['outcome'], 'waiting')
        emit(cycle, 1, 'pending', status=403, headers=self.auth('admin'))
        emit(cycle, 1, 'applied', status=409)
        emit(cycle, 1, 'pending')
        emit(cycle, 1, 'pending', status=409)
        emit(cycle, 3, 'active', status=409)
        emit(cycle, 2, 'active', elapsed=5, status=409)
        emit(cycle, 2, 'active')
        emit(cycle, 3, 'completed', status=409)
        for i, phase in enumerate(('gap','active','gap','active','completed'), 3):
            emit(cycle, i, phase)
        self.assertEqual([e['step'] for e in trace(cycle)['events']], [0,1,1,2,2,3,3])
        emit(cycle, 8, 'interrupted', status=409)
        key, stop = command('cycle'), command('stop', 'admin')
        emit(key, 1, 'pending')
        emit(key, 2, 'interrupted', cause_key=stop)
        self.assertIsNone(trace(key)['events'][-1]['cause_actor'])
        emit(stop, 1, 'applied')
        self.assertEqual(trace(key)['events'][-1]['cause_actor'], 'admin')
        self.assertEqual(self.get('simulation/commands?limit=1&before=' + str(trace(stop)['id'])), [trace(key)])
        rejected, other = command('stop'), command('cycle')
        emit(rejected, 1, 'rejected')
        emit(other, 1, 'pending')
        emit(other, 2, 'interrupted', cause_key=rejected)
        self.assertIsNone(trace(other)['events'][-1]['cause_actor'])
        lost = command('arm')
        self.compose('exec','-T','db','psql','-U','postgres','-d','motionbrain','-c',
                     "UPDATE ops.simulation_decisions SET recorded_at=now()-interval '20 seconds' "
                     f"WHERE request_key='{lost}'")
        self.assertEqual(trace(lost)['outcome'], 'unknown')
        def review(target, stage, **kwargs):
            return self.post('simulation/commands/' + target + '/reviews',
                             dict(stage=stage, note='시험 조치'), **kwargs)
        review(cycle, 'acknowledged', status=409)
        review(key, 'acknowledged', role='viewer', status=403)
        review(key, 'resolved', status=409)
        review(key, 'acknowledged')
        review(key, 'acknowledged', status=409)
        review(key, 'action')
        review(key, 'resolved', role='admin')
        self.assertEqual(trace(key)['outcome'], 'interrupted')
        self.assertEqual([r['actor'] for r in trace(key)['reviews']], ['operator','operator','admin'])
        review(lost, 'acknowledged')
        emit(lost, 1, 'applied', status=409)

    def test_attempt_evidence_and_explicit_clock(self):
        job = self.advance(self.new_job(), 'assign', 'check', 'start')
        path = 'jobs/' + job['job_id'] + '/events'
        device = job['device_id']

        def recorded(**data):
            nonlocal job
            job = self.post(path, dict(data, version=job['version']))
            return job['id']

        def summary():
            return next(g for g in self.get('analysis')['statistics'] if g['device'] == device)

        stage = recorded(kind='stage', name='grasp', decision='검사')
        frame = dict(kind='observation', stage_id=stage, camera='side', frame_id='s', image_sha256='a'*64)
        for invalid in (1000, '1000', 1010.5, '2026-12-29T00:00:00', '2026-12-29T00:00:00.000000999Z'):
            self.post(path, dict(frame, observed_at=invalid, version=job['version']), status=422)
        recorded(**frame, observed_at='2026-12-29T00:00:00.123456+09:00')
        recorded(kind='fail', reason='검사 실패')
        before = summary()
        recorded(kind='retry', reason='재할당 요청', intervention=True)
        self.assertEqual(summary(), before)
        self.assertIsNone(self.get('monitor')['jobs'][0]['manual'])
        job = self.advance(job, 'assign', 'check', 'start')
        stage = recorded(kind='stage', name='observe', decision='확인')
        recorded(kind='command', phase='not_sent', stage_id=stage, command_id=uid(),
                 observed_at='2026-12-29T10:00:00Z')
        recorded(kind='succeed', reason='등록 결과', intervention=True)
        detail = self.get('monitor')['jobs'][0]
        self.assertTrue(detail['manual'])
        self.assertFalse(detail['has_output'])
        self.assertTrue(detail['events'][0]['payload']['intervention'])
        group = summary()
        self.assertEqual([group[k] for k in ('attempts','interventions','intervention_unreported',
                                            'succeeded','success_without_output')], [2,1,1,1,1])

    def test_stop_context_without_command_and_recheck(self):
        job = self.advance(self.new_job(), 'assign', 'check')
        path = 'jobs/' + job['job_id'] + '/events'
        stage = self.post(path, dict(version=job['version'], kind='stage', name='observe', decision='확인'))
        job = stage
        for i in range(12):
            job = self.post(path, dict(kind='observation', version=job['version'], camera=('side','near')[i%2],
                                       stage_id=stage['id'], observed_at='2026-12-29T09:00:00Z',
                                       frame_id='frame-'+str(i), image_sha256='a'*64))
        job = self.step(job, 'hold')
        detail = 'analysis?job_id=' + job['job_id']
        report = self.get(detail)
        self.assertEqual(report['rows'], [])
        first, = report['stops']
        self.assertEqual(first['stage_id'], str(stage['id']))
        self.assertEqual({o['camera']: o['frame_id'] for o in first['observations']},
                         {'near': 'frame-11', 'side': 'frame-10'})
        job = self.advance(job, 'check', 'hold', 'skip', 'retry', 'assign', 'skip')
        old, latest = self.get(detail)['stops']
        self.assertEqual(old, first)
        self.assertEqual((latest['attempt'], latest['stage_id'], latest['observations']), (2, None, []))
        self.assertEqual(self.get('analysis')['stops'], [])

    def test_analysis(self):
        self.assertEqual(self.client.get('/v1/analysis').status_code, 401)
        self.assertEqual(self.client.get('/v1/analysis?job_id=' + uid(),
                                         headers=self.auth('viewer')).status_code, 404)
        device = uid()
        self.post('devices', dict(id=device, label='검증 장치', source='recording'), role='admin')
        job = self.advance(self.new_job(device), 'assign', 'check', 'hold', 'check', 'start')
        path = 'jobs/' + job['job_id'] + '/events'
        def record(**body):
            nonlocal job
            job = self.post(path, dict(body, version=job['version']))
            return job['id']
        stage = record(kind='stage', name='grasp', decision='집기')
        def frame(camera, name, at, model=None):
            data = dict(kind='observation', stage_id=stage, observed_at=at, camera=camera,
                        frame_id=name, image_sha256='a'*64)
            if model:
                data['detection'] = dict(sourceFrameId=name, detectionSourceFrameId=name,
                    modelSha256=model, imageSha256='a'*64, controlEligible=False, pillarSource='test')
            return record(**data)
        side = frame('side','s1','2026-12-29T10:00:00.123456+09:00','b'*64)
        near = frame('near','n1','2026-12-29T01:00:00.210Z')
        future = frame('near','n2','2026-12-29T01:00:03Z')
        frame('side','s2','2026-12-29T01:00:00.205Z','b'*64)
        self.post(path, dict(kind='observation', stage_id=stage, camera='near', frame_id='bad',
                             version=job['version'], image_sha256='a'*64,
                             observed_at='2026-12-30T10:00:00+16:00'), status=422)
        # Older clients could submit a timezone that PostgreSQL cannot cast.
        self.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain', '-c',
                     "UPDATE ops.events SET payload=jsonb_set(payload,'{observed_at}',"
                     f"to_jsonb('2026-12-30T10:00:00+16:00'::text)) WHERE id={future}")
        future2 = frame('near','n3','2026-12-29T01:00:03Z')
        command = dict(kind='command', phase='known_terminal', command_id=uid(),
                       stage_id=stage, observed_at='2026-12-29T01:00:00.250Z')
        for ids in [dict(side=near, near=side), dict(side=side, near=future), dict(side=side, near=future2)]:
            self.post(path, dict(command, frames=ids, version=job['version']), status=409)
        record(**command, frames=dict(side=side, near=near))
        record(kind='output', command_id=command['command_id'], stage_id=stage,
               observed_at='2026-12-29T01:00:00.390Z', response_received=True,
               five_axes_off=True, mechanical_stop=None, scene_stable=False)
        last = record(**dict(command, command_id=uid(), phase='not_sent'))
        record(kind='fail', reason='개입 후 종료', intervention=True)
        job = self.advance(job, 'retry', 'assign', 'skip')
        result = self.get('analysis?job_id=' + job['job_id'])
        older, linked = result['rows']
        self.assertEqual(older['ambiguous'], ['side'])
        self.assertIsNone(older['side'])
        self.assertIsNone(older['output'])
        self.assertEqual(older['near']['frame_id'], 'n1')
        self.assertTrue(linked['explicit'])
        self.assertEqual(linked['attempt'], 1)
        self.assertEqual(linked['side']['offset_ms'], -126.544)
        self.assertEqual(linked['near']['offset_ms'], -40)
        self.assertEqual(linked['output_ms'], 140)
        self.assertIsNone(linked['output']['mechanical_stop'])
        self.assertEqual(self.get('analysis?job_id=' + job['job_id'] + '&before=' + str(last))['rows'], [linked])
        stats = next(s for s in result['statistics'] if s['device'] == device)
        self.assertEqual([stats[k] for k in ('attempts','failed','not_started','had_hold','interventions',
                                              'commands','observations')], [2,1,1,1,1,2,5])
        bucket = next(s for s in result['statistics'] if s['model'] == 'b'*64 and s['source']=='recording')
        self.assertEqual(bucket['attempts'], 1)
        self.assertEqual(bucket['failed'], 1)
        job = self.advance(job, 'retry', 'assign', 'check', 'start')
        stage = record(kind='stage', name='retry', decision='재시도')
        frame('side', 's3', '2026-12-29T01:10:00Z', 'b'*64)
        frame('side', 's4', '2026-12-29T01:10:01Z', 'c'*64)
        self.post(path, dict(command, stage_id=stage, observed_at='2026-12-29T01:10:02Z',
                             command_id=uid(), frames=dict(side=side, near=near),
                             version=job['version']), status=409)
        job = self.step(job, 'interrupt')
        stats = self.get('analysis')['statistics']
        mixed = next(s for s in stats if s['model'] == 'multiple' and s['source']=='recording')
        self.assertEqual((mixed['attempts'], mixed['unresolved']), (1, 1))
        self.step(job, 'recover', role='admin')
        stats = self.get('analysis')['statistics']
        group = next(s for s in stats if s['device']==device)
        self.assertEqual((group['attempts'],group['had_unknown'],group['aborted']), (3,1,1))
        for group in stats:
            self.assertEqual(group['attempts'], sum(group[k] for k in (
                'succeeded','failed','aborted','not_started','held','unresolved','ongoing')))

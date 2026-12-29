import json
import unittest
from uuid import uuid4

from .disposable import disposable


class Deployment(unittest.TestCase):
    def test_deploy_and_restart(self):
        with disposable() as p:
            p.start()
            self.assertEqual(set(json.loads((p.directory / 'relay.json').read_text())), {'viewer', 'gateway'})
            self.assertEqual(p.compose('exec', '-T', 'console', 'ls', '/run/secrets'), 'actors.json')
            get = p.client.get
            self.assertEqual(get(p.console + '/').status_code, 200)
            self.assertEqual(get(p.console + '/capabilities').json(), {'live': True, 'control': 'authorized'})
            self.assertEqual(get(p.console + '/', headers={'Host': 'example.org'}).status_code, 403)
            self.assertEqual(get(p.api + '/v1/simulation/readyz', headers=p.auth('viewer')).status_code, 403)
            device = str(uuid4())
            p.post('devices', dict(id=device, label='배포 검사', source='simulation'), 'admin').raise_for_status()
            p.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                      '-c', 'REVOKE INSERT ON ops.simulation_events FROM ops_writer')
            self.assertEqual(get(p.console + '/readyz').status_code, 503)
            self.assertEqual(p.post('jobs', dict(title='차단', device_id=device)).status_code, 503)
            p.compose('run', '--rm', '--no-deps', 'migrate')
            p.compose('restart', 'api', 'console')
            p.compose('up', '--wait', '--wait-timeout', '90', '-d')
            p.api = p.url('api', 8000)
            self.assertEqual(get(p.console + '/readyz').status_code, 200)
            p.post('jobs', dict(title='재시작', device_id=device)).raise_for_status()

    def test_backup_restore(self):
        from .recovery import backup, restore

        with disposable() as source, disposable(recovery=True) as target:
            source.start()
            archive = source.directory.parent / 'ops.dump'
            device = str(uuid4())
            source.post('devices', dict(id=device, label='보존', source='simulation'), 'admin').raise_for_status()
            event = source.post('jobs', dict(title='복구', device_id=device)).raise_for_status().json()
            job = event['job_id']
            path = 'jobs/' + job + '/events'
            for step in ('assign', 'check', 'start'):
                event = source.post(path, dict(kind=step, version=event['version'],
                                               reason='검사')).raise_for_status().json()
            stage = source.post(path, dict(kind='stage', version=event['version'], name='approach',
                                           decision='접근')).raise_for_status().json()
            receipt = source.post(path, dict(kind='command', version=stage['version'], command_id=str(uuid4()),
                                             stage_id=stage['id'], observed_at='2026-12-28T13:00:00Z',
                                             phase='outcome_unknown')).raise_for_status().json()
            digest = backup(source.name, archive, source.env)
            self.assertEqual(archive.stat().st_mode & 0o777, 0o600)
            with self.assertRaises(FileExistsError):
                backup(source.name, archive, source.env)
            with self.assertRaisesRegex(ValueError, 'unused'):
                restore(archive, digest, source.env, source.name)
            with self.assertRaisesRegex(ValueError, 'checksum'):
                restore(archive, '0' * 64, target.env, target.name)
            with self.assertRaisesRegex(ValueError, 'absolute'):
                restore(archive, digest, dict(target.env, OPS_SECRETS='relative'), target.name)
            with self.assertRaises(FileExistsError):
                restore(archive, digest, source.env, target.name)
            self.assertFalse(target.compose('ps', '-aq'))
            archive.parent.chmod(0o500)
            try:
                restore(archive, digest, target.env, target.name)
            finally:
                archive.parent.chmod(0o700)
            target.start()
            restored = target.client.get(target.api + '/v1/events?job_id=' + job,
                                         headers=target.auth('viewer')).raise_for_status().json()
            self.assertEqual([row['id'] for row in restored if row['kind'] == 'command'], [receipt['id']])
            self.assertEqual(restored[-1]['state'], 'unresolved')
            self.assertGreater(int(restored[-1]['id']), int(receipt['id']))
            self.assertEqual(target.client.get(target.api + '/v1/me', headers=source.auth('viewer')).status_code, 401)
            self.assertEqual(source.client.get(source.api + '/v1/jobs/' + job,
                                              headers=source.auth('viewer')).json()['state'], 'running')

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

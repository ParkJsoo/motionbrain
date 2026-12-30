"""Exercise authentication in a dedicated, disposable Compose project."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from uuid import uuid4

from .bootstrap import generate


class Access(unittest.TestCase):
    def test_operator_and_server_ownership(self):
        project = 'ops-test-' + uuid4().hex
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / 'secrets'
            generate(directory)
            accounts = json.loads((directory / 'actors.json').read_text())

            def compose(*args):
                return subprocess.check_output(
                    ['docker', 'compose', '-p', project, '-f', 'compose.yaml', *args],
                    cwd=Path(__file__).parent,
                    env={**os.environ, 'OPS_SECRETS': str(directory), 'OPS_PORT': '0'}, text=True)

            def get(path, token, status):
                req = Request(base + path, headers={'Authorization': 'Bearer ' + token})
                try:
                    with urlopen(req, timeout=5) as response:
                        self.assertEqual(response.status, status)
                        return json.load(response)
                except HTTPError as error:
                    error.close()
                    self.assertEqual(error.code, status)

            try:
                compose('up', '--build', '--wait', '--wait-timeout', '120')
                for service in ('db', 'api'):
                    container = compose('ps', '--quiet', service).strip()
                    policy = subprocess.check_output(
                        ['docker', 'inspect', '--format', '{{.HostConfig.RestartPolicy.Name}}', container],
                        text=True).strip()
                    self.assertEqual(policy, 'unless-stopped', service)
                address = compose('port', 'api', '8000').strip()
                self.assertTrue(address.startswith('127.0.0.1:'))
                base = 'http://' + address
                get('/v1/me', 'invalid', 401)
                for actor, account in accounts.items():
                    self.assertEqual(get('/v1/me', account['token'], 200),
                                     {'actor': actor, 'role': account['role']})
                token = accounts['operator']['token']
                for path in ('/v1/jobs', '/metrics', '/openapi.json'):
                    get(path, token, 404)
                compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                        '-v', 'ON_ERROR_STOP=1', '-c', 'UPDATE ops.runtime SET instance=NULL')
                get('/v1/me', token, 503)
                get('/readyz', token, 503)
            finally:
                compose('down', '--volumes', '--rmi', 'local')

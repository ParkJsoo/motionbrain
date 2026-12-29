"""Isolated Compose fixture shared by deployment checks and simulation drills."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
from uuid import uuid4

import httpx

from .bootstrap import generate


class Project:
    def __init__(self, directory, recovery):
        self.name = 'mbops-drill-' + uuid4().hex
        self.directory = directory
        if not recovery:
            generate(directory)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1', 0))
            self.port = str(sock.getsockname()[1])
        self.env = dict(os.environ, OPS_SECRETS=str(directory), OPS_PORT='0', CONSOLE_PORT=self.port,
                        PROMETHEUS_PORT='0', GRAFANA_PORT='0')

    @property
    def users(self):
        return json.loads((self.directory / 'actors.json').read_text())

    def compose(self, *args):
        return subprocess.run(['docker', 'compose', '-p', self.name,
                               '-f', str(Path(__file__).with_name('compose.yaml')),
                               '-f', str(Path(__file__).with_name('deploy.yaml')), *args],
                              env=self.env, check=True, stdout=subprocess.PIPE, text=True).stdout.strip()

    def url(self, service, port):
        address = self.compose('port', service, str(port))
        if not address.startswith('127.0.0.1:'):
            raise RuntimeError('non-local service')
        return 'http://' + address

    def start(self):
        self.compose('up', '--build', '-d', '--wait', '--wait-timeout', '120')
        self.api = self.url('api', 8000)
        self.console = self.url('console', self.port)
        self.prometheus = self.url('prometheus', 9090)
        self.grafana = self.url('grafana', 3000)

    def auth(self, role):
        return {'Authorization': 'Bearer ' + self.users[role]['token']}

    def post(self, path, body, role='operator'):
        return self.client.post(self.api + '/v1/' + path, json=body,
                                headers=self.auth(role) | {'Idempotency-Key': str(uuid4())})


@contextmanager
def disposable(*, recovery=False):
    with tempfile.TemporaryDirectory() as temp, httpx.Client(trust_env=False, timeout=10) as client:
        project = Project(Path(temp).resolve() / 'secrets', recovery)
        project.client = client
        try:
            yield project
        finally:
            project.compose('down', '--volumes', '--rmi', 'local')

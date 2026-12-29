import time
import unittest

from .disposable import disposable


def until(predicate, timeout=55):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(1)
    raise AssertionError('monitor observation timed out')


class Monitoring(unittest.TestCase):
    def test_monitoring(self):
        with disposable() as p:
            p.start()
            get = p.client.get
            p.compose('exec', '-T', 'prometheus', 'promtool', 'check', 'config', '/etc/prometheus/prometheus.yml')
            self.assertEqual(get(p.api + '/metrics', headers=p.auth('admin')).status_code, 401)
            dashboard = p.grafana + '/api/dashboards/uid/mb-ops'
            self.assertEqual(get(dashboard).status_code, 401)
            auth = ('admin', (p.directory / 'grafana_password').read_text())
            panels = get(dashboard, auth=auth).raise_for_status().json()['dashboard']['panels']
            self.assertEqual(len(panels), 8)
            proxy = p.grafana + '/api/datasources/proxy/uid/mb-prom/api/v1/query'

            def query(expr):
                data = get(proxy, auth=auth, params={'query': expr}).raise_for_status().json()['data']
                return [float(item['value'][1]) for item in data['result']]

            until(lambda: query('up') == [1, 1] and query('mb_ops_console_ready') == [1])
            for panel in panels:
                for target in panel['targets']:
                    result = query(target['expr'])
                    if 'ALERTS' not in target['expr']:
                        self.assertTrue(result, target['expr'])
            p.compose('exec', '-T', 'db', 'psql', '-U', 'postgres', '-d', 'motionbrain',
                      '-c', 'REVOKE INSERT ON ops.simulation_events FROM ops_writer')
            alert = 'ALERTS{alertname="OperationsNotReady",alertstate="firing"}'
            until(lambda: query('mb_ops_storage_ready') == [0] and bool(query(alert)))
            p.compose('run', '--rm', '--no-deps', 'migrate')
            until(lambda: query('mb_ops_storage_ready') == [1] and not query(alert))
            p.compose('stop', 'db')
            until(lambda: query('mb_ops_storage_ready') == [0] and not query('mb_ops_incidents'))
            self.assertEqual(query('up{job="operations"}'), [1])

"""Exercise the isolated operations stack for eight hours, without device access."""
import argparse
from datetime import datetime, timezone
import json
import math
import signal
import time
from uuid import uuid4

from websockets.sync.client import connect

from .disposable import disposable

DURATION = 8 * 60 * 60
INTERVAL = 30


def cycle(p, device):
    event = p.post('jobs', dict(title='장시간 모의 운전', device_id=device)).raise_for_status().json()
    receipts = [event]
    path = 'jobs/' + event['job_id'] + '/events'

    def step(kind, **details):
        nonlocal event
        body = dict(kind=kind, version=event['version'], **details)
        event = p.post(path, body).raise_for_status().json()
        if event['payload'] != body or event['job_id'] != receipts[0]['job_id']:
            raise RuntimeError('unexpected write receipt')
        receipts.append(event)

    for kind in ('assign', 'check', 'start'):
        step(kind, reason='모의 검사')
    step('stage', name='simulation', decision='가상 출력')
    command = dict(stage_id=event['id'], command_id=str(uuid4()))
    step('command', **command, phase='known_terminal', observed_at=timestamp())
    step('output', **command, response_received=True, five_axes_off=True, mechanical_stop=None,
         scene_stable=None, observed_at=timestamp())
    step('succeed', reason='모의 기록 일치', intervention=False)
    return receipts


def timestamp():
    return datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')


def verify(board, receipts, count):
    totals = board['totals']
    if totals != dict(jobs=count, devices=1, running=0, queued=0, incidents=0, warnings=0):
        raise RuntimeError('unexpected dashboard totals')
    latest = board['jobs'][0]
    if latest['id'] != receipts[-1]['job_id'] or latest['state'] != 'succeeded' or len(receipts) != 8:
        raise RuntimeError('inconsistent job')
    for event, receipt in zip(latest['events'], reversed(receipts), strict=True):
        payload = receipt['payload'].copy()
        payload.pop('version', None)
        if 'stage_id' in payload:
            payload['stage_id'] = str(payload['stage_id'])
        if (event['event_id'] != str(receipt['id']) or event['payload'] != payload
                or any(event[k] != receipt[k] for k in ('version', 'kind', 'state', 'actor', 'attempt'))):
            raise RuntimeError('inconsistent event history')


def cursor_for(message, previous, pending):
    if message['type'] == 'current':
        if message['cursor'] != previous:
            raise RuntimeError('inconsistent heartbeat')
        return previous
    cursor = message['board']['cursor']
    instance, last = previous.split(':')
    worker, new = cursor.split(':')
    if worker != instance or int(new) <= int(last) or not pending or int(new) > pending[-1]['id']:
        raise RuntimeError('unexpected snapshot cursor')
    return cursor


def monitor(p):
    p.client.get(p.grafana + '/api/health').raise_for_status()
    p.client.get(p.console + '/readyz').raise_for_status()
    expr = 'up or on(__name__,job) mb_ops_storage_ready or on(__name__,job) mb_ops_console_ready'
    data = p.client.get(p.prometheus + '/api/v1/query',
                        params={'query': expr}).raise_for_status().json()['data']['result']
    if len(data) != 4 or any(float(item['value'][1]) != 1 for item in data):
        raise RuntimeError('monitoring targets not ready')


def run(p, seconds):
    device = str(uuid4())
    p.post('devices', dict(id=device, label='가상 장치', source='simulation'), 'admin').raise_for_status()
    with connect(p.console.replace('http:', 'ws:') + '/live', origin=p.console, proxy=None,
                 open_timeout=5, close_timeout=3) as ws:
        first = json.loads(ws.recv(timeout=5))['board']
        cursor = first['cursor']
        instance = cursor.split(':')[0]
        started = last = time.monotonic()
        wall = time.time()
        latencies = []
        frames = 0
        pending = None
        max_gap = 0
        print(json.dumps(dict(project=p.name, started=datetime.now(timezone.utc).isoformat(),
                              duration_s=seconds)), flush=True)
        while True:
            elapsed = time.monotonic() - started
            if abs(time.time() - wall - elapsed) > 5:
                raise RuntimeError('wall clock discontinuity')
            if elapsed >= seconds and pending is None:
                break
            if elapsed >= len(latencies) * INTERVAL and pending is None and elapsed < seconds:
                sent = time.monotonic()
                pending = cycle(p, device)
            message = json.loads(ws.recv(timeout=5))
            now = time.monotonic()
            max_gap = max(max_gap, now - last)
            last = now
            frames += 1
            if max_gap > 5 or message['type'] not in ('snapshot', 'current'):
                raise RuntimeError('live stream interrupted')
            board = message.get('board')
            cursor = cursor_for(message, cursor, pending)
            if pending is not None:
                if now - sent > 5:
                    raise RuntimeError('missing confirmation')
                if board and cursor == instance + ':' + str(pending[-1]['id']):
                    verify(board, pending, len(latencies) + 1)
                    pending = None
                    latencies.append(now - sent)
                    if len(latencies) == 1 or len(latencies) % 120 == 0:
                        print(json.dumps(dict(cycles=len(latencies), frames=frames)), flush=True)
                    if now - started >= INTERVAL:
                        monitor(p)
        if len(latencies) != math.ceil(seconds / INTERVAL):
            raise RuntimeError('incomplete cycles')
        monitor(p)
        return dict(seconds=round(elapsed, 2), cycles=len(latencies), frames=frames,
                    max_gap_s=round(max_gap, 3), full_duration=seconds >= DURATION,
                    cycle_p95_ms=round(1000 * sorted(latencies)[math.ceil(.95 * len(latencies)) - 1], 1))


def stop(signum, frame):
    raise SystemExit(128 + signum)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=DURATION)
    args = parser.parse_args()
    if args.seconds < INTERVAL or args.seconds % INTERVAL:
        parser.error('duration must be a positive multiple of 30 seconds')
    signal.signal(signal.SIGTERM, stop)
    with disposable() as project:
        project.start()
        result = run(project, args.seconds)
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()

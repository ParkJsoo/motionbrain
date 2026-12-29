"""Read a fixed API history prefix, then inspect a local journal without holding a lock over HTTP."""
import argparse
import json
import os
from pathlib import Path
from uuid import UUID

import httpx

from learning.action_execution import KNOWN_TERMINAL, SCHEMA, canonical_request, checked_record
from learning.action_journal import journal_snapshot, resolution_valid, validate_row


def history(client, job_id):
    job = client.get(f'/v1/jobs/{job_id}').raise_for_status().json()
    if job['id'] != str(job_id) or job['source'] != 'recording':
        raise ValueError('recorded jobs only')
    version, cursor, commands = 0, 0, []
    while version < job['version']:
        page = client.get('/v1/events', params=dict(job_id=str(job_id), after=cursor,
                                                    limit=200)).raise_for_status().json()
        if not page:
            raise ValueError('missing events')
        for event in page:
            if (event['job_id'] != job['id'] or event['version'] != version + 1
                    or event['id'] <= cursor):
                raise ValueError('inconsistent history')
            version, cursor = event['version'], event['id']
            if event['kind'] == 'command':
                commands.append(event)
            if version == job['version']:
                break
    if not commands:
        raise ValueError('no commands to compare')
    return version, commands


def compare(path, commands):
    with journal_snapshot(path) as (rows, resolutions, exists):
        if not exists:
            raise FileNotFoundError('missing journal')
    lookup = {row['commandId']: row for row in rows}
    results = []
    for event in commands:
        payload = event['payload']
        cid = payload['command_id']
        row = lookup.get(cid)
        item = dict(event=event['id'], expected=payload['phase'], actual=None,
                    status='missing', resolutionVerified=False)
        if row is not None:
            request = validate_row(row)
            phase, result = row['phase'], row['result']
            if phase in ('known_terminal', 'not_sent', 'outcome_unknown'):
                if (result['schemaVersion'] != SCHEMA or result['commandId'] != cid
                        or result['executionState'] != phase):
                    raise ValueError('inconsistent result')
            if phase == 'known_terminal':
                action = result['action']
                if canonical_request(action['request']) != request:
                    raise ValueError('inconsistent terminal request')
                record = checked_record(action['record'], request)
                if record['state'] not in KNOWN_TERMINAL:
                    raise ValueError('missing terminal record')
            if cid in resolutions:
                if phase != 'outcome_unknown' or not resolution_valid(row, resolutions[cid]):
                    raise ValueError('invalid resolution')
                item['resolutionVerified'] = True
            item.update(actual=phase, status='matched' if phase == payload['phase'] else 'different')
        results.append(item)
    return results


def report(client, job_id, path):
    version, commands = history(client, job_id)
    results = compare(path, commands)
    return dict(version=version, commands=len(results), items=results,
                matched=sum(i['status'] == 'matched' for i in results),
                readOnly=True, hardwareCalls=0, controlEligible=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('job_id', type=UUID)
    parser.add_argument('journal', type=Path)
    parser.add_argument('--actor', default='viewer')
    args = parser.parse_args()
    try:
        users = json.loads((Path(os.environ['OPS_SECRETS']) / 'actors.json').read_text())
        actor = users[args.actor]
        if actor['role'] != 'viewer':
            raise ValueError('viewer required')
        port = int(os.environ.get('OPS_PORT', '18475'))
        with httpx.Client(base_url=f'http://127.0.0.1:{port}', trust_env=False, timeout=5,
                          headers={'Authorization': 'Bearer ' + actor['token']}) as client:
            result = report(client, args.job_id, args.journal)
    except Exception as exc:
        # Never include credentials, raw controller data or private paths in diagnostics.
        parser.exit(2, f'대조를 완료하지 못했습니다 ({type(exc).__name__}).\n')
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['commands'] == result['matched'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

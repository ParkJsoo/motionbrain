"""등록된 V2 정지 부팅에서만 HTTP와 MBR1 상태 조회를 교대로 측정한다."""
import argparse
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3
import sys
import time

if __name__ == '__main__' and not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from learning.action_execution import output_snapshot_cursor
from learning.action_journal import ResolutionReader, digest, journal_snapshot
from learning.controller_latency import deadline
from learning.m3_maintenance import _idle, _require, _uptime
from learning.m3_sequence_maintenance import _idle_capability, _review
from learning.v2_read_stream import BUDGET, ReadStream, check_owners
from tools.manage_action_journal import private_existing


def _stationary(reader, boot, cursor, count):
    start = time.monotonic()
    cap = reader.capability()
    _idle_capability(cap, boot, count)
    first = _idle(reader.output_status(), boot, cursor)
    check_owners(reader.idle_owners(), boot)
    ring = reader.outputs()
    _require(ring['bootId'] == boot and output_snapshot_cursor(ring) == cursor, 'output_changed')
    last = _idle(reader.output_status(), boot, cursor)
    elapsed = time.monotonic()-start
    _require(elapsed <= 4, 'idle_check_expired')
    _uptime(first, last, elapsed)
    return digest([cap, ring]), digest(cap), last


def compare(reader, stream, cursor, count, rounds):
    """첫 연결 시간을 포함한다. 불일치·지연 시 중단하고 미시작 건을 남긴다."""
    _require(type(rounds) is int and 1 <= rounds <= 40, 'invalid_round_count')
    report = dict(completed=False, executionAuthorized=False, trainingEligible=False,
                  motorRequests=0, plannedPerTransport=rounds, samples=[])
    rows = report['samples']
    try:
        baseline, expected, first = _stationary(reader, stream.boot, cursor, count)
        started = time.monotonic()
        for index in range(rounds):
            order = ('http', 'stream') if index % 2 == 0 else ('stream', 'http')
            for name in order:
                row = dict(transport=name, round=index+1, accepted=False)
                rows.append(row)
                start = time.monotonic()
                try:
                    if name == 'http':
                        with deadline(BUDGET):
                            value = reader._port.reader.capability()
                    else:
                        value = stream.status()
                    _require(digest(value) == expected, 'capability_changed')
                    _require(time.monotonic()-start < BUDGET, 'read_expired')
                    row['accepted'] = True
                finally:
                    row['elapsedMs'] = (time.monotonic()-start)*1000
                time.sleep(.05)
        final, _, last = _stationary(reader, stream.boot, cursor, count)
        _require(final == baseline and first < last and time.monotonic()-started <= 22, 'idle_state_changed')
        report['completed'] = True
    except Exception as exc:
        report['failure'] = type(exc).__name__
    finally:
        stream.close()
    for name in ('http', 'stream'):
        group = [r for r in rows if r['transport'] == name]
        values = sorted(r['elapsedMs'] for r in group if r['accepted'])
        report[name] = dict(started=len(group), accepted=len(values), notStarted=rounds-len(group),
                            p95AcceptedMs=values[math.ceil(.95*len(values))-1] if values else None)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller-url', required=True)
    parser.add_argument('--journal', type=Path, required=True)
    parser.add_argument('--rounds', type=int, required=True)
    args = parser.parse_args(argv)
    path = private_existing(args.journal)
    with journal_snapshot(path) as (rows, resolutions, _), closing(
            sqlite3.connect(path.as_uri()+'?mode=ro', uri=True)) as db:
        boot, = db.execute('SELECT boot_id FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
        _, cursor, ordinal = _review(db, rows, resolutions, boot)
        report = compare(ResolutionReader(args.controller_url), ReadStream(args.controller_url, boot),
                         cursor, ordinal-1, args.rounds)
    print(json.dumps(report, allow_nan=False))
    return int(not report['completed'])


if __name__ == '__main__':
    raise SystemExit(main())

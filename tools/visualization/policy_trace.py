#!/usr/bin/env python3
"""기존 양안 정책 기록을 읽어 RViz용 스냅샷을 저장한다."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from learning.policy_visualization import PolicyTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--follow', action='store_true', help='현재 호스트에서 실행 중인 수집 기록을 추종')
    args = parser.parse_args()
    output = args.output.resolve()
    if not output.is_relative_to(ROOT / '.local'):
        parser.error('표시 산출물은 .local 아래에 저장해야 합니다')
    output.mkdir(parents=True, exist_ok=True)
    trace = PolicyTrace(args.source)
    host_boot = None
    if args.follow:
        from learning.mac_clock_bridge import MacHostClock
        host_boot = MacHostClock.boot()
    stopped = False

    def stop(signum, frame):
        nonlocal stopped
        stopped = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    target = output / 'policy-snapshot.json'
    pending = output / f'.policy-snapshot-{os.getpid()}.tmp'
    try:
        while not stopped:
            if args.follow:
                clock_path = args.source / 'external-stream/host-ingress/clock-before.json'
                if not clock_path.exists():
                    time.sleep(.2)
                    continue
                clock = json.loads(clock_path.read_bytes())
                if clock.get('hostBootId') != host_boot or clock.get('hostClockId') != args.source.name:
                    raise ValueError('live_trace_host_clock_mismatch')
            snapshot = trace.snapshot(mode='live' if args.follow else 'replay',
                                      source_now=time.monotonic(), unix_now=time.time())
            pending.write_text(json.dumps(snapshot, ensure_ascii=False, allow_nan=False) + '\n')
            os.replace(pending, target)
            if not args.follow:
                print(json.dumps(dict(snapshot=str(target), state=snapshot['state'],
                                      observations=len(trace.decisions.rows), commands=len(snapshot['commands']))))
                return 0
            time.sleep(.2)
    finally:
        pending.unlink(missing_ok=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

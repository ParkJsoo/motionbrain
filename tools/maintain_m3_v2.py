#!/usr/bin/env python3
"""기본은 이력 대조만 한다. --append는 새 V2 부팅의 정지 근거만 별도 추가한다."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.action_journal import BoundedActionJournal, ResolutionReader, journal_snapshot
from learning.m3_sequence_maintenance import append_maintenance, load_prior, verify_prior
from tools.manage_action_journal import private_existing


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--journal', type=Path, required=True)
    parser.add_argument('--prior', type=Path, required=True)
    parser.add_argument('--post-sha256', required=True)
    parser.add_argument('--controller-url')
    parser.add_argument('--motor-disconnected', action='store_true')
    parser.add_argument('--devices-connected', action='store_true')
    parser.add_argument('--append', action='store_true')
    args = parser.parse_args(argv)
    if args.append != bool(args.controller_url) or (args.append and not (
            args.motor_disconnected and args.devices_connected)):
        parser.error('정비 추가에는 --append --controller-url --motor-disconnected --devices-connected가 필요합니다.')
    path = private_existing(args.journal)
    for name in ('post-rise-idle.json', 'events.json'):
        private_existing(args.prior / name)
    prior = load_prior(args.prior, args.post_sha256)
    if not args.append:
        with journal_snapshot(path) as (rows, resolutions, _):
            verify_prior(rows, resolutions, prior)
            result = dict(commandCount=len(rows), priorVerified=True, hardwareCalls=0,
                          executionAuthorized=False, journalChanged=False)
    else:
        journal = BoundedActionJournal(path, 10000)
        try:
            result = append_maintenance(journal, prior, ResolutionReader(args.controller_url),
                                        motor_disconnected=args.motor_disconnected,
                                        devices_connected=args.devices_connected)
        finally:
            journal.close()
    print(json.dumps(result))


if __name__ == '__main__':
    main()

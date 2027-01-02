#!/usr/bin/env python3
"""기본은 이력 대조만 한다. --append는 새 V2 부팅의 정지 근거만 별도 추가한다.
MBR1 취소와 HTTP v2 조회 실패 취소는 --stream-capture, --stream-evidence,
--stream-bindings-sha256으로 원본까지 확인한다.
HTTP 시각 취소(known_terminal)와 구형 HTTP 취소는 기존 append_maintenance의 cancelled_before로
재부팅 전 GET 증거를 대조한다. 미결 M5 잠금과 무출력 M4 잠금은 각각 locked_before, m4_before를 쓴다."""
import argparse
import json
from pathlib import Path
import sqlite3
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.action_journal import BoundedActionJournal, ResolutionReader, journal_snapshot
from learning.m3_sequence_maintenance import _manual_history, _review, append_maintenance, load_prior, verify_prior
from tools.manage_action_journal import private_existing


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--journal', type=Path, required=True)
    parser.add_argument('--prior', type=Path, required=True)
    parser.add_argument('--post-sha256', required=True)
    parser.add_argument('--controller-url')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--motor-disconnected', action='store_true')
    mode.add_argument('--powered-idle-boot', help='현장 감독 중 이미 정상 기동한 새 V2 부팅 ID')
    parser.add_argument('--attended', action='store_true')
    parser.add_argument('--devices-connected', action='store_true')
    parser.add_argument('--append', action='store_true')
    parser.add_argument('--stream-capture', type=Path)
    parser.add_argument('--stream-evidence', type=Path)
    parser.add_argument('--stream-bindings-sha256')
    args = parser.parse_args(argv)
    stream = args.stream_capture, args.stream_evidence, args.stream_bindings_sha256
    if any(v is not None for v in stream):
        if not all(stream) or not args.append or not args.motor_disconnected:
            parser.error('MBR1 취소와 HTTP v2 조회 실패 취소는 원본·정비 폴더와 바인딩 해시를 모두 지정한 분리 정비만 가능합니다.')
    else:
        stream = None
    powered = args.powered_idle_boot is not None
    if (args.append != bool(args.controller_url) or powered != args.attended or powered and not args.append
            or args.append and not (args.devices_connected and (args.motor_disconnected or powered))):
        parser.error('정비에는 --append --controller-url --devices-connected와 '
                     '--motor-disconnected 또는 --powered-idle-boot ID --attended가 필요합니다.')
    path = private_existing(args.journal)
    for name in ('post-rise-idle.json', 'events.json'):
        private_existing(args.prior / name)
    prior = load_prior(args.prior, args.post_sha256)
    if not args.append:
        with journal_snapshot(path) as (rows, resolutions, _):
            db = sqlite3.connect(path.resolve().as_uri()+'?mode=ro', uri=True)
            try:
                exists = db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='m3_sequence_maintenance'").fetchone()
                last = exists and db.execute('SELECT boot_id, proof_json FROM m3_sequence_maintenance ORDER BY rowid DESC LIMIT 1').fetchone()
                proof = json.loads(last[1]) if last else {}
                locked, cancellations = proof.get('lockedBefore'), proof.get('cancelledHistory')
                checkpoints = _manual_history(db)
                m4 = proof.get('m4LockedBefore')
                if locked is not None or checkpoints or cancellations or m4 is not None:
                    _review(db, rows, resolutions, last[0], restarting=True)
                verify_prior(rows, resolutions, prior, locked_before=locked, checkpoints=checkpoints,
                             cancelled_history=cancellations, m4_before=m4)
            finally:
                db.close()
            result = dict(commandCount=len(rows), priorVerified=True, hardwareCalls=0,
                          executionAuthorized=False, journalChanged=False)
    else:
        journal = BoundedActionJournal(path, 10000)
        try:
            result = append_maintenance(journal, prior, ResolutionReader(args.controller_url),
                                        motor_disconnected=args.motor_disconnected,
                                        devices_connected=args.devices_connected,
                                        powered_idle_boot=args.powered_idle_boot, attended=args.attended,
                                        stream_evidence=stream)
        finally:
            journal.close()
    print(json.dumps(result))


if __name__ == '__main__':
    main()

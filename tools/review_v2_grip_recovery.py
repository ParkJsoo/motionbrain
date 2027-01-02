"""취소된 부분 열기 계획과 V2 원장, 선택한 양안 판독을 읽기 전용으로 대조한다."""
import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

from learning.action_journal import journal_snapshot
from learning.artifacts import _decode_json
from learning.v2_grip_recovery import review
from tools.manage_action_journal import private_existing


def replay(journal, cancelled_plan, *, before=None, release=None):
    with journal_snapshot(journal) as (rows, resolutions, exists):
        if not exists:
            raise ValueError('missing_journal')
        with closing(sqlite3.connect(journal.resolve().as_uri()+'?mode=ro', uri=True)) as db:
            return review(db, rows, resolutions, cancelled_plan, before=before, release=release)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--journal', type=Path, required=True)
    parser.add_argument('--cancelled-plan', type=Path, required=True)
    parser.add_argument('--before', type=Path, help='수동 조작 뒤 원본을 대조한 정지 관측')
    parser.add_argument('--release', type=Path, help='별도 정상 열기의 출력·감시·정지 근거')
    args = parser.parse_args()
    if args.release and not args.before:
        parser.error('--release requires --before')

    def read(path):
        return _decode_json(private_existing(path).read_bytes()) if path else None

    report = replay(private_existing(args.journal), read(args.cancelled_plan),
                    before=read(args.before), release=read(args.release))
    print(json.dumps(report, allow_nan=False))
    return 0 if report['recoveryVerified'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""V2 접근 종단과 단독 닫기 직전의 동일한 영상 조건을 대조한다. 출력 권한 없음."""
import argparse
import json
from pathlib import Path
import sqlite3
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.artifacts import StorageError
from learning.close_transition_replay import replay_close_transition


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help='plan.json과 양안 원본을 담은 단일 촬영 폴더')
    parser.add_argument('--journal', type=Path, help='실행 시 사용한 호스트 원장')
    parser.add_argument('--before', type=Path, help='해당 촬영 전 IDLE 조회')
    parser.add_argument('--after', type=Path, help='해당 촬영 후 DISARM 및 IDLE 조회')
    args = parser.parse_args(argv)
    try:
        result = replay_close_transition(args.capture, journal=args.journal, before=args.before, after=args.after)
    except (ValueError, OSError, TypeError, KeyError, IndexError, AttributeError, OverflowError,
            StorageError, sqlite3.Error):
        parser.error('동일 회차의 계획·원본·시각·명령·출력 근거를 확인할 수 없습니다.')
    print(json.dumps(result, allow_nan=False, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

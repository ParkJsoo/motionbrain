#!/usr/bin/env python3
"""정지 관측과 같은 에피소드의 명령 이력으로 단발 행동 후보를 재생한다.

입력 JSON의 rows는 원본이 검증된 두 관측이며 history에는 이번 에피소드의
모든 시도가 들어간다. startCandidates로 처음부터 지원할 후보를 고정한다.
이 CLI는 카메라나 제어기에 연결하지 않는다.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from learning.artifacts import _decode_json
from learning.stationary_pick_policy import DEFAULT_START, propose_stationary_pick


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path, help='rows와 history가 있는 에피소드 입력 JSON')
    args = parser.parse_args(argv)
    episode = _decode_json(args.episode.read_bytes())
    if not isinstance(episode, dict) or 'rows' not in episode or 'history' not in episode:
        parser.error('rows와 history가 필요합니다')
    proposal = propose_stationary_pick(
        episode['rows'], episode['history'], enabled=True,
        start_candidates=episode.get('startCandidates', DEFAULT_START),
    )
    print(json.dumps(proposal, ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""검증된 무하중 M4 계측 폴더별로 한 행을 만들고 목표각 오차를 개발용으로 학습한다."""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from learning.artifacts import ArtifactStore, StorageError
from learning.device_adapter import DeviceReadError
from learning.shoulder_error import read_leg, return_errors, train


def collect(folders):
    rows, excluded = [], []
    for folder in folders:
        try:
            row = read_leg(folder)
        except (ValueError, TypeError, KeyError, IndexError, AttributeError, StorageError, OSError, DeviceReadError) as exc:
            excluded.append(dict(folder=str(folder), reason=str(exc)))
            continue
        rows.append(row)
    # 서로 다른 측정 조건 또는 중복 동작은 학습 단계에서 거부한다.
    return dict(rows=rows, excluded=excluded, returnErrors=return_errors(rows), controlEligible=False)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    args = parser.parse_args(argv)
    local = ROOT/'.local'
    if not all(p.resolve().is_relative_to(local) for p in [*args.folders, args.output_dir]):
        parser.error('자료와 결과는 저장소 .local 아래여야 합니다.')
    folders = []
    for path in args.folders:
        # 각 회차의 순번 디렉터리만 읽는다. 완료되지 않은 회차도 제외 사유를 남긴다.
        if path.is_dir() and not (path/'measurement.json').exists():
            children = [p for p in path.iterdir() if p.name.isdecimal() and p.is_dir() and not p.is_symlink()]
            if children:
                folders.extend(sorted(children, key=lambda p: int(p.name)))
                continue
        folders.append(path)
    data = collect(folders)
    store = ArtifactStore(args.output_dir)
    store.write_json('samples.json', data)
    if not data['rows']:
        print('검증된 무하중 동작이 없습니다.', file=sys.stderr)
        return 2
    report = train(data['rows'])
    store.write_json('development.json', report)
    print(json.dumps(dict(n=report['n'], excluded=len(data['excluded']),
                          evaluationRows=report['evaluationRows'], controlEligible=False)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

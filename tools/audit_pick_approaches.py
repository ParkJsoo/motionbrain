#!/usr/bin/env python3
"""저장된 양안 접근 세션의 출력·취소와 감독 종료 기록을 대조한다."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from learning.artifacts import _decode_json
from learning.pick_approach_audit import audit_session, audit_ten, policy_and_catalog, policy_digest, summarize
from tools.run_dual_view_policy import execution_profiles


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--policy-plan', type=Path, help='촬영 전 실행 계획에서 정책과 고정 설정의 해시만 계산')
    mode.add_argument('--live', type=Path, action='append', help='기존 end.json 및 capture 폴더가 있는 기록 경로')
    mode.add_argument('--table-session', type=Path, help='V2 탁상 한 세션의 명령부터 들기 전 판정까지 대조')
    mode.add_argument('--registration', type=Path, help='사전에 고정한 회차 등록 파일')
    parser.add_argument('--registration-sha256')
    parser.add_argument('--attempts', type=Path)
    args = parser.parse_args(argv)
    if not args.registration and (args.registration_sha256 is not None or args.attempts is not None):
        parser.error('회차 옵션은 --registration과 함께 사용하세요.')
    if args.table_session:
        from learning.table_cycle_audit import audit_table_session
        try:
            report = audit_table_session(args.table_session)
        except (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError):
            parser.error('탁상 기록의 형식이나 세션·명령·관측 연결을 확인할 수 없습니다.')
    elif args.policy_plan:
        plan = _decode_json(args.policy_plan.read_bytes())
        policy_and_catalog(plan, execution_profiles)
        report = dict(policySha256=policy_digest(plan), controlEligible=False)
    elif args.live:
        sessions = [audit_session(path, execution_profiles) for path in args.live]
        report = dict(summarize(sessions), evidence=sessions)
    else:
        if not args.registration_sha256 or not args.attempts:
            parser.error('등록 원본 해시와 시도 목록을 모두 지정하세요.')
        report = audit_ten(args.registration.read_bytes(), args.registration_sha256,
                           _decode_json(args.attempts.read_bytes()), execution_profiles)
    print(json.dumps(report, allow_nan=False, sort_keys=True))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

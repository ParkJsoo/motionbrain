#!/usr/bin/env python3
"""정지 양안 원본에서 일반 접근과 기존 판단을 비교한다. 장치 호출이나 명령 발행은 없다."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from learning.action_journal import journal_snapshot
from learning.approach_selection import general_approach, prepare_approach
from learning.artifacts import ArtifactStore, _decode_json
from learning.close_gate import stationary
from learning.close_transition_replay import _capture
from learning.dual_view_capture import load_policy, verified
from learning.dual_view_policy import DispatchObservationExpired, VisualControl, stable_sequence_pair, usable
from learning.perception_replay import images, require
from tools.run_dual_view_policy import execution_profiles, live_catalog


def _local_path(path, local):
    absolute = path.absolute()
    return (local in absolute.parents and absolute == path.resolve()
            and path.stat().st_dev == ROOT.stat().st_dev)


def local_inputs(folder, expected, local):
    """외장 보존 세션·링크·다른 세션 참조를 열기 전에 거부한다."""
    require(_local_path(folder, local) and folder.is_dir(), 'local_session_required')
    for entry in folder.rglob('*'):
        require(not entry.is_symlink() and entry.stat().st_dev == ROOT.stat().st_dev, 'linked_capture')
    plan = _decode_json(verified(folder/'plan.json', expected))
    require(plan.get('captureStorage') == 'local' and not plan.get('preemptiveReferences') and 'motionReferences' not in plan and 'referenceCollection' not in plan
            and not any(k in plan for k in ('forearmApproachObserver', 'tableGrip', 'gripperSerial')),
            'local_observation_required')
    model = Path(plan['responsePolicy']['artifact']).absolute()
    require(_local_path(model, local) and model.is_file(), 'local_response_required')


def compare_window(first, last, control, catalog):
    """관측 당시 시각으로만 재생한다. 과거 영상으로 현재의 전송을 허가하지 않는다."""
    boundary, now = last['candidateVerifiedOffAt'], last['decidedAt']
    if (not all(stationary(r) and usable(r, boundary, r['decidedAt'], control.age, control.skew)
                for r in (first, last)) or first['decidedAt'] >= now
            or first['eligibleActions'] != last['eligibleActions']):
        return 'unverified_observations'
    pairs = control.admission(dict(last, previousPair=first), boundary)
    if not pairs or not stable_sequence_pair(catalog, *pairs):
        return 'unstable_pair'
    if last['action'] == 'hold':
        return last['reason']
    try:
        control.require_dispatch_reserve(last, now)
    except DispatchObservationExpired:
        return 'insufficient_reserve'
    return last['action']


def compare(folder, hashes, history, *, references=None, round_trips=None, collection=False):
    plan, original, rows, actions, bindings, closing = _capture(folder, None, None, None, expected=hashes)
    require(not actions and not closing, 'stationary_approach_required')
    if references is None and round_trips is None and not collection:
        candidate = general_approach(plan, history)
    else:
        candidate = prepare_approach(plan, history, references=references,
                                     round_trips=round_trips, collection=collection)
    original_menu = live_catalog(plan, execution_profiles(plan), policy=original)
    policy = load_policy(candidate)
    catalog = live_catalog(candidate, execution_profiles(candidate), policy=policy)
    require(not any(c.get('violations') for c in catalog.review().values()), 'invalid_approach_output')
    control = VisualControl(lambda: None, plan['maxAge'], plan['maxSkew'],
                            dispatch_reserve=plan['minDispatchVisualReserve'], clock=lambda: now)
    previous, seen = None, set()
    recorded, proposed, windows, effective = Counter(), Counter(), Counter(), Counter()
    reasons = Counter()
    for row in rows:
        side, near, fingerprints = images(folder, plan, bindings, row)
        require(seen.isdisjoint(fingerprints.values()), 'reused_image')
        seen.update(fingerprints.values())
        menu = row['eligibleActions']
        expected = (set(original_menu.eligible_at(row['candidateShoulderDeg']))
                    if 'candidateShoulderDeg' in row else set(original.labels) - original.excluded)
        require(type(menu) is list and len(set(menu)) == len(menu) and set(menu) == expected,
                'invalid_approach_menu')
        saved = original.predict(side, near, eligible=menu)
        require(all(saved[k] == row[k] for k in ('features', 'reason')) and saved['action'] == row['modelAction'],
                'recorded_approach_changed')
        recorded[row['modelAction']] += 1
        effective[row['action']] += 1
        # 보정 관측의 특징을 일반 접근에 주입하지 않는다. 두 원본을 다시 판독한다.
        eligible = [k for k in menu if k not in catalog.excluded]
        extra = {}
        if references is not None:
            extra['motion_pose'] = dict(session=folder.name, angle=row.get('candidateShoulderDeg'))
        vote = policy.predict(side, near, eligible=eligible, **extra)
        reasons[vote['reason']] += 1
        now = row['decidedAt']
        current = dict(row, **vote, eligibleActions=eligible, modelAction=vote['action'])
        proposed[vote['action']] += 1
        if previous is not None:
            windows[compare_window(previous, current, control, catalog)] += 1
        previous = current
    report = dict(sourceHashes=hashes, observationPairs=len(rows), recordedVotes=dict(recorded),
                  recordedActions=dict(effective), excluded=sorted(catalog.excluded), approachVotes=dict(proposed),
                  adjacentWindows=dict(windows), controlEligible=False, trainingEligible=False)
    report['decisionReasons'] = dict(reasons)
    if references is not None:
        report['motionValidation'] = policy.motion.predictor.evaluate()
    return candidate, report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture', type=Path, required=True)
    parser.add_argument('--plan-sha256', required=True)
    parser.add_argument('--decisions-sha256', required=True)
    parser.add_argument('--output', type=Path, help='비공개 새 폴더에 일반 접근 계획과 비교 결과 보존')
    parser.add_argument('--motion-references', type=Path, help='현재 시간표로 비교할 비공개 정착 전이 목록')
    parser.add_argument('--references-sha256')
    parser.add_argument('--prepare-collection', action='store_true', help='별도 기준 시험 계획만 생성한다')
    args = parser.parse_args(argv)
    local = ROOT/'.local'
    if bool(args.motion_references) != bool(args.references_sha256):
        parser.error('참조 목록과 SHA-256을 함께 지정하세요.')
    manifest = {}
    if args.motion_references:
        require(_local_path(args.motion_references, local), 'local_references_required')
        manifest = _decode_json(verified(args.motion_references, args.references_sha256))
        require(isinstance(manifest, dict) and manifest and set(manifest) <= {
            'motionReferences', 'preemptiveReferences'} and all(type(v) is list for v in manifest.values())
            and ('motionReferences' in manifest) != args.prepare_collection, 'invalid_motion_references')
    if args.output:
        parent = args.output.absolute().parent
        if (args.output.name in ('', '.', '..') or parent.resolve() != parent
                or not parent.is_relative_to(local) or not parent.is_dir()
                or parent.stat().st_dev != ROOT.stat().st_dev):
            parser.error('저장소 .local 아래의 기존 폴더에 새 출력 경로를 지정하세요.')
    hashes = {'plan.json': args.plan_sha256, 'decisions.jsonl': args.decisions_sha256}
    local_inputs(args.capture, args.plan_sha256, local)
    journal = local/'dual-view-actions.sqlite'
    require(_local_path(journal, local) and _local_path(Path(str(journal)+'.lock'), local), 'local_journal_required')
    with journal_snapshot(journal) as (history, _, exists):
        require(exists and history, 'journal_missing')
    candidate, report = compare(args.capture, hashes, history, references=manifest.get('motionReferences'),
                                round_trips=manifest.get('preemptiveReferences'), collection=args.prepare_collection)
    if args.output:
        out = ArtifactStore(args.output)
        report['approachPlanSha256'] = out.write_json('approach.json', candidate)['sha256']
        out.write_json('comparison.json', report)
    print(json.dumps(report, ensure_ascii=False))


if __name__ == '__main__':
    main()

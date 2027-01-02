"""저장된 V2 촬영 하나의 마지막 접근 판단 또는 단독 닫기 제출 직전을 원본에서 재판독한다."""
from pathlib import Path

from learning.action_execution import SEQUENCE_V2
from learning.action_journal import journal_snapshot
from learning.artifacts import _decode_json
from learning.close_transition import assess_close_window
from learning.close_transition_evidence import verify_outputs
from learning.dual_view_capture import load_policy
from learning.perception_replay import images, key, read, require
from learning.postclose_cycle import M4_SETTLE_SECONDS
from learning.table_cycle_audit import _frames
from learning.table_grip import CLOSE, TableGripPolicy
from learning.sequence_approach import SequenceApproachPolicy
from learning.visual_servo import VisualServo


def _window(rows, actions, closing):
    # 접근은 끝 두 판단만 사용한다. 마지막 보류를 건너뛰어 과거의 좋은 창을 찾지 않는다.
    if not actions:
        return rows[-2:], rows[-1]['decidedAt'], None
    last = actions[-1]
    if closing:
        require(len(actions) == 1 and last['actionLabel'] == CLOSE, 'single_close_required')
        selected = [r for r in rows if list(key(r)) in last['admissionPairs']]
        require(len(selected) == 2 and [list(key(r)) for r in selected] == last['admissionPairs']
                and key(selected[1]['previousPair']) == key(selected[0])
                and all(r['candidateVerifiedOffAt'] == last['offConfirmedAt'] for r in selected),
                'close_admission_changed')
        return selected, last['action']['startHostBounds']['earliest'], None
    require(all(a['actionLabel'] != CLOSE and a['action']['record']['state'] == 'completed'
                and not a.get('cancelAttempted') for a in actions), 'approach_not_completed')
    off = last['action']['outputOffHostBounds']['latest']
    require(all(r['candidateVerifiedOffAt'] > off for r in rows[-2:]), 'missing_final_off_pair')
    delay = M4_SETTLE_SECONDS if last['action']['request']['motor'] == 4 else .6
    return rows[-2:], rows[-1]['decidedAt'], off + delay


def replay_close_transition(folder, *, journal=None, before=None, after=None):
    """구동 기록은 동일 부팅의 전후 정지 조회와 읽기 전용 원장을 함께 요구한다."""
    folder = Path(folder)
    plan = read(folder/'plan.json')
    require(plan['controllerProfile'] == SEQUENCE_V2 and not any(
        k in plan for k in ('phase1M3Pilot', 'm3Agreement', 'lateralOnlyTrial')), 'unsupported_profile')
    policy = load_policy(plan)
    closing = type(policy) is TableGripPolicy and policy.label == CLOSE
    require(closing or type(policy) in (SequenceApproachPolicy, VisualServo), 'unsupported_policy')
    rows = [_decode_json(line) for line in (folder/'decisions.jsonl').read_bytes().splitlines()]
    require(len(rows) >= 2, 'insufficient_observations')
    _frames(rows, folder.name, plan['gripperBootId'])
    log = folder/'actions.jsonl'
    actions = []
    if log.exists():
        actions = [_decode_json(line) for line in log.read_bytes().splitlines()]
        require(actions and all(p is not None for p in (journal, before, after)), 'execution_evidence_required')
        with journal_snapshot(journal) as (records, _, exists):
            require(exists, 'journal_missing')
            verify_outputs(plan, rows, actions, {r['commandId']: r for r in records}, read(before), read(after))
    else:
        require(all(p is None for p in (journal, before, after)) and
                all(not r.get('activeCommandId') and not r.get('closeCommandId') for r in rows),
                'missing_action_log')
    selected, decision_at, settled_after = _window(rows, actions, closing)
    bindings = {}
    for path in folder.glob('gripper*/capture-*/source-binding.json'):
        binding = read(path)
        frame = binding['record']['frame']['frameId']
        require(frame not in bindings, 'duplicate_binding')
        bindings[frame] = path.parent, binding

    image_pairs, sources = [], []
    for row in selected:
        side, near, hashes = images(folder, plan, bindings, row)
        sources.append(hashes)
        image_pairs.append((side, near))
    require(all(sources[0][k] != sources[1][k] for k in ('side', 'near')), 'duplicate_image')
    report = assess_close_window(policy, selected, image_pairs, decision_at=decision_at,
                                 max_age=plan['maxAge'], max_skew=plan['maxSkew'],
                                 dispatch_reserve=plan['minDispatchVisualReserve'], settled_after=settled_after)
    # 취소·완료는 사후 사실이다. 사전 형상 판정에 넣거나 다음 명령을 만들지 않는다.
    report.update(source='observation' if not actions else 'close' if closing else 'approach',
                  commandCount=len(actions), terminal=actions[-1]['action']['record']['state'] if actions else None,
                  decisionRows=[rows.index(r)+1 for r in selected],
                  approachToCloseVerified=False)
    return report

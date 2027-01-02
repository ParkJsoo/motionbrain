"""고정한 V2 촬영·원장 사본에서 접근 예측용 전후 쌍만 읽는다. 구동 권한은 없다."""
from hashlib import sha256
from pathlib import Path
import re

from learning.action_execution import FIELDS, SEQUENCE_V2, finite
from learning.action_journal import digest
from learning.approach_feedback import PULSES, _settled_windows, replay_feedback
from learning.artifacts import _decode_json
from learning.close_gate import stationary
from learning.close_transition_replay import _capture
from learning.dual_view_capture import load_policy, verified
from learning.dual_view_policy import stable_sequence_pair, timely_motion_feedback
from learning.joint_timing import PREEMPTIVE_PROFILE, check_joint_timing
from learning.perception_replay import images, key, require
from learning.postclose_cycle import M4_MIN_DELTA
from learning.shoulder_route_data import idle_angle


_PRIVATE = Path(__file__).resolve().parents[1]/'.local'
_COMMAND = FIELDS - {'commandId', 'bootId'}


def context_key(plan, label, angle):
    """후보를 올린 첫 OFF 각도를 반올림하지 않는다. 사후 각도와 실제 출력은 쓰지 않는다."""
    timings = check_joint_timing(plan, plan['profiles'])
    require(label in timings and finite(angle) and 0 < angle < 360, 'motion_pose_required')
    selection = plan.get('approachSelection', {})
    calibration = digest(plan.get('preemptiveReferences', [])) if plan['jointTiming'] == PREEMPTIVE_PROFILE else None
    return digest(dict(external=plan['external'], scene=plan['scene'], camera=plan['gripperBootId'],
                       policy=plan['responsePolicy']['sha256'], label=label, angle=float(angle),
                       speed=plan['profiles'][label].get('motorDefaultSpeed'),
                       profile=plan['jointTiming'], timing=timings[label],
                       calibration=calibration, excluded=selection.get('excluded', []),
                       stopAtSideWindow=selection.get('stopAtSideWindow', False),
                       stream=plan.get('v2ReadStream', False), maxAge=plan['maxAge'], maxSkew=plan['maxSkew'],
                       reserve=plan['minDispatchVisualReserve']))


def _local(path, *, folder=False):
    path = Path(path).absolute()
    require(path.is_relative_to(_PRIVATE) and path != _PRIVATE and '..' not in path.parts,
            'private_motion_reference_required')
    device = _PRIVATE.parent.stat().st_dev
    for part in (*reversed(path.parents), path):
        if part.is_relative_to(_PRIVATE):
            require(not part.is_symlink() and part.stat().st_dev == device, 'private_motion_reference_required')
    require(path.is_dir() if folder else path.is_file(), 'private_motion_reference_required')
    return path


def _journal(path, expected):
    # 미반영 WAL이 붙은 운영 원장 대신 해시가 고정된 단일 파일 사본만 허용한다.
    _local(str(path)+'.lock')
    for suffix in ('-wal', '-shm', '-journal'):
        other = Path(str(path)+suffix)
        require(not other.is_symlink() and not other.exists(), 'motion_journal_copy_required')
    checksum = sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda: handle.read(1024*1024), b''):
            checksum.update(chunk)
    require(checksum.hexdigest() == expected, 'motion_journal_changed')


def _observations_only(source):
    # 모형의 입력과 투표를 다시 확인하되 과거의 참조 목록을 따라가지 않는다.
    return load_policy(source, landmarks_only=True)


def _admission_vote(policy, vote, row):
    """예측 전 1순위와 달라도 동일한 원본의 허용 후보·선택 점수·최악 이득을 모두 대조한다."""
    from learning.approach_outcome import _gain
    from learning.sequence_approach import JITTER

    candidates = {v['action']: v for v in policy.stopped_candidates(vote)}
    label = row['action']
    estimate, scores = row.get('motionEstimate'), row.get('predictedGainsPx')
    held = row.get('predictionHolds')
    require(label in candidates and isinstance(estimate, dict) and isinstance(scores, dict)
            and isinstance(held, dict) and scores.keys().isdisjoint(held)
            and scores.keys() | held.keys() == candidates.keys()
            and label in scores and all(finite(v) and v > JITTER for v in scores.values())
            and all(v < scores[label] for k, v in scores.items() if k != label)
            and estimate.get('status') == 'predicted'
            and estimate.get('gainPx') == scores[label] == _gain(policy, candidates[label], estimate),
            'motion_candidate_changed')
    return candidates[label]


def _calibrated_policy(plan, source, policy):
    """이미 검증한 V4 왕복 목록과 동일한 V10 단독 상승 시험만 판독한다."""
    from learning.approach_selection import exclusions
    from learning.sequence_approach import SequenceApproachPolicy
    from learning.v2_stream_maintenance import check_stream_plan

    refs = plan.get('preemptiveReferences')
    require(plan.get('jointTiming') == source.get('jointTiming') == PREEMPTIVE_PROFILE
            and source.get('referenceCollection') is True and 'motionReferences' not in source
            and type(refs) is list and refs and digest(refs) == digest(source.get('preemptiveReferences'))
            and digest(plan['profiles']) == digest(source['profiles'])
            and digest(plan['responsePolicy']) == digest(source['responsePolicy'])
            and type(policy) is SequenceApproachPolicy and policy.motion is None
            and not getattr(policy, 'predictive_approach', False)
            and len(getattr(policy, 'clearance_trials', [])) == len(refs) and policy.clearance_angles
            and policy.excluded == exclusions(plan) == exclusions(source)
            and policy.stop_at_side_window is True
            and policy.timings == check_joint_timing(source, source['profiles'])
            == check_joint_timing(plan, plan['profiles']), 'motion_calibration_changed')
    for item in (plan, source):
        check_stream_plan(item, item['profiles'])
    return policy


def _source(plan, ref, *, calibration=None):
    folder = _local(ref['folder'], folder=True)
    hashes = ref['hashes']
    # _capture가 바인딩을 열기 전에 원본 트리 안의 보관 링크도 차단한다.
    device = folder.stat().st_dev
    for child in folder.rglob('*'):
        require(not child.is_symlink() and child.stat().st_dev == device
                and (child.is_file() or child.is_dir()), 'private_motion_reference_required')
    source = _decode_json(verified(folder/'plan.json', hashes['plan.json']))
    require(not any(k in source for k in ('tableGrip', 'phase1M3Pilot', 'm3Agreement', 'lateralOnlyTrial'))
            and ('referenceCollection' not in source or source['referenceCollection'] is True
                 and 'motionReferences' not in source),
            'unsupported_motion_reference')
    if calibration is not None:
        _calibrated_policy(plan, source, calibration)

        # _capture가 같은 해시로 고정된 계획을 열어도 참조 원본은 재귀 로드하지 않는다.
        def loader(_):
            return calibration
    else:
        loader = _observations_only
        require(source.get('jointTiming') != PREEMPTIVE_PROFILE and 'preemptiveReferences' not in source,
                'unsupported_motion_reference')
    require(source.get('captureStorage') == 'local' and source['controllerProfile'] == SEQUENCE_V2
            and 'gripperSerial' not in source
            and 'gripperSerial' not in plan and source.get('trainingEligible', True) is True
            and all(source[k] == plan[k] for k in ('external', 'scene', 'gripperBootId'))
            and source['responsePolicy']['sha256'] == plan['responsePolicy']['sha256']
            and all(finite(source[k]) and 0 < source[k] <= .69 for k in ('maxAge', 'maxSkew'))
            and finite(source['minDispatchVisualReserve']) and source['minDispatchVisualReserve'] >= .4,
            'motion_context_changed')
    _local(source['responsePolicy']['artifact'])
    journal, before, after = (_local(ref[k]) for k in ('journal', 'before', 'after'))
    _journal(journal, hashes['journal'])
    _, policy, rows, actions, bindings, closing = _capture(
        folder, journal, before, after, expected=hashes, policy_loader=loader)
    _journal(journal, hashes['journal'])
    require(actions and not closing and all(not a.get('cancelAttempted') and not a.get('visualTerminationUnverified')
            and a['action']['record']['state'] == 'completed' and a['action']['record']['outputOff'] is True
            and timely_motion_feedback(a['action'], next((p for p in a['motionFeedback'] if p['postAckPair']), None))
            for a in actions), 'completed_motion_required')
    angles = [idle_angle(_decode_json(verified(path, hashes[name]))['state'])
              for name, path in (('before', before), ('after', after))]
    if calibration is not None:
        span = [*angles, *calibration.clearance_angles]
        require(max(span)-min(span) <= .4, 'motion_calibration_pose_changed')
    windows = _settled_windows(folder, source, policy, rows, actions, expected=hashes)
    require(set(windows) == set(range(len(actions))), 'missing_motion_settlement')
    receipts = [_decode_json(line) for line in verified(
        folder/'settled-pairs.jsonl', hashes['settled-pairs.jsonl']).splitlines()]
    require([r['commandId'] for r in receipts] == [a['commandId'] for a in actions], 'missing_motion_settlement')
    lookup = {key(r): r for r in rows}
    if 'motionReferences' not in source:
        require(not any(k in row for row in rows for k in ('motionEstimate', 'predictedGainsPx', 'predictionHolds')),
                'unexpected_motion_prediction')
    if 'motionReferences' in source or 'referenceCollection' in source:
        for i, receipt in enumerate(receipts):
            action = actions[i]
            start = action.get('candidateShoulderDeg')
            require(action.get('approachPlanSha256') == hashes['plan.json'], 'motion_plan_changed')
            require(finite(start) and all(lookup[tuple(ids)].get('candidateShoulderDeg') == start
                    for ids in action['admissionPairs']), 'motion_start_pose_changed')
            angle = receipt.get('settledShoulderDeg')
            require(finite(angle) and all(r.get('candidateShoulderDeg') == angle for r in windows[i][0]),
                    'motion_settled_pose_changed')
    else:
        require(not any('approachPlanSha256' in action for action in actions), 'motion_plan_changed')
    # _capture가 모든 축의 원장·관측·종료를 확인한다. 구동 중 모델 재생은 M2·M3만 지원한다.
    pulses = sum(a['actionLabel'] in PULSES for a in actions)
    if pulses:
        feedback = replay_feedback(folder, source, policy, rows, actions, bindings,
                                   admission_vote=_admission_vote if 'motionReferences' in source else None)
        require(feedback['commandCount'] == pulses and feedback['matchingPairs'] == feedback['observedPairs'] > 0,
                'motion_feedback_changed')
    starts = _angles(actions, receipts, *angles)
    return folder, source, policy, lookup, actions, bindings, starts, windows


def _angles(actions, receipts, initial, final):
    """M4 하강만 자세 구간을 분리한다. 기존 기록에는 최초 후보각이 없어 첫 OFF 검사를 쓴다."""
    starts, segment = [], [initial]
    for action, receipt in zip(actions, receipts, strict=True):
        checks = [c['shoulderDeg'] for c in action['startPoseChecks']]
        require(len(checks) >= 2, 'motion_pose_required')
        angle = action.get('candidateShoulderDeg', checks[0])
        starts.append(angle)
        segment.extend([angle, *checks])
        settled = receipt.get('settledShoulderDeg')
        if action['actionLabel'] == 'shoulder/down':
            require(finite(settled) and finite(checks[-1]) and checks[-1]-settled > M4_MIN_DELTA,
                    'motion_shoulder_settlement_required')
            require(all(finite(a) and 0 < a < 360 for a in segment) and max(segment)-min(segment) <= .4,
                    'motion_pose_changed')
            segment = [settled]
        elif 'settledShoulderDeg' in receipt:
            segment.append(settled)
    segment.append(final)
    require(all(finite(a) and 0 < a < 360 for a in segment) and max(segment)-min(segment) <= .4,
            'motion_pose_changed')
    return starts


def load_rows(plan, *, calibration=None):
    """각 참조의 hashes에는 촬영 로그 4종·before·after·journal 및 images[frameId]를 고정한다."""
    refs = plan.get('motionReferences', [])
    require(type(refs) is list, 'invalid_motion_references')
    v10 = plan.get('jointTiming') == PREEMPTIVE_PROFILE
    require(not refs or v10 == (calibration is not None), 'motion_calibration_required')
    result, sessions, commands, frames, seen = [], set(), set(), set(), set()
    if v10 and refs:
        trips = plan.get('preemptiveReferences')
        require(type(trips) is list and trips and getattr(calibration, 'clearance_digest', None) == digest(trips),
                'motion_calibration_required')
        sessions.update(Path(r['folder']).name for r in trips)
        commands.update(calibration.clearance_commands)
        frames.update(calibration.clearance_frames)
        seen.update(calibration.clearance_images)
    for ref in refs:
        require(isinstance(ref, dict) and all(k in ref for k in ('folder', 'journal', 'before', 'after', 'hashes')),
                'invalid_motion_reference')
        folder, source, policy, lookup, actions, bindings, starts, windows = _source(plan, ref, calibration=calibration)
        require(folder.name not in sessions, 'duplicate_motion_session')
        sessions.add(folder.name)

        def decode(row):
            ids = key(row)
            raw, near, hashes = images(folder, source, bindings, row)
            require(set(hashes) == {'side', 'near'} and hashes == ref['hashes']['images'].get(row['frameId'])
                    and all(re.fullmatch('[0-9a-f]{64}', h) for h in hashes.values()), 'motion_image_changed')
            require(len(set(hashes.values())) == 2 and seen.isdisjoint(hashes.values())
                    and frames.isdisjoint(ids), 'duplicate_motion_image')
            frames.update(ids)
            seen.update(hashes.values())
            return raw, near

        if v10:
            from learning.clearance_reference import verify_v10_transition
            require(len(actions) == 1 and actions[0]['actionLabel'] == 'elbow/up'
                    and actions[0]['plannedStopConfirmed'] is True
                    and actions[0]['action']['record']['reason'] == 'planned_stop', 'motion_v10_up_required')
            verify_v10_transition(plan, policy, source, lookup, actions, starts, windows, decode)
        for i, action in enumerate(actions):
            cid, label = action['commandId'], action['actionLabel']
            require(cid not in commands, 'duplicate_motion_command')
            commands.add(cid)
            evidence = action['action']
            command = {k: evidence['request'][k] for k in _COMMAND}
            # V9의 두 번째 목표와 시각 서보 목표는 _capture가 실제 제출 순서·각도로 확인했다.
            if command['motor'] != 4:
                require(command == source['profiles'][label]['command'], 'motion_command_changed')
            before = [lookup[tuple(ids)] for ids in action['admissionPairs']]
            after, _ = windows[i]
            context = context_key(source, label, starts[i])
            require(label in plan['profiles'] and plan['profiles'][label]['command'] == source['profiles'][label]['command']
                    and context_key(plan, label, starts[i]) == context, 'motion_context_changed')
            if 'motionReferences' in source:
                from learning.approach_outcome import same_prediction
                pose = dict(session=folder.name, angle=starts[i])
                require('candidateShoulderDeg' in action and same_prediction(*before)
                        and all(r.get('candidateShoulderDeg') == starts[i]
                                and digest(r['motionEstimate']['command']) == digest(command)
                                and r['motionEstimate']['context'] == context
                                and digest(r['motionEstimate']['pose']) == digest(pose) for r in before),
                        'motion_prediction_changed')
            if not v10:
                _verify_windows(policy, source, before, after, action, lookup, decode)
            result.append(dict(trajectory=folder.name, context=context,
                               command=command, before=before, after=after,
                               dispatchAt=evidence['startHostBounds']['earliest'],
                               offAt=evidence['outputOffHostBounds']['latest']))
    return result


def _verify_windows(policy, source, before, after, action, lookup, decode):
    for pair in (before, after):
        require(len(pair) == 2 and stable_sequence_pair(policy, *pair)
                and pair[0]['eligibleActions'] == pair[1]['eligibleActions'], 'unstable_motion_window')
        for row in pair:
            vote = policy.predict(*decode(row), eligible=row['eligibleActions'])
            require(stationary(row) and vote['features'] and row['features'] == vote['features']
                    and row['action'] == row['modelAction'], 'motion_endpoint_changed')
            if 'motionReferences' in source:
                if pair is after:
                    # 투표 예측을 재귀 재생하지 않는다. 정착 표적은 직접 재판독한 좌표뿐이다.
                    continue
                vote = _admission_vote(policy, vote, row)
            require(all(row[k] == vote[k] for k in ('action', 'reason')), 'motion_endpoint_changed')
    # 같은 판독을 여러 번 조회해도 이미지 검사는 한 번만 한다.
    for ids in dict.fromkeys(tuple(p['frames']) for p in action['motionFeedback'] if p['postAckPair']):
        decode(lookup[ids])

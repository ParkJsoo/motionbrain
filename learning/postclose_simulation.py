"""정지 영상과 동작 중 피드백을 순서대로 받는 집기 후반 모의 실행기.

실물 진입점과 분리한다. 관측기는 제출 직전 정지 조회(off), 현재 양안 판독(latest),
출력 종료 뒤 두 정지 조회와 그 사이의 모든 판독(settle)을 제공한다.
"""
from copy import deepcopy
import re

from learning.action_execution import finite
from learning.device_adapter import DeviceReadError
from learning.gazebo_action_port import GazeboActionPort
from learning.gazebo_transport import GazeboWorld
from learning.dual_view_policy import Catalog, VisualControl, shoulder_drive_limit, transition_output
from learning.postclose_cycle import (AGE, CLOCKS, DISPATCH_RESERVE, LABELS, M4_SETTLE_SECONDS,
                                      MAX_STOP_DRIFT_DEG, STAGES,
                                      _between, _check_motion, _check_pair, _check_table_pose, _jaw_transition, _open_scene,
                                      _off, _require, _sequence, _stationary_context, _votes,
                                      replay_postclose, route_blockers)
from learning.sequence_approach import JITTER
from learning.simulated_close_goal import CorrectionFeedback, SimulatedCloseGoal, correction_progress
from learning.table_support import assess_table_support


class CycleSimulationPort(GazeboActionPort):
    """가상 관절 다섯 개에 정지 출력을 적용한다. 어깨 속도 기준은 가상 포트의 255다."""

    def __init__(self, world, *, virtual_table=False, **kwargs):
        # Engine readback advances the clock on every zero write. Its deadline
        # contract cannot be represented by this instantaneous simulation.
        if isinstance(world, GazeboWorld):
            raise ValueError('instantaneous_simulation_required')
        self.virtual_table = virtual_table is True
        super().__init__(world, **kwargs)

    def preflight(self, request):
        log = super().preflight(request)
        self.m4_preflight_evidence = None
        if request['kind'] == 'shoulder':
            self.m4_preflight_evidence = dict(
                schemaVersion='motionbrain.m4_preflight.v1', simulation=True, verified=True,
                request=request.copy(), fullStatusReceipt=dict(simulation=True, status=200,
                json=dict(shoulderAngle=dict(motorDefaultSpeed=255))))
        return log

    def _write(self, request, pwm, at_ms, reason):
        if reason == 'forced_off':
            for motor in range(1, 6):
                super()._write(dict(request, motor=motor), 0, at_ms, reason)
        else:
            if request['kind'] == 'shoulder' and pwm:
                limit = 255 * request['percent'] // 100
                pwm = limit if pwm > 0 else -limit
            super()._write(request, pwm, at_ms, reason)


def cycle_blockers(profiles, state, capability):
    """닫기 전 어깨 왕복 자세와 이번 부팅에 남은 명령 수를 함께 확인한다."""
    blockers = route_blockers(profiles, state)
    capacity, count = capability.get('recordCapacity'), capability.get('recordCount')
    if (type(capacity) is not int or type(count) is not int or not 0 <= count <= capacity
            or capacity - count < len(STAGES)):
        blockers.append('insufficient_action_capacity')
    if capability.get('profile') == 'm3_approach_v1':
        blockers.append('elbow_only_firmware')
    return blockers


def _command_id(start, stage):
    return f"sim-{start['bootId']}-{start['cursor']}-{stage}"


def _check_history(port, actions):
    """종료 이후에도 앞선 명령을 포함한 모든 출력과 5축 OFF 사본이 같아야 한다."""
    records = {r['commandId']: r['action']['record'] for r in actions}
    entries = [entry for r in actions for entry in r['action']['outputLog']['entries']]
    _require(port.active is None and len(records) == len(actions)
             and records == port.records and entries == port.entries, 'unexpected_simulation_output')


def _check_route(catalog, start, executor, angle):
    for stage, label in zip(STAGES, LABELS):
        request = catalog.request(label, angle, start['bootId'], _command_id(start, stage))
        _require(executor.limits.validate(request.copy()) == request, 'executor_route_mismatch')
        if request['kind'] == 'shoulder':
            angle = request['targetDegrees']


def _approach_route(profiles, start, executor, state, capability, label, reserve=0):
    """접근 후의 예상 자세로 왕복 경로를 검사한다. 실제 정착 후에도 다시 검사한다."""
    _require(executor.port.virtual_table is True, 'virtual_table_unavailable')
    _require(not executor.port.records and not executor.port.entries and executor.port.active is None
             and type(capability.get('recordCount')) is int and capability['recordCount'] == 0,
             'new_simulation_required')
    projected = deepcopy(state)
    if label == 'shoulder/down':
        projected['shoulderAngle']['angleDeg'] = profiles[label]['command']['targetDegrees']
    _require(not cycle_blockers(profiles, projected, dict(capability, recordCount=1+reserve)),
             'return_path_unavailable')
    _check_route(Catalog(profiles), start, executor, projected['shoulderAngle']['angleDeg'])


def _command(executor, observer, profiles, catalog, start, window, stage, label, cursor, *,
             reserve=0, choices=None, monitor=None):
    rows = window['pairs']
    if stage == 'correction':
        # 보정 관측은 미리 정한 투표를 받지 않는다. 독립 판정과 공동 판정이 일치해야 한다.
        _require(all(not any(k in r for k in ('proposal', 'action', 'modelAction', 'policyAction'))
                     for r in rows), 'unexpected_correction_vote')
        _require(choices == [label, label], 'correction_vote_disagreement')
        rows = [dict(r, policyAction=v, action=v, modelAction=v) for r, v in zip(rows, choices)]
    boundary = window['off']['at']
    boot = start['bootId']
    ready = window.get('endOff', window['off'])
    angle = _off(ready, boot, cursor, boundary)
    cid = _command_id(start, stage)
    request = catalog.request(label, angle, boot, cid)
    clock = executor.clock.monotonic
    trace, poses, timing = [], [], {}
    acknowledged = None
    review = monitor.review_ms(label) if monitor is not None else None

    def latest():
        row = observer.latest()
        if stage == 'correction' and row:
            dissent = row.get('lastDissent')
            if (not isinstance(dissent, dict) or not finite(dissent.get(label, 0)) or dissent.get(label, 0) < 0
                    or row.get('motionDecision', 'continue') != 'continue' or row.get('policyAction', label) != label
                    or row.get('supervisedMotor') is not None
                    or row.get('unsafeMotionCommandId') is not None or row.get('closeCommandId') is not None):
                return None
            if row == window['pairs'][-1]:
                if monitor.vote is not None:
                    return None
                row = rows[-1]
            elif acknowledged is not None:
                try:
                    row = monitor.read(row, label, cid, acknowledged, clock())
                except (KeyError, TypeError, ValueError, AttributeError, IndexError, OSError, OverflowError):
                    return None
            else:
                return None
        if (not row or row.get('stage') != stage or row.get('bankSha256') != start['bankSha256']
                or row.get('proposal', label) != label or (stage != 'correction' and row.get('modelAction') != label)
                or not finite(row.get('lastUnsafeHold')) or row['lastUnsafeHold'] < 0
                or not finite(row.get('decidedAt')) or row['decidedAt'] > clock()
                or any(row[k]['availableAt'] > row['decidedAt'] for k in CLOCKS)):
            return None
        return row

    control = VisualControl(latest, AGE, AGE, clock=clock, dispatch_reserve=DISPATCH_RESERVE)
    feedback = None

    def guard(req):
        nonlocal feedback
        _require(len(executor.port.entries) == cursor, 'changed_output_cursor')
        snapshot = observer.off()
        measured = _off(snapshot, boot, cursor, max(ready['at'], rows[-1]['decidedAt']))
        actual = executor.port.shoulder_angle()
        _require(abs(actual - measured) <= .5, 'simulation_pose_mismatch')
        _require(abs(angle - measured) <= .5, 'pose_changed_since_observation')
        if stage == 'approach':
            _approach_route(profiles, start, executor, snapshot['state'], observer.capability(), label, reserve)
        elif stage != 'lower':
            _check_table_pose(profiles, start, measured, actual)
        if stage in ('correction', 'close', 'lift', 'release'):
            _require(executor.port.virtual_table is True, 'virtual_table_unavailable')
        if stage == 'release':
            _require(max(abs(v-angle) for v in (actual, measured)) <= MAX_STOP_DRIFT_DEG,
                     'return_pose_changed')
        poses.append(dict(shoulderDeg=measured, offConfirmedAt=snapshot['at']))
        _require(catalog.request(label, measured, boot, cid) == req, 'pose_or_profile_changed')
        _check_motion(label, req, measured, actual)
        if stage in ('close', 'correction'):
            _check_route(Catalog(profiles), start, executor, measured)
            cap = observer.capability()
            if stage == 'correction':
                _require(cap['recordCount'] == len(executor.port.records) == 1
                         and type(cap['recordCount']) is int, 'unexpected_approach_history')
                cap = dict(cap, recordCount=2)
            _require(not cycle_blockers(profiles, snapshot['state'], cap), 'return_path_unavailable')
        elif stage == 'lift':
            _require(not route_blockers(profiles, snapshot['state']), 'return_path_unavailable')
        if req['kind'] == 'shoulder':
            shoulder_drive_limit(req, getattr(executor.port, 'm4_preflight_evidence', None))
        oldest = min(rows[-2][k]['sourceEarliest'] for k in CLOCKS)
        _require(all(finite(r.get('lastUnsafeHold')) and 0 <= r['lastUnsafeHold'] <= oldest
                     and all(r[k]['availableAt'] <= r['decidedAt'] for k in CLOCKS)
                     for r in rows[-2:]), 'unverified_stationary_vote')
        _require(latest() == rows[-1], 'observation_changed')
        now = clock()
        _require(snapshot['at'] <= now and rows[-1]['decidedAt'] < now, 'invalid_dispatch_time')
        _votes(rows, label, boundary, now, catalog.eligible_at(measured))
        timing['dispatchVisualRemainingMs'] = 1000 * control.require_dispatch_reserve(rows[-1], now)
        feedback = control.feedback(label, boundary, trace, admitted_pair=rows[-1],
                                    sequence_v2=monitor is not None, near_review_ms=review)

    def wakeup():
        deadline = trace[-1]['visualDeadline']
        return deadline if review is None else min(deadline, acknowledged + review/1000)

    def during(req, ack):
        nonlocal acknowledged
        acknowledged = ack
        decision = feedback(req, ack)
        sample = trace[-1]
        if monitor is not None:
            if sample['postAckPair']:
                vote = monitor.vote
                sample.update(modelDecision=vote.get('motionDecision'), sideSha256=vote['sideSha256'],
                              nearSha256=vote['nearSha256'])
            # 가상 포트에는 V2 계획 정지 영수증이 없다. 취소를 성공으로 승격하지 않는다.
            if decision != 'continue':
                sample.update(decision='cancel', requestedDecision=decision)
                return 'cancel'
        if (sample.get('unsafeHoldSinceAdmission') is not False or
                sample['postAckPair'] and (sample['activeCommandId'] != cid or
                sample['activeAcknowledgedAt'] != ack or sample['modelAction'] != label)):
            sample.update(decision='cancel', reason='motion_context_changed')
            return 'cancel'
        return decision

    executor.propose(request)
    result = executor.confirm(cid, confirmed_request=request, dispatch_guard=guard, motion_feedback=during,
                              feedback_deadline=wakeup if monitor is not None else None)
    return dict(result, simulation=True, actionLabel=label, motionFeedback=trace,
                transitionOffSequence=cursor, offConfirmedAt=boundary, startPoseChecks=poses,
                admissionPairs=[[r['frameId'], r['nearFrameId']] for r in rows[-2:]], **timing)


def _separated_scene(rows, boundary):
    """시작 시 측면 턱끝이 물체 위에 있고 집게 위 영상에서 양턱이 벌어져 있어야 한다."""
    _require(len(rows) == 2 and VisualControl._independent(*rows), 'two_approach_pairs_required')
    _sequence(*rows)
    samples = []
    for row in rows:
        obj = _check_pair(row, rows[0], boundary)
        _check_pair(row, rows[0], boundary, retreat=True)
        _jaw_transition(row, released=True)
        evidence = row['jawEvidence']
        depths = evidence['sideDistalDepthPx']
        _require(evidence['sideOverlapDepthPx'] is None
                 and (depths is None or (isinstance(depths, list) and len(depths) == 3
                      and all(finite(d) and d < 0 for d in depths)))
                 and min(evidence['nearContourDistancesPx']) >= 12
                 and row['near']['nearClosingVisibilityGate']['passed'] is True, 'start_not_separated')
        x, y, w, h = obj['bbox']
        nx, ny, gap = row['near']['state']
        samples.append(dict(obj=(x+w/2, y, y+h), nx=nx, ny=ny, gap=gap,
                            depth=[row['tipY']-y], top=y, tipX=row['tipX']))
    a, b = samples
    _require(all(abs(a[k]-b[k]) <= JITTER for k in ('nx', 'ny', 'gap', 'tipX'))
             and all(abs(x-y) <= JITTER for x, y in zip(a['obj'], b['obj']))
             and abs(rows[0]['tipY']-rows[1]['tipY']) <= JITTER, 'approach_scene_unstable')
    return samples


def _approach_progress(approach, start, *, closing=True):
    separated = approach.get('separatedStart') is True
    _require(approach['actionLabel'] == 'elbow/down' or
             (separated and approach['actionLabel'] == 'shoulder/down'), 'unsupported_simulated_approach')
    before, after = approach['startPairs'], start['pairs']
    boundary = approach['offConfirmedAt']
    table = after[-1]
    _stationary_context(before, 'approach', boundary, None, start['bankSha256'])
    if separated:
        initial = _separated_scene(before, boundary)
        for row in before:
            _check_pair(row, table, boundary)
    else:
        initial = _open_scene(before, table, boundary, closing=False)
    final = _open_scene(after, table, start['off']['at'], closing=closing)
    _sequence(before[-1], after[0])
    _require(approach['admissionPairs'] == [[r['frameId'], r['nearFrameId']] for r in before]
             and all(r.get('previousCommandId') == approach['commandId'] for r in after),
             'approach_pair_mismatch')
    dispatch = approach['action']['startHostBounds']['earliest']
    _votes(before, approach['actionLabel'], boundary, dispatch, [approach['actionLabel']])
    oldest = min(before[0][k]['sourceEarliest'] for k in CLOCKS)
    _require(all(finite(r.get('lastUnsafeHold')) and 0 <= r['lastUnsafeHold'] <= oldest for r in before)
             and dispatch-min(before[-1][k]['sourceEarliest'] for k in CLOCKS) <= AGE-DISPATCH_RESERVE,
             'approach_admission_unverified')
    delay = M4_SETTLE_SECONDS if approach['actionLabel'] == 'shoulder/down' else .6
    _require(min(after[0][k]['sourceEarliest'] for k in CLOCKS)
             > approach['action']['outputOffHostBounds']['latest'] + delay, 'approach_not_settled')
    for old in initial:
        for new in final:
            # 물체가 이동해서 겹쳐 보이는 경우를 거른다. 두 구도에서 진전이 모두 필요하다.
            gain = min(new['depth'])-max(old['depth'])
            _require(max(abs(a-b) for a, b in zip(old['obj'], new['obj'])) <= 4
                     and abs(old['nx']-new['nx']) <= JITTER and abs(old['gap']-new['gap']) <= JITTER
                     and new['ny']-old['ny'] > JITTER and gain > JITTER
                     and gain+new['top']-old['top'] > JITTER, 'no_approach_progress')


def _approach_boundary(executor, start, approach, *, closing=True, prior_cursor=0):
    port = executor.port
    cursor = start['cursor']
    _require(len(port.entries) == cursor and port.active is None, 'unexpected_simulation_output')
    if not cursor:
        _require(approach is None and not port.records, 'unexpected_approach')
        return
    _require(isinstance(approach, dict), 'approach_receipt_required')
    ordinal = 2 if prior_cursor else 1
    _require(len(port.records) == ordinal and approach['action']['outputSequenceBounds']['first'] == prior_cursor+1
             and approach.get('transitionOffSequence', 0) == prior_cursor
             and approach['action']['record']['ordinal'] == ordinal, 'unexpected_approach_history')
    saved = executor.result(approach['commandId'])
    _require(saved['executionState'] == 'known_terminal' and not saved.get('cancelAttempted')
             and all(approach[k] == v for k, v in saved.items())
             and 'transitionOutputError' not in approach and not approach.get('replayed')
             and type(approach['observedRunningPairs']) is int and approach['observedRunningPairs'] > 0,
             'approach_not_completed')
    action = saved['action']
    req = action['request']
    _require(req['motor'] != 1 and req['bootId'] == port.boot and action['record']['state'] == 'completed'
             and action['record'] == port.records[req['commandId']], 'approach_not_completed')
    ack = last = action['startHostBounds']['latest']
    seen = set()
    prior = approach['startPairs'][-1]
    for row in approach['motionFeedback']:
        _require(row['decision'] == 'continue' and 'sideStop' not in row
                 and row.get('unsafeHoldSinceAdmission') is False
                 and row['acknowledged'] == ack and finite(row['at'])
                 and last <= row['at'] <= action['outputOffHostBounds']['latest']
                 and type(row['postAckPair']) is bool, 'approach_feedback_invalid')
        last = row['at']
        if row['postAckPair']:
            frames = row['frames']
            _require(ack < row['at'] and row['modelAction'] == row['effectiveAction'] == approach['actionLabel']
                     and row.get('activeCommandId') == req['commandId']
                     and row.get('activeAcknowledgedAt') == ack
                     and isinstance(frames, list) and len(frames) == 2
                     and all(isinstance(k, str) and k for k in frames), 'approach_feedback_invalid')
            if frames != [prior['frameId'], prior['nearFrameId']] or not seen:
                _require(_between(frames, prior, start['pairs'][0]), 'approach_feedback_disconnected')
                prior = dict(frameId=frames[0], nearFrameId=frames[1])
            seen.add(tuple(frames))
    _require(len(seen) == approach['observedRunningPairs']
             and any(r['postAckPair'] and r['at'] < action['startHostBounds']['earliest']
                     + action['record']['elapsedMs']/1000 for r in approach['motionFeedback']),
             'approach_feedback_missing')
    previous = transition_output(approach, approach['actionLabel'], req,
                                 action['outputSequenceBounds']['first'] - 1, None)
    _require(previous['last'] == cursor and previous['ordinal'] == len(port.records)
             and previous['clock'] == port.host_clock_id and previous['off'] <= start['off']['at'],
             'stale_approach_boundary')
    if not prior_cursor:
        _approach_progress(approach, start, closing=closing)
    if prior_cursor or approach.get('separatedStart') is True:
        first = _off(start['off'], port.boot, cursor, previous['off'])
        last = _off(start['endOff'], port.boot, cursor, start['pairs'][-1]['decidedAt'])
        _require(start['endOff']['at'] <= executor.clock.monotonic(), 'future_stop_observation')
        _require(round(abs(first-last), 10) <= MAX_STOP_DRIFT_DEG, 'post_stop_drift')
        target = req['targetDegrees'] if req['motor'] == 4 else approach['startPoseChecks'][-1]['shoulderDeg']
        _require(max(abs(value-target) for value in (first, last, port.shoulder_angle())) <= .5,
                 'approach_pose_mismatch')
    return req['commandId']


def _virtual_support(window, boot, cursor):
    """외부 영상과 각도만으로는 하중 이전을 알 수 없다. 가상 관측기에서만 별도 가정을 받는다."""
    evidence = window.get('virtualSupport')
    row = window['pairs'][-1]
    return (isinstance(evidence, dict) and evidence.get('supported') is True
            and evidence.get('bootId') == boot and evidence.get('commandId') == window['result']['commandId']
            and type(evidence.get('cursor')) is int and evidence['cursor'] == cursor
            and evidence.get('at') == window['endOff']['at']
            and evidence.get('frames') == [row['frameId'], row['nearFrameId']])


def simulate_postclose(profiles, start, executor, observer, *, approach=None):
    """닫기 전의 탁상 관측에서 출발한다. 한 단계라도 보류되면 다음 명령을 만들지 않는다."""
    return _simulate(profiles, start, executor, observer, approach)


def _settled_start(initial, result, settled):
    return dict(bootId=initial['bootId'], bankSha256=initial['bankSha256'], clockId=initial['clockId'],
                cursor=result['action']['outputSequenceBounds']['last'], off=settled['off'],
                endOff=settled['endOff'], pairs=settled['pairs'])


def _correct(profiles, start, executor, observer, approach, goal, images, report):
    report.update(stage='correction', goalChecks=[], preclose=start)
    seen = set()
    rows = start['pairs']
    angle = _off(start['endOff'], start['bootId'], start['cursor'], rows[-1]['decidedAt'])
    check, before = goal.compare(rows, images, angle, executor.clock.monotonic(), seen)
    report['goalChecks'].append(check)
    choice = check['comparison']['nextChoice']
    if choice['action'] == 'review_close':
        return start, None
    _require(choice['reason'] != 'correction_vote_disagreement', 'correction_vote_disagreement')
    _require(choice['action'] == 'correct', 'correction_held')
    label = choice['label']
    _stationary_context(rows, 'correction', start['off']['at'], approach['commandId'], start['bankSha256'])
    monitor = CorrectionFeedback(goal, rows[-1], before[-1], seen)
    result = _command(executor, observer, profiles, goal.catalog, start, start, 'correction', label, start['cursor'],
                      choices=check['pairChoices'], monitor=monitor)
    report['actions'].append(result)
    _require(result['executionState'] == 'known_terminal' and not result.get('cancelAttempted')
             and not result.get('replayed') and result['action']['record']['state'] == 'completed',
             'correction_not_completed')
    review = monitor.review_ms(label)
    action = result['action']
    _require(result['motionFeedback'] and action['outputOffHostBounds']['latest']
             <= result['motionFeedback'][-1]['visualDeadline']
             and (review is None or action['record']['elapsedMs'] < review), 'correction_review_expired')
    result.update(startPairs=rows, observedRunningPairs=len({tuple(r['frames']) for r in result['motionFeedback']
                                                           if r['postAckPair']}))
    settled = deepcopy(observer.settle('correction', deepcopy(result)))
    _check_history(executor.port, [approach, result])
    final = _settled_start(start, result, settled)
    report.update(beforeCorrection=start, preclose=final)
    after = final['pairs']
    cid = _approach_boundary(executor, final, result, prior_cursor=start['cursor'])
    _stationary_context(after, 'close', final['off']['at'], cid, start['bankSha256'])
    _sequence(rows[-1], after[0])
    _require(min(after[0][k]['sourceEarliest'] for k in CLOCKS)
             > result['action']['outputOffHostBounds']['latest'] + .6, 'correction_not_settled')
    _open_scene(after, rows[-1], final['off']['at'], closing=False)
    end_angle = _off(final['endOff'], start['bootId'], final['cursor'], after[-1]['decidedAt'])
    _check_table_pose(profiles, start, angle, end_angle, executor.port.shoulder_angle())
    check, observed = goal.compare(after, settled.get('imagePairs'), end_angle, executor.clock.monotonic(), seen,
                                   corrected=True)
    report['goalChecks'].append(check)
    _require(check['comparison']['nextChoice']['action'] == 'review_close'
             and check['profile'] == report['goalChecks'][0]['profile'],
             'correction_goal_not_met')
    correction_progress(goal.policy, before, observed, label)
    return final, cid


def _simulate(profiles, start, executor, observer, approach, *, goal=None, images=None):
    if not isinstance(executor.port, CycleSimulationPort):
        raise ValueError('simulation_port_required')
    profiles, start = deepcopy((profiles, start))
    actions, history = [], []
    report = dict(simulation=True, controlEligible=False, complete=False, actions=actions, history=history,
                  approachBound=False, sameEpisodeSimulationComplete=False, virtualSupportAssumed=False,
                  visualReturnObserved=False, loadTransferVerified=False)
    try:
        catalog = Catalog(profiles)
        report['stage'] = 'close'
        blockers = cycle_blockers(profiles, start['off']['state'], observer.capability())
        if blockers:
            return dict(report, reason='return_path_unavailable', blockers=blockers)
        cursor = start['cursor']
        _require(start['clockId'] == executor.port.host_clock_id and start['bootId'] == executor.port.boot,
                 'changed_simulation_clock')
        approach_id = _approach_boundary(executor, start, approach, closing=goal is None)
        prefix = [approach] if approach_id else []
        _check_history(executor.port, prefix)
        report.update(approachBound=bool(approach_id), approachCommandId=approach_id)
        _require(executor.port.virtual_table is True, 'virtual_table_unavailable')
        correction_id = None
        if goal is not None:
            start, correction_id = _correct(profiles, start, executor, observer, approach, goal, images, report)
            cursor = start['cursor']
            report.update(stage='close', correctionCommandId=correction_id)
        while True:
            verdict = replay_postclose(profiles, start, history, approach_id=approach_id, correction_id=correction_id)
            report.update(stage=verdict['stage'], verdict=verdict,
                          visualReturnObserved=verdict['visualReturnObserved'])
            if verdict['loadReturn'] is not None and 'supportReview' not in report:
                report['supportReview'] = assess_table_support(verdict['loadReturn'])
            label = verdict['action']
            if (verdict['stage'] == 'release' and verdict.get('visualProposal') == 'gripper/open'
                    and verdict['reason'] == 'load_transfer_unverified'):
                # 가상 탁상의 지지 가정은 이 모의 포트의 다음 제출에만 사용한다.
                support = report['supportReview']
                _require(support['state'] == 'table_height_only' and support.get('windowComplete') is True,
                         'return_window_incomplete')
                _require(_virtual_support(history[-1], start['bootId'], cursor), 'virtual_support_unconfirmed')
                report['virtualSupportAssumed'] = True
                label = verdict['visualProposal']
            if verdict['complete'] or label == 'hold':
                return dict(report, complete=verdict['complete'], reason=verdict['reason'],
                            sameEpisodeSimulationComplete=bool(approach_id and verdict['complete']))
            stage = verdict['stage']
            _require(len(history) < len(STAGES) and STAGES[len(history)] == stage, 'invalid_stage')
            window = history[-1] if history else start
            result = _command(executor, observer, profiles, catalog, start, window, stage, label, cursor)
            actions.append(result)
            if (result['executionState'] != 'known_terminal' or result.get('cancelAttempted')
                    or result.get('replayed') or result['action']['record']['state'] != 'completed'):
                return dict(report, reason='command_not_completed')
            cursor = result['action']['outputSequenceBounds']['last']
            settled = deepcopy(observer.settle(stage, deepcopy(result)))
            _check_history(executor.port, prefix+actions)
            delay = M4_SETTLE_SECONDS if result['action']['request']['motor'] == 4 else .6
            _require(min(settled['pairs'][0][k]['sourceEarliest'] for k in CLOCKS)
                     > result['action']['outputOffHostBounds']['latest'] + delay, 'settling_interval_missing')
            _require(settled['endOff']['at'] <= executor.clock.monotonic(), 'future_stop_observation')
            measured = _off(settled['endOff'], start['bootId'], cursor, settled['off']['at'])
            actual = executor.port.shoulder_angle()
            _require(abs(actual - measured) <= .5, 'simulation_pose_mismatch')
            if stage in ('close', 'lower', 'release'):
                _check_table_pose(profiles, start, measured, actual)
            history.append(dict(result=result, off=settled['off'], endOff=settled['endOff'], pairs=settled['pairs']))
            if stage == 'lower':
                history[-1]['virtualSupport'] = settled.get('virtualSupport')
    except (ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError, OSError, DeviceReadError) as exc:
        return dict(report, reason=str(exc) if isinstance(exc, ValueError) else type(exc).__name__)


def simulate_full_cycle(profiles, initial, executor, observer, *, goal=None):
    """빈 집게의 접근부터 이격까지 한 모의 부팅에서 실행한다. 실물 포트는 받지 않는다.

    initial은 시작 OFF와 독립 관측 두 쌍이다. 첫 투표 후보는 M4 하강 또는 M3
    하강 하나로 고정한다. observer.settle('approach', result)는 다른 단계와 같이
    정지 전후 조회(off, endOff)와 그 사이의 닫기 전 관측 두 쌍을 반환한다.
    SimulatedCloseGoal을 지정한 경우 접근과 최대 한 번의 보정 뒤 imagePairs도 요구한다.
    """
    port = executor.port
    if not isinstance(port, CycleSimulationPort):
        raise ValueError('simulation_port_required')
    report = dict(simulation=True, controlEligible=False, complete=False, sameEpisodeSimulationComplete=False,
                  stage='approach', actions=[], approachBound=False, loadTransferVerified=False,
                  virtualSupportAssumed=False, visualReturnObserved=False)
    try:
        _require(goal is None or type(goal) is SimulatedCloseGoal, 'invalid_simulated_goal')
        initial, profiles, goal = deepcopy((initial, profiles, goal))
        boot, bank = initial['bootId'], initial['bankSha256']
        _require(boot == port.boot and initial['clockId'] == port.host_clock_id
                 and type(initial['cursor']) is int and initial['cursor'] == 0
                 and re.fullmatch('[0-9a-f]{64}', bank), 'invalid_start_epoch')
        pairs, boundary = initial['pairs'], initial['off']['at']
        _off(initial['off'], boot, 0, 0)
        _stationary_context(pairs, 'approach', boundary, None, bank)
        _separated_scene(pairs, boundary)
        label = pairs[-1]['action']
        _require(label in ('shoulder/down', 'elbow/down') and set(profiles) == set(LABELS) | {label},
                 'unsupported_simulated_approach')
        catalog = Catalog({label: profiles[label]})
        remaining = {k: v for k, v in profiles.items() if k in LABELS}
        reserve = int(goal is not None)
        _approach_route(remaining, initial, executor, initial['off']['state'], observer.capability(), label, reserve)
        result = _command(executor, observer, remaining, catalog, initial, initial, 'approach', label, 0, reserve=reserve)
        report['actions'].append(result)
        _require(result['executionState'] == 'known_terminal' and not result.get('cancelAttempted')
                 and not result.get('replayed') and result['action']['record']['state'] == 'completed',
                 'approach_not_completed')
        result.update(separatedStart=True, startPairs=pairs,
                      observedRunningPairs=len({tuple(r['frames']) for r in result['motionFeedback']
                                                if r['postAckPair']}))
        settled = deepcopy(observer.settle('approach', deepcopy(result)))
        start = _settled_start(initial, result, settled)
        rest = _simulate(remaining, start, executor, observer, result, goal=goal, images=settled.get('imagePairs'))
        rest['actions'].insert(0, result)
        rest.setdefault('preclose', start)
        return rest
    except (ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError, OSError, DeviceReadError) as exc:
        return dict(report, reason=str(exc) if isinstance(exc, ValueError) else type(exc).__name__)

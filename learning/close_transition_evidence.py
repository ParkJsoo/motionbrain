"""한 촬영의 실제 V2 출력 이력만 대조한다. 닫기 취소를 완료로 승격하지 않는다."""
from learning.action_execution import (SEQUENCE_V2, V2_SERVO_IDS, check_v2_shoulder, checked_record,
                                       finite, output_snapshot_cursor, selected_outputs, timer_won_planned_stop)
from learning.action_journal import digest
from learning.action_port import BoundedActionHTTP
from learning.autonomous_output import LiveApproachCatalog
from learning.device_adapter import DeviceReadError
from learning.joint_timing import CENTER_PROFILE, PREEMPTIVE_PROFILE, check_joint_timing
from learning.dual_view_capture import verified_close_receipt
from learning.dual_view_policy import VisualControl, settled_after_off, transition_output, usable
from learning.m3_sequence_maintenance import _request
from learning.perception_replay import bind_action, key, require
from learning.postclose_cycle import CLOCKS, DISPATCH_RESERVE, M4_MIN_DELTA
from learning.sequence_approach import DIRECTIONS
from learning.shoulder_route_data import OUTPUT_CAPACITY, idle_angle
from learning.table_grip import CLOSE, TableGripCatalog


def _snapshot(sample, boot, locked):
    cap, ring, cursor = sample['cap'], sample['ring'], sample['cursor']
    require(sample['boot'] == cap['bootId'] == ring['bootId'] == boot and finite(sample['at'])
            and cap['profile'] == SEQUENCE_V2 and cap['active'] is False and cap['enabled'] is True
            and cap['stopOverrun'] is False and cap['sequenceLocked'] is locked
            and type(cap['recordCount']) is int and 0 <= cap['recordCount'] <= cap['recordCapacity']
            and type(cursor) is int and cursor == output_snapshot_cursor(ring)
            and ring['clockDomain'] == 'controller_boot_millis' and ring['evidence'] == 'driver_write'
            and len(ring['entries']) <= OUTPUT_CAPACITY
            and (not ring['dropped'] or len(ring['entries']) == OUTPUT_CAPACITY), 'invalid_idle_snapshot')
    BoundedActionHTTP.verify_off_cursor(sample['state'], boot, cursor, state='IDLE')
    idle_angle(sample['state'])


def _admission(result, rows, indices, control):
    first, last = (indices[tuple(ids)] for ids in result['admissionPairs'])
    a, b = rows[first], rows[last]
    boundary = result['offConfirmedAt']
    start = result['action']['startHostBounds']['earliest']
    pose_at = result['startPoseChecks'][-1]['offConfirmedAt']
    label = result['actionLabel']
    require(last == first+1 and control._independent(a, b)
            and (last+1 == len(rows) or start < rows[last+1]['decidedAt'])
            and finite(pose_at) and boundary <= pose_at <= start
            and all(a[k]['sourceLatest'] < b[k]['sourceEarliest'] for k in CLOCKS)
            and a['decidedAt'] < b['decidedAt'] <= start
            and a['eligibleActions'] == b['eligibleActions'] and label in a['eligibleActions']
            and all(r['candidateVerifiedOffAt'] == boundary and r['modelAction'] == r['action'] == label
                    and not any(r.get(k) for k in ('fault', 'activeAcknowledgedAt', 'closeCommandId',
                                                   'unsafeMotionCommandId', 'supervisedMotor'))
                    and usable(r, boundary, r['decidedAt'], control.age, control.skew)
                    and usable(r, boundary, start, control.age, control.skew) for r in (a, b)),
            'unbound_admission')
    control.require_dispatch_reserve(b, start)
    return last


def _terminal(result, record, closing, cursor, rows, indices, control):
    cancelled = record['state'] == 'cancelled'
    planned = record['reason'] == 'planned_stop'
    requested = planned or timer_won_planned_stop(result)
    trace, action = result['motionFeedback'], result['action']
    ack = last = action['startHostBounds']['latest']
    index = _admission(result, rows, indices, control)
    seen = set()
    for poll in trace:
        ids = tuple(poll['frames'])
        require(indices[ids] >= index, 'reversed_feedback')
        index = indices[ids]
        frame = rows[index]
        require(poll['acknowledged'] == ack and last <= poll['at'] <= action['outputOffHostBounds']['latest']
                and frame['decidedAt'] <= poll['at']
                and poll['postAckPair'] is usable(frame, ack, poll['at'], control.age, control.skew),
                'invalid_feedback_time')
        if not (cancelled and poll['decision'] == 'cancel'):
            require('sideStop' not in poll and not poll.get('unsafeHoldSinceAdmission')
                    and not frame.get('unsafeMotionCommandId') and not frame.get('fault'),
                    'unsafe_feedback')
        last = poll['at']
        if poll['postAckPair']:
            require(poll['activeCommandId'] == frame['activeCommandId'] == result['commandId']
                    and frame['activeAcknowledgedAt'] == ack < frame['decidedAt']
                    and usable(frame, ack, frame['decidedAt'], control.age, control.skew), 'unbound_feedback')
            seen.add(ids)
    require((record['state'] == 'completed' or cancelled and closing)
            and result.get('cancelAttempted', False) is cancelled
            and result.get('cancelConfirmed', False) is cancelled
            and result.get('closeTransitionBlocked', False) is cancelled
            and result.get('plannedStopAttempted', False) is requested
            and result.get('plannedStopConfirmed', False) is planned
            and result.get('transitionOffSequence', cursor if cancelled else None) == cursor
            and trace and all(t['decision'] == 'continue' for t in trace[:-1])
            and trace[-1]['decision'] == ('cancel' if cancelled else 'planned_stop' if requested else 'continue')
            and seen and type(result['observedRunningPairs']) is int and result['observedRunningPairs'] == len(seen),
            'unverified_visual_terminal')
    if closing:
        verified_close_receipt(record['bootId'], result)


def _centered_commands(plan, actions):
    """V9 실제 제출 순서와 모든 시작각을 대조한다. 두 번째 목표를 첫 하강에 허용하지 않는다."""
    catalog = LiveApproachCatalog(plan['profiles'])
    catalog.sequence_v2 = True
    catalog.timings = check_joint_timing(plan, plan['profiles'])
    label = 'shoulder/down'
    targets = [plan['profiles'][label]['command']['targetDegrees'], catalog.timings[label]['nextTargetDegrees']]
    commands = []
    previous_angle = None
    for i, step in enumerate(actions):
        action = step['actionLabel']
        command = plan['profiles'][action]['command']
        if action == label:
            require(targets, 'excess_descent')
            command = dict(command, targetDegrees=targets.pop(0))
        else:
            require(i == 0 and action == 'wrist/up', 'invalid_centered_sequence')
        checks = step['startPoseChecks']
        expected = dict(command, bootId=plan['controllerBootId'], commandId=step['commandId'])
        require(len(checks) >= 2, 'missing_centered_pose_checks')
        for check in checks:
            angle = check['shoulderDeg']
            require(finite(angle) and (previous_angle is None or previous_angle - angle > M4_MIN_DELTA)
                    and catalog.request(action, angle, plan['controllerBootId'], step['commandId']) == expected
                    and (action == label or catalog._command_at(label, angle)['targetDegrees'] == targets[0]),
                    'centered_target_mismatch')
        if action == label:
            previous_angle = checks[-1]['shoulderDeg']
        commands.append(command)
    return commands


def verify_outputs(plan, rows, actions, journal, before, after):
    """정지 조회 사이의 모든 명령과 출력을 검증한다. 관측과 종료 판정은 호출자가 맡는다."""
    try:
        boot = plan['controllerBootId']
        closing = 'tableGrip' in plan
        require(plan['controllerProfile'] == SEQUENCE_V2 and type(plan['maxActions']) is int
                and 0 < len(actions) <= plan['maxActions']
                and (not closing or plan['tableGrip']['action'] == CLOSE and plan['maxActions'] == 1)
                and before['at'] < min(rows[0][k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
                and rows[-1]['decidedAt'] < after['at'], 'invalid_output_span')
        _snapshot(before, boot, False)
        _snapshot(after, boot, actions[-1]['action']['record']['state'] == 'cancelled')
        indices = {key(r): i for i, r in enumerate(rows)}
        control = VisualControl(None, plan['maxAge'], plan['maxSkew'], dispatch_reserve=plan['minDispatchVisualReserve'])
        require(len(indices) == len(rows) and control.dispatch_reserve >= DISPATCH_RESERVE, 'invalid_capture')
        ordinal, cursor = before['cap']['recordCount'], before['cursor']
        earliest_off_check = before['at']
        previous, writes = None, []
        centered = plan.get('jointTiming') == CENTER_PROFILE
        commands = _centered_commands(plan, actions) if centered else None
        if plan.get('jointTiming') == PREEMPTIVE_PROFILE:
            require(len(actions) == 1 and actions[0]['actionLabel'] == 'elbow/up'
                    and actions[0].get('plannedStopConfirmed') is True, 'invalid_preemptive_output')
            catalog = LiveApproachCatalog(plan['profiles'])
            catalog.sequence_v2 = True
            catalog.timings = check_joint_timing(plan, plan['profiles'])
            catalog.validate(actions[0]['action']['request'])
        from learning.approach_selection import exclusions
        excluded = exclusions(plan)
        for i, result in enumerate(actions):
            label, cid = result['actionLabel'], result['commandId']
            require(label not in excluded, 'interrupted_approach_direction')
            row, action = journal[cid], result['action']
            req = _request(row, boot)
            record = checked_record(action['record'], req)
            require((label == CLOSE if closing else label in DIRECTIONS)
                    and row['phase'] == 'known_terminal' and result['automaticRetry'] is False
                    and {'action', 'executionState', 'dispatchAttempted', 'commandId', 'automaticRetry'} <= row['result'].keys()
                    and not any(k in result for k in ('transitionOutputError', 'observationExpiredAt',
                                                       'recoveredAfterReadError', 'failedReadStage'))
                    and digest(row['result']) == digest({k: result[k] for k in row['result']})
                    and record['ordinal'] == ordinal+1
                    and result['admissionPairs'] == result['alignedPoseAdmissions'][-1],
                    'unbound_record')
            command = commands[i] if centered else plan['profiles'][label]['command']
            if closing:
                angle = result['startPoseChecks'][-1]['shoulderDeg']
                require(TableGripCatalog(plan).eligible_at(angle) == [CLOSE], 'table_pose_changed')
            if label == 'shoulder/down' and cid.startswith(V2_SERVO_IDS):
                require(command['targetDegrees'] <= req['targetDegrees'] < result['startPoseChecks'][-1]['shoulderDeg'],
                        'invalid_descent_target')
                command = dict(command, targetDegrees=req['targetDegrees'])
            require(req == dict(command, bootId=boot, commandId=cid), 'profile_mismatch')
            _terminal(result, record, closing, cursor, rows, indices, control)
            # 취소된 닫기는 전이 순번이 없다. 촬영 전 검증한 순번으로 출력만 대조한다.
            evidence = bind_action(dict(result, transitionOffSequence=cursor), journal, rows, boot)
            start = evidence['startEarliest']
            if i and 'settledCaptureUntil' in actions[i-1]:
                require(result['startPoseChecks'][0]['offConfirmedAt'] <= row['request']['createdMonotonic'],
                        'settled_pose_after_proposal')
            require(all(finite(action[k][t]) for k in ('startHostBounds', 'outputOffHostBounds')
                        for t in ('earliest', 'latest'))
                    and earliest_off_check <= result['offConfirmedAt'] <= start
                    and start <= action['outputOffHostBounds']['earliest']
                    and row['request']['createdMonotonic'] <= start <= evidence['offLatest'] <= after['at']
                    and evidence['offLatest']-start+.001 >= record['elapsedMs']/1000,
                    'invalid_output_clock')
            baseline = dict(bootId=boot, entries=[dict(sequence=cursor)], dropped=0)
            log = action['outputLog']
            require(selected_outputs(log, record, baseline)['entries'] == log['entries'], 'foreign_output')
            check_v2_shoulder(record, log['entries'])
            previous = transition_output(result, label, req, cursor, previous)
            earliest_off_check = settled_after_off(previous['off'], req['motor'])
            ordinal, cursor = previous['ordinal'], previous['last']
            writes.extend(log['entries'])

        # 128행 원형 버퍼에서 밀려날 수 있는 것은 촬영 이전의 출력뿐이다.
        evicted = after['ring']['dropped'] - before['ring']['dropped']
        require(ordinal == after['cap']['recordCount'] and cursor == after['cursor']
                and 0 <= evicted <= len(before['ring']['entries'])
                and digest(before['ring']['entries'][evicted:]+writes) == digest(after['ring']['entries']),
                'output_history_mismatch')
    except (KeyError, TypeError, IndexError, AttributeError, OverflowError, DeviceReadError) as exc:
        raise ValueError('invalid_output_evidence') from exc

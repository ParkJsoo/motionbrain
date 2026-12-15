#!/usr/bin/env python3
"""Gazebo의 양안 영상으로 기존 정책을 실행하고 bounded 계약을 검증한다."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from learning.action_execution import ActionLimits, BoundedActionExecutor
from learning.dual_view_capture import load_policy
from learning.dual_view_policy import Catalog, VisualControl, run_actions, usable
from learning.gazebo_action_port import GazeboActionPort, GazeboPolicyObserver, JOINTS, standard_motor_coefficients
from learning.gazebo_transport import GazeboWorld
from learning.gazebo_engine_port import GazeboEnginePort
from learning.gazebo_engine_transport import GazeboEngineWorld


def write(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def observation_fault_checks(policy, plan, frames, candidates, now):
    rows = []
    for scenario in ('delay', 'drop', 'duplicate', 'reorder'):
        observer = GazeboPolicyObserver(policy, max_age=plan['maxAge'], max_skew=plan['maxSkew'])
        sample = observer.observe(*frames, now=now, candidates=candidates)
        if scenario in ('delay', 'drop'):
            fresh_usable = usable(sample, candidates['after'], now, plan['maxAge'], plan['maxSkew'])
            late = now + plan['maxAge'] + 1
            if scenario == 'delay':
                observer = GazeboPolicyObserver(policy, max_age=plan['maxAge'], max_skew=plan['maxSkew'])
                sample = observer.observe(*frames, now=late, candidates=candidates)
            control = VisualControl(lambda: sample, plan['maxAge'], plan['maxSkew'], clock=lambda: late)
            expired_usable = usable(sample, candidates['after'], late, plan['maxAge'], plan['maxSkew'])
            passed = (fresh_usable and not expired_usable and control.decision(candidates['after']) == 'hold'
                      and control.admission(sample, candidates['after'],
                                            candidate_boundary=candidates['after']) is None)
            reason = 'expired_observation_not_admitted'
        else:
            repeated = [frame.copy() for frame in frames]
            if scenario == 'reorder':
                for frame in repeated:
                    frame['sourceAt'] -= .001
            try:
                observer.observe(*repeated, now=now, candidates=candidates)
            except ValueError as exc:
                reason = str(exc)
                passed = reason == 'simulation_camera_duplicate_or_reordered'
            else:
                reason, passed = 'unexpected_observation_admission', False
        rows.append(dict(scenario=scenario, passed=passed, reason=reason,
                         injectedMetadata=True, sourceFrameIds=[frame['id'] for frame in frames]))
        if scenario in ('delay', 'drop'):
            rows[-1].update(freshUsable=fresh_usable, expiredUsable=expired_usable,
                            policyAction=sample['modelAction'])
    return rows


def action_port(world, coefficients):
    port_type = GazeboEnginePort if getattr(world, 'engine_deadline', False) else GazeboActionPort
    return port_type(world, radians_per_pwm_second=coefficients)


def contract_checks(world, output, coefficients):
    rows = []
    duration = 550 if getattr(world, 'engine_deadline', False) else 200
    for scenario in ('normal', 'cancel', 'missing_terminal'):
        first_check = len(world.motor_checks)
        port = action_port(world, coefficients)
        limits = ActionLimits(motor=3, max_duration_ms=duration, max_pwm=95, max_percent=0,
                              min_degrees=0, max_degrees=0)
        executor = BoundedActionExecutor(output / (scenario + '.sqlite'), port, limits,
                                         clock=port, poll_interval=.05)
        request = dict(bootId=port.boot, commandId=uuid.uuid4().hex, kind='pulse', motor=3,
                       pwm=95, durationMs=duration, targetDegrees=0, percent=0)
        before_all = world.positions()
        before = before_all[JOINTS[3]]
        try:
            port.hide_terminal = scenario == 'missing_terminal'
            executor.propose(request)
            kwargs = {'motion_feedback': lambda request, start: 'cancel'} if scenario == 'cancel' else {}
            result = executor.confirm(request['commandId'], confirmed_request=request,
                                      dispatch_guard=lambda _: None, **kwargs)
            replay = executor.confirm(request['commandId'], confirmed_request=request,
                                      dispatch_guard=lambda _: None)
            after_all = world.positions()
            after = after_all[JOINTS[3]]
            world.step(.05)
            stopped_all = world.positions()
            stopped_drift = stopped_all[JOINTS[3]] - after
            if scenario == 'missing_terminal':
                second = {**request, 'commandId': uuid.uuid4().hex}
                executor.propose(second)
                blocked = executor.confirm(second['commandId'], confirmed_request=second,
                                           dispatch_guard=lambda _: None)
                passed = result['executionState'] == 'outcome_unknown' and blocked['executionState'] == 'not_sent'
            else:
                passed = result['executionState'] == 'known_terminal'
                if scenario == 'normal':
                    passed = passed and abs(after-before) > 1e-5
                    if getattr(world, 'engine_deadline', False):
                        record = result.get('action', {}).get('record', {})
                        passed = (passed and record['state'] == 'completed'
                                  and record['elapsedMs'] == duration and record['overrunMs'] == 0)
                else:
                    passed = passed and result.get('cancelConfirmed') is True
            passed = (passed and port.submit_count == 1 and port.active is None
                      and replay.get('replayed') is True and abs(stopped_drift) <= 1e-5)
            rows.append(dict(scenario=scenario, passed=passed, result=result,
                             jointDisplacementRadians=after-before, submits=port.submit_count,
                             stoppedDriftRadians=stopped_drift,
                             cancels=port.cancel_count, simulation=True,
                             transportEvents=list(world.events)))
            rows[-1]['actuatorEvidence'] = world.motor_checks[first_check:]
            if getattr(world, 'engine_deadline', False):
                rows[-1]['engineReceipt'] = world.engine_snapshot()
                rows[-1].update(beforeJointPositions=before_all, afterJointPositions=after_all,
                                stoppedDriftAllJoints={name: stopped_all[name]-value
                                                      for name, value in after_all.items()})
            write(output / 'contract-checks.json', rows)
            if getattr(world, 'engine_deadline', False) and rows[-1]['engineReceipt']['failed']:
                break
        finally:
            port.close()
            executor.close()
    return rows


def prepare_policy_plan(plan, max_actions):
    """실행 전 정책·프로필·관측 계약과 명시적 닫기→들기 범위를 검증한다."""
    if not isinstance(plan, dict):
        raise ValueError('simulation_policy_plan_required')
    terminal_pick = plan.get('terminalPickVerification', False)
    if type(terminal_pick) is not bool:
        raise ValueError('terminal_pick_requires_boolean')
    if terminal_pick and ('responsePolicy' not in plan or 'developmentPick' in plan
                          or set(plan['profiles']) != {'gripper/close', 'shoulder/up'}
                          or type(plan.get('maxActions')) is not int or plan['maxActions'] != 2
                          or type(max_actions) is not int or max_actions != 2):
        raise ValueError('terminal_pick_requires_close_lift_plan')
    catalog = Catalog(plan['profiles'])
    VisualControl(lambda: None, plan['maxAge'], plan['maxSkew'],
                  dispatch_reserve=plan.get('minDispatchVisualReserve', 0.))
    policy = load_policy(plan)
    return policy, catalog, terminal_pick


def policy_run(world, plan, output, coefficients, decisions, max_actions, *, prepared=None):
    policy, catalog, terminal_pick = prepared or prepare_policy_plan(plan, max_actions)
    port = action_port(world, coefficients)
    observer = GazeboPolicyObserver(policy, max_age=plan['maxAge'], max_skew=plan['maxSkew'])
    executor = BoundedActionExecutor(output / 'policy.sqlite', port, catalog, clock=port, poll_interval=.05)
    candidates = None
    active = None
    close = None
    actions = []
    votes = []
    latest = None
    last_pair = -1.
    control = VisualControl(lambda: latest, plan['maxAge'], plan['maxSkew'], clock=port.monotonic,
                            dispatch_reserve=plan.get('minDispatchVisualReserve', 0.))

    def collect():
        nonlocal latest, last_pair
        side, near = world.pair(after=last_pair)
        latest = observer.observe(side, near, now=world.monotonic(), active=active,
                                  candidates=candidates, close=close)
        last_pair = dict(external=side['sourceAt'], gripper=near['sourceAt'])
        index = len(votes)
        votes.append(latest)
        with (output / 'decisions.jsonl').open('a') as stream:
            stream.write(json.dumps(latest, allow_nan=False) + '\n')
        for name, frame in [('external', side), ('gripper', near)]:
            frame['image'].save(output / f'{index:03}-{name}.png')

    def sleep(seconds):
        # Each step advances sensors and the finite output deadline together.
        port.sleep(max(.05, seconds))
        collect()

    def off_pose():
        if port.active is not None:
            raise ValueError('simulation_output_active')
        return port.shoulder_angle(), world.monotonic()

    def on_off_pose(labels, boundary):
        nonlocal candidates, last_pair
        candidates = dict(after=boundary, labels=labels)
        previous = last_pair if isinstance(last_pair, dict) else {
            name: last_pair for name in ('external', 'gripper')}
        last_pair = {name: max(previous[name], boundary) for name in ('external', 'gripper')}

    def on_active(request, vote, acknowledged):
        nonlocal active
        active = None if request is None else dict(
            commandId=request['commandId'], after=acknowledged,
            action=dict(label=vote['action'], startFeatures=vote['features']))

    def record(result):
        nonlocal close
        actions.append(dict(result, simulation=True))
        with (output / 'actions.jsonl').open('a') as stream:
            stream.write(json.dumps(actions[-1], allow_nan=False) + '\n')
        if (result.get('actionLabel') == 'gripper/close' and result['executionState'] == 'known_terminal'
                and not result.get('closeTransitionBlocked')):
            close = dict(after=result['action']['outputOffHostBounds']['latest'], receipt=result)

    # The executor's wait calls also collect fresh active-motion observations.
    executor.clock = SimpleNamespace(monotonic=port.monotonic, sleep=sleep)
    try:
        on_off_pose(catalog.eligible_at(port.shoulder_angle()), world.monotonic())
        for _ in range(decisions):
            sleep(.1)
        outcome = 'observation_only'
        if max_actions:
            outcome = run_actions(control, catalog, executor, port.boot, off_pose, max_actions,
                                  record, sleep=sleep, on_active=on_active, on_off_pose=on_off_pose,
                                  terminal_pick=terminal_pick,
                                  finish_after=('shoulder/up' if terminal_pick else
                                                'elbow/up' if 'developmentPick' in plan else None))
            if actions and actions[-1]['executionState'] == 'known_terminal':
                boundary = world.monotonic()
                on_off_pose(catalog.eligible_at(port.shoulder_angle()), boundary)
                for _ in range(2):
                    sleep(.1)
                    if not usable(latest, boundary, world.monotonic(), plan['maxAge'], plan['maxSkew']):
                        raise ValueError('simulation_post_off_observation_invalid')
        return dict(decisions=votes, actions=actions, simulation=True, outcome=outcome,
                    terminalPickVerification=terminal_pick,
                    observationFaultChecks=observation_fault_checks(
                        policy, plan, world.pair(after=0), candidates, world.monotonic()),
                    completedAutonomousPick=False,
                    limitation='camera_geometry_and_contact_need_independent_validation')
    finally:
        port.close()
        executor.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plan', type=Path)
    parser.add_argument('--decisions', type=int, default=6)
    parser.add_argument('--max-actions', type=int, default=0)
    parser.add_argument('--engine-deadline', action='store_true',
                        help='동일 옵션 world의 엔진 유한 출력 영수증 사용(표준 계수 .001 전용)')
    parser.add_argument('--coefficient', type=float, default=.001,
                        help='표준 URDF 방향에 적용할 양의 임시 rad/s/PWM 크기')
    args = parser.parse_args()
    if not 2 <= args.decisions <= 100 or not 0 <= args.max_actions <= 20:
        parser.error('decisions 2..100, max-actions 0..20 범위가 필요합니다')
    try:
        coefficients = standard_motor_coefficients(args.coefficient)
        if args.engine_deadline and args.coefficient != .001:
            raise ValueError('engine_deadline_requires_standard_coefficient')
        plan = prepared = raw = None
        if args.plan:
            raw = args.plan.read_bytes()
            plan = json.loads(raw)
            prepared = prepare_policy_plan(plan, args.max_actions)
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
        parser.error(str(exc))
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    world = GazeboEngineWorld() if args.engine_deadline else GazeboWorld()
    world.step(.2)
    for name, frame in zip(('external', 'gripper'), world.pair(after=0)):
        frame['image'].save(output / (name + '.png'))
    result = dict(schemaVersion='motionbrain.gazebo_policy_validation.v1', simulation=True,
                  serverLogDirectory=os.environ.get('MOTIONBRAIN_GAZEBO_SERVER_LOGS'),
                  coefficients=coefficients, calibratedDynamics=False,
                  engineDeadline=args.engine_deadline,
                  contractChecks=contract_checks(world, output, coefficients))
    if args.plan:
        result['planSha256'] = hashlib.sha256(raw).hexdigest()
        result['policy'] = policy_run(world, plan, output, coefficients, args.decisions, args.max_actions,
                                      prepared=prepared)
    write(output / 'result.json', result)
    passed = all(row['passed'] for row in result['contractChecks'])
    if 'policy' in result:
        passed = passed and all(row['passed'] for row in result['policy']['observationFaultChecks'])
    print(json.dumps(dict(contractChecksPassed=passed, result=str(output / 'result.json'),
                          policyActions=len(result.get('policy', {}).get('actions', [])))))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())

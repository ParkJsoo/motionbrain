#!/usr/bin/env python3
"""Run a finite two-camera policy session on the selected capture volume."""
from contextlib import ExitStack, contextmanager, nullcontext
import argparse
import hashlib
import json
import multiprocessing
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from learning.action_execution import (BoundedActionExecutor, SEQUENCE_PROFILE, SEQUENCE_V2,
                                       V2_M4_DESCENT_PERCENT, finite, v2_m4_scale_matches)
from learning.action_lookup_worker import ActionLookupWorker
from learning.approach_selection import approach_mode, exclusions, verify_history
from learning.v2_read_stream import endpoint as stream_endpoint
from learning.action_port import BoundedActionHTTP
from learning.artifacts import _decode_json
from learning.attended_collection_profile import ordinary_output_limits
from learning.autonomous_output import LiveApproachCatalog
from learning.device_adapter import _object
from learning.dual_view_capture import (CaptureActivity, capture, load_policy, publish_candidates,
                                        publish_close_context, side_sample_fps, verified)
from learning.dual_view_policy import Catalog, GripperDispatchGate, PoseRejected, VisualControl, run_actions
from learning.external_media import _mount_fd
from learning.instruction_guard import PARTIAL_RELEASE, instruction_hold
from learning.joint_timing import APPROACH_LIMITS, BRAKING_PROFILES, check_joint_timing
from learning import shoulder_entry_measurement, wrist_response_measurement
from learning.supervised_transport import SequencePort


LEFT_REVIEW_POLICY = 'f6522f7dac34794fb01eaa5d7b017ebc8dbb55e4426beb08b60970c67df778bf'


def stream_enabled(plan):
    enabled = plan.get('v2ReadStream', False)
    if type(enabled) is not bool or enabled and (
            plan.get('controllerProfile') != SEQUENCE_V2 or plan.get('asyncActionLookup') is not True
            or plan.get('recoverCancelledReads', False) is not False):
        raise ValueError('invalid_v2_read_stream')
    if enabled:
        stream_endpoint(plan['controllerUrl'])
    return enabled


def live_catalog(plan, profiles, *, policy=None):
    restricted = exclusions(plan)
    if 'm3Agreement' in plan:
        from learning.m3_agreement import AgreementCatalog
        catalog = AgreementCatalog(plan, profiles, policy or load_policy(plan))
    elif 'lateralOnlyTrial' in plan:
        from learning.joint_timing import NEAR_PROFILE, ONSET_MS
        from learning.pick_approach_audit import policy_digest
        early = plan['lateralOnlyTrial'] == 'left_review_v1'
        if ((plan['lateralOnlyTrial'] is not True and not early) or plan.get('controllerProfile') != SEQUENCE_V2
                or plan.get('jointTiming') != NEAR_PROFILE or type(plan.get('maxActions')) is not int
                or plan['maxActions'] != 1 or set(profiles) != set(ONSET_MS)
                or profiles != execution_profiles(plan) or 'tableGrip' in plan or 'phase1M3Pilot' in plan):
            raise ValueError('invalid_lateral_trial')
        if early and (plan.get('overlapPoseWithCapture') is not True or policy_digest(plan) != LEFT_REVIEW_POLICY):
            raise ValueError('left_review_policy_mismatch')
        catalog = LiveApproachCatalog(profiles)
        catalog.lateral_only_trial = True
        catalog.left_edge_review = early
    elif 'phase1M3Pilot' in plan:
        from learning.phase1_m3 import M3PilotCatalog
        policy = policy or load_policy(plan)
        catalog = M3PilotCatalog(plan, profiles, policy)
    elif 'tableGrip' in plan:
        from learning.table_grip import REGRIP, TableGripCatalog
        if profiles != plan['profiles']:
            raise ValueError('table_grip_contract_mismatch')
        if plan['tableGrip']['action'] == REGRIP:
            from learning.table_regrip import RegripCatalog
            catalog = RegripCatalog(plan, policy=policy)
        elif 'cancelledClose' in plan['tableGrip']:
            from learning.partial_release import PartialReleaseCatalog
            catalog = PartialReleaseCatalog(plan)
        else:
            catalog = TableGripCatalog(plan)
    else:
        catalog = LiveApproachCatalog(profiles, excluded=restricted)
    if not getattr(catalog, 'depth', None):
        catalog.timings = check_joint_timing(plan, profiles)
    profile = plan.get('controllerProfile', 'dual_view_timer_v1')
    if profile not in ('dual_view_timer_v1', SEQUENCE_PROFILE, SEQUENCE_V2):
        raise ValueError('unsupported_controller_profile')
    if profile != SEQUENCE_V2 and any(
            cmd['motor'] == 4 and cmd['percent'] < 75 for cmd, _, _ in catalog.profiles.values()):
        raise ValueError('legacy_shoulder_percent_unavailable')
    if profile in (SEQUENCE_PROFILE, SEQUENCE_V2):
        if (plan.get('poseAwareCandidates') is not True or 'responsePolicy' not in plan
                or plan.get('asyncActionLookup') is not True or 'developmentPick' in plan
                or 'm3ApproachMeasurement' in plan):
            raise ValueError('invalid_sequence_approach_plan')
        catalog.sequence_mode = profile == SEQUENCE_PROFILE
        catalog.sequence_v2 = profile == SEQUENCE_V2
        if catalog.sequence_v2:
            from learning.sequence_approach import DIRECTIONS
            from learning.v2_stream_maintenance import http_receipts_enabled
            catalog.http_receipts = http_receipts_enabled(plan, profiles)
            if (not profiles or ('tableGrip' not in plan and set(profiles) - set(DIRECTIONS))
                    or any(plan.get(key) is not True for key in ('useDevicePoseLimits', 'ackAlignedGripperCapture'))
                    or plan.get('recoverCancelledReads', False) is not False
                    or not finite(plan.get('minDispatchVisualReserve')) or plan['minDispatchVisualReserve'] < .4
                    or any(not finite(plan.get(k)) or not 0 < plan[k] <= .69 for k in ('maxAge', 'maxSkew'))
                    or any(v[0]['motor'] == 4 for v in catalog.profiles.values())
                    and catalog.default_speed not in V2_M4_DESCENT_PERCENT):
                raise ValueError('invalid_v2_approach_plan')
            if plan.get('jointTiming') in BRAKING_PROFILES:
                policy = policy or load_policy(plan)
                catalog.brake_band = policy.center_band
                catalog.standard_approach = type(catalog) is LiveApproachCatalog and plan['jointTiming'] in APPROACH_LIMITS
                catalog.motion = getattr(policy, 'motion', None)
                catalog.approach_mode = approach_mode(plan)
                catalog.predictive_approach = catalog.approach_mode == 'prediction'
                if catalog.approach_mode and APPROACH_LIMITS[plan['jointTiming']].clearance == 'elbow/up':
                    from learning.v2_stream_maintenance import check_stream_plan
                    check_stream_plan(plan, profiles)
                    if plan.get('v2ReadStream') is not True and not catalog.http_receipts:
                        raise ValueError('timed_approach_lookup_required')
                if 'motionReferences' in plan and catalog.motion is None:
                    raise ValueError('prediction_policy_required')
                if catalog.timings.get('shoulder/down', {}).get('visualServo'):
                    catalog.descent_limits = policy.descent_limits
    return catalog


def review_edge_motion(root, config, catalog, outcome):
    """촬영 종료 후 판독한다. 원래 보류를 통과시키거나 다음 출력을 요청하지 않는다."""
    from learning.edge_motion import review
    observed = getattr(catalog, 'edge_observations', None)
    if observed:
        command, before, after = observed
        report = review(root, config, before, after)
        with (root/'edge-motion.json').open('x') as evidence:
            json.dump(dict(report, commandId=command, originalOutcome=outcome), evidence, allow_nan=False)
        if report['motionVerified']:
            return outcome
    return 'edge_precision_unverified' if outcome == 'phase1_m3_observed' else outcome


def publish_observation_pose(catalog, angle, checked_at, publish):
    """무구동 관측에도 재파지의 첫 단계 후보와 실제 정렬 이력을 전달한다."""
    if getattr(catalog, 'regrip', False) is True:
        labels = catalog.menu(None, angle)
        if catalog.path is not None:
            from learning.regrip_path import motion_samples
            return publish(labels, checked_at, alignment_history=motion_samples(catalog.history))
    else:
        labels = catalog.eligible_at(angle)
    if getattr(catalog, 'standard_approach', False) is True:
        return publish(labels, checked_at, angle=angle)
    return publish(labels, checked_at)


class IdlePose:
    def __init__(self, port, boot, *, shoulder_entry=False, state='ARMED', boundary_margin=4):
        self.port, self.boot, self.cursor = port, boot, None
        self.shoulder_entry = shoulder_entry
        self.state = state
        self.boundary_margin = boundary_margin

    def __call__(self):
        if self.shoulder_entry:
            with self.port._deadline():
                status = _object(self.port.transport.get('controller', '/status')[0])
            shoulder = status['shoulderAngle']
            if (shoulder.get('motorDefaultSpeed') != shoulder_entry_measurement.DEFAULT_SPEED
                    or shoulder.get('boundedDownCorrectionEnabled') is not False
                    or shoulder.get('manualCalibrationUnlock') is not False):
                raise ValueError('shoulder_measurement_output_limit_unverified')
        with self.port._deadline():
            receipt, _ = self.port.transport.get('controller', '/collection_status')
        s = _object(receipt)
        proof, motors = s.get('outputProof', {}), s.get('motors', {})
        cursor = proof.get('sequenceAfter')
        if (s.get('schemaVersion') != 'collection.v1' or s.get('state') != self.state
                or proof.get('bootId') != self.boot or proof.get('schemaVersion') != 'driver_cursor.v1'
                or proof.get('stable') is not True or type(cursor) is not int or not 0 <= cursor < 2**32
                or type(proof.get('sequenceBefore')) is not int or proof['sequenceBefore'] != cursor
                or self.cursor is not None and self.cursor != cursor
                or set(motors) != {f'M{i}' for i in range(1, 6)}
                or any(m.get('enabled') is not False or type(m.get('speed')) is not int
                       or m['speed'] != 0 for m in motors.values())):
            raise ValueError('all_off_epoch_unverified')
        self.cursor = cursor
        return SequencePort._shoulder_angle(s, boundary_margin=self.boundary_margin), receipt['receivedMonotonic']


def execution_profiles(plan, *, shoulder_measurement=False):
    device_pose_only = plan.get('useDevicePoseLimits', False)
    if type(device_pose_only) is not bool or (device_pose_only and (
            shoulder_measurement or 'responsePolicy' not in plan or 'developmentPick' in plan)):
        raise ValueError('invalid_device_pose_limits_mode')
    if shoulder_measurement:
        return shoulder_entry_measurement.validate_plan(plan)
    if device_pose_only:
        # Old pick plans can still carry start ranges recorded for calibration.
        # The model uses the exact learned command; only actual device limits
        # and the live submission guards apply during an ordinary pick.
        return {label: {key: value for key, value in profile.items() if key != 'shoulderRangeDeg'}
                for label, profile in plan['profiles'].items()}
    return plan['profiles']


@contextmanager
def capture_parent(plan):
    parent = Path(plan['captureRoot'])
    storage = plan.get('captureStorage', 'external')
    if storage == 'local':
        base = ROOT / '.local'
        if (base not in parent.parents or parent.resolve(strict=True) != parent
                or not parent.is_dir() or parent.stat().st_dev != ROOT.stat().st_dev):
            raise ValueError('local_capture_root_changed')
        yield parent
    elif storage == 'external':
        mount = Path(plan['mount'])
        fd = _mount_fd(mount, plan['volumeUuid'], ROOT)
        try:
            if (not parent.is_relative_to(mount) or parent.resolve(strict=True) != parent
                    or parent.stat().st_dev != os.fstat(fd).st_dev):
                raise ValueError('external_capture_root_changed')
            yield parent
        finally:
            os.close(fd)
    else:
        raise ValueError('invalid_capture_storage')


class _SideNotReady(Exception):
    """The V2 capture failed or timed out before the first OFF handshake."""


class _CaptureStop:
    """Single-writer flag shared between the controller and the collector."""
    def __init__(self, context):
        self._flag = context.RawValue('B', 0)

    def set(self):
        self._flag.value = 1

    def clear(self):
        self._flag.value = 0

    def is_set(self):
        return self._flag.value != 0

    def wait(self, timeout):
        deadline = time.monotonic() + timeout
        while not self.is_set():
            left = deadline - time.monotonic()
            if left <= 0:
                return False
            time.sleep(min(.005, left))
        return True


def _stop_capture(child):
    """Return a failure reason when the collector failed or needed a signal."""
    if child.pid is None:
        return None
    # Allow an in-flight frame and the recorder's normal finalization to finish.
    child.join(timeout=10)
    if not child.is_alive():
        return 'capture_process_failed' if child.exitcode != 0 else None
    child.terminate()
    child.join(timeout=1)
    if not child.is_alive():
        return 'capture_terminated'
    child.kill()
    child.join(timeout=1)
    return 'capture_unreaped' if child.is_alive() else 'capture_killed'


def _stop_viewer(viewer):
    viewer.terminate()
    try:
        viewer.wait(timeout=6)
    except subprocess.TimeoutExpired:
        viewer.kill()
        viewer.wait(timeout=2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    modes = parser.add_mutually_exclusive_group()
    parser.add_argument('--live-observation', action='store_true',
                        help='observe from validated memory while archiving both views asynchronously')
    modes.add_argument('--observe', action='store_true')
    parser.add_argument('--check-close', action='store_true',
                        help='V2 일반 접근 --observe 종료 후 원본에서 닫기 조건을 대조한다. 구동 허가 없음')
    parser.add_argument('--yolo-observer', type=Path,
                        help='compare external detections with --observe decisions in a separate process')
    modes.add_argument('--execute', action='store_true')
    parser.add_argument('--collect-reference', action='store_true',
                        help='별도 고정한 기준 시험에만 사용한다. 실행에는 --execute와 계획 해시도 필요하다.')
    parser.add_argument('--m3-agreement', action='store_true',
                        help='두 위치 추정이 일치하는 고정 장면의 M3 단발 접근')
    modes.add_argument('--replay-approach', action='store_true',
                       help='compare stationary approach votes in decisions.jsonl next to the saved plan, offline')
    modes.add_argument('--replay-commands', action='store_true',
                       help='also reconcile recorded approach commands with feedback and output logs, offline')
    parser.add_argument('--replay-exclude', help='omit one approach candidate from the offline start comparison only')
    parser.add_argument('--allow-observation-stop', action='store_true',
                        help='allow an empty stop-observation file in this capture directory to finish --observe')
    parser.add_argument('--confirm-plan-sha256')
    parser.add_argument('--lateral-only-trial', action='store_true',
                        help='V2 여섯 방향 판단을 유지하고 M5만 한 번 허용')
    parser.add_argument('--phase1-m3-pilot', action='store_true',
                        help='고정 V2 접근 정책의 M3 하강 단발 수집 검사 전용')
    parser.add_argument('--measure-shoulder-entry', action='store_true',
                        help='use the separately gated single shoulder calibration step')
    parser.add_argument('--measure-powered-elbow', action='store_true',
                        help='one wired, monitored 540 ms elbow response on dual_view_timer_v1')
    response_modes = parser.add_mutually_exclusive_group()
    response_modes.add_argument('--measure-elbow-response', action='store_true',
                                help='use one separately gated short elbow calibration step')
    response_modes.add_argument('--measure-wrist-response', action='store_true',
                        help='use one separately gated short wrist calibration step')
    parser.add_argument('--rerun-url', help='display these same collected frames in an existing Rerun viewer')
    parser.add_argument('--part-overlay', action='store_true', help='show part contours and landmarks in the Rerun viewer')
    parser.add_argument('--rviz-trace', type=Path, help='write a read-only RViz trace under .local')
    args = parser.parse_args(argv)
    if args.check_close and (not args.observe or args.live_observation or args.yolo_observer):
        parser.error('--check-close requires --observe with the disk recorder only')
    if args.yolo_observer and (not args.observe or args.live_observation):
        parser.error('--yolo-observer requires --observe with the disk recorder')
    if args.live_observation and (not args.observe or args.rerun_url or args.rviz_trace):
        parser.error('--live-observation requires --observe without file-based viewers')
    if args.replay_exclude is not None and not args.replay_approach:
        parser.error('--replay-exclude requires --replay-approach')
    if args.allow_observation_stop and not args.observe:
        parser.error('--allow-observation-stop requires --observe')
    if args.part_overlay and not args.rerun_url:
        parser.error('--part-overlay requires --rerun-url')
    if args.rviz_trace and not args.rviz_trace.resolve().is_relative_to(ROOT / '.local'):
        parser.error('--rviz-trace must be under .local')
    raw = args.plan.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    p = _decode_json(raw)
    collection = approach_mode(p) == 'collection'
    if args.collect_reference != collection:
        parser.error('reference_collection_requires_explicit_mode_and_plan')
    if args.m3_agreement != ('m3Agreement' in p) or (args.m3_agreement and (
            args.live_observation or args.yolo_observer or args.replay_approach or args.replay_commands)):
        parser.error('m3_agreement_requires_explicit_mode_and_disk_plan')
    if 'm3BrakeObserver' in p and (not args.observe or args.live_observation or args.yolo_observer):
        parser.error('m3BrakeObserver requires --observe with recorded frames only')
    if args.lateral_only_trial != ('lateralOnlyTrial' in p) or (args.lateral_only_trial and (
            args.phase1_m3_pilot or args.measure_powered_elbow or args.measure_shoulder_entry
            or args.measure_wrist_response or args.measure_elbow_response
            or args.replay_commands or args.replay_approach)):
        parser.error('lateral_trial_requires_explicit_mode_and_plan')
    if (args.phase1_m3_pilot != ('phase1M3Pilot' in p)
            or args.phase1_m3_pilot and (args.measure_powered_elbow or args.measure_shoulder_entry
                                         or args.measure_wrist_response or args.measure_elbow_response
                                         or args.replay_commands or args.replay_approach)):
        parser.error('phase1_m3_requires_explicit_mode_and_plan')
    grip = p.get('tableGrip')
    recovery = isinstance(grip, dict) and 'cancelledClose' in grip
    instruction = p.get('taskInstruction')
    if (p.get('controllerProfile') == SEQUENCE_V2 or recovery
            or isinstance(instruction, str) and instruction.strip() == PARTIAL_RELEASE):
        reason = (instruction_hold(instruction, p.get('profiles'), partial_release=recovery)
                  if p.get('controllerProfile') == SEQUENCE_V2 else 'instruction_unsupported')
        if reason:
            print(json.dumps(dict(planSha256=digest, action='hold', reason=reason, commissioned=[],
                                  controlEligible=False)), flush=True)
            return 1
    screened = 'vlmStart' in p
    if screened:
        from learning.vlm_start import validate
        validate(p)
        if args.replay_approach or args.replay_commands or args.live_observation or args.yolo_observer:
            parser.error('vlmStart requires a new session with the disk recorder')
    if args.replay_approach or args.replay_commands:
        from learning.approach_replay import replay_approach, replay_commands, observed_changes
        if (p.get('poseAwareCandidates') is not True or 'responsePolicy' not in p
                or p.get('terminalPickVerification') or 'developmentPick' in p
                or any(key.endswith('Measurement') for key in p)
                or args.measure_shoulder_entry or args.measure_powered_elbow
                or args.measure_wrist_response or args.measure_elbow_response):
            parser.error('replay requires an ordinary pose-aware response plan')
        root = args.plan.resolve().parent
        decisions = (root/'decisions.jsonl').read_bytes()
        rows = [_decode_json(line) for line in decisions.splitlines()]
        policy = load_policy(p)
        report = replay_approach(p, policy, rows, session=root.name, excluded=args.replay_exclude)
        if args.replay_commands:
            actions = (root/'actions.jsonl').read_bytes()
            replay_catalog = Catalog(execution_profiles(p), excluded=exclusions(p))
            commands = replay_commands(p, policy, replay_catalog, rows, report,
                                       [_decode_json(line) for line in actions.splitlines()])
            report.update(scope='offline_recorded_approach', commands=commands,
                          observedChanges=observed_changes(p, rows, commands),
                          actionsSha256=hashlib.sha256(actions).hexdigest())
        report.update(planSha256=digest, decisionsSha256=hashlib.sha256(decisions).hexdigest())
        print(json.dumps(report, allow_nan=False))
        return 0
    if args.measure_shoulder_entry != ('shoulderEntryMeasurement' in p):
        raise ValueError('shoulder_entry_measurement_requires_explicit_mode_and_plan')
    if (args.measure_wrist_response != ('wristResponseMeasurement' in p)
            or (args.measure_wrist_response and args.measure_shoulder_entry)):
        raise ValueError('wrist_response_measurement_requires_explicit_mode_and_plan')
    if (args.measure_elbow_response != ('elbowResponseMeasurement' in p)
            or (args.measure_elbow_response and args.measure_shoulder_entry)):
        raise ValueError('elbow_response_measurement_requires_explicit_mode_and_plan')
    short_joint = 'elbow' if args.measure_elbow_response else 'wrist' if args.measure_wrist_response else None
    short_measured = f'{short_joint}_response_measured'
    profiles = execution_profiles(p, shoulder_measurement=args.measure_shoulder_entry)
    if short_joint:
        profiles = wrist_response_measurement.profiles(p, elbow=args.measure_elbow_response)
    compare_goals = p.get('compareApproachGoals', False)
    if type(compare_goals) is not bool or (compare_goals and (
            not args.observe or args.measure_shoulder_entry or short_joint
            or 'responsePolicy' not in p or 'developmentPick' in p)):
        raise ValueError('approach_goal_comparison_requires_observation')
    boundary_margin = 0 if p.get('useDevicePoseLimits') else 4
    pose_aware = p.get('poseAwareCandidates', False)
    if type(pose_aware) is not bool or (pose_aware and (
            args.measure_shoulder_entry or 'responsePolicy' not in p or 'developmentPick' in p)):
        raise ValueError('invalid_pose_aware_candidates')
    terminal_pick = p.get('terminalPickVerification', False)
    if type(terminal_pick) is not bool or (terminal_pick and (
            not pose_aware or not p.get('useDevicePoseLimits') or set(profiles) != {'gripper/close', 'shoulder/up'}
            or p['maxActions'] != 2 or short_joint or args.measure_shoulder_entry or compare_goals
            or any(p.get(key) is not True for key in
                   ('ackAlignedGripperCapture', 'asyncActionLookup', 'refreshExpiredDispatch')))):
        raise ValueError('terminal_pick_requires_close_lift_plan')
    recover_cancel_reads = p.get('recoverCancelledReads', False)
    if type(recover_cancel_reads) is not bool or (recover_cancel_reads and (
            not pose_aware or short_joint or args.measure_shoulder_entry
            or any(p.get(key) is not True for key in
                   ('ackAlignedGripperCapture', 'asyncActionLookup', 'refreshExpiredDispatch')))):
        raise ValueError('cancel_read_recovery_requires_fresh_pose_aware_execution')
    if 'forearmApproachObserver' in p and not args.observe:
        parser.error('forearmApproachObserver requires --observe')
    if 'wristHeightProposal' in p and (not args.observe or 'developmentPick' not in p):
        parser.error('wristHeightProposal requires --observe and developmentPick')
    if 'phaseObserver' in p and 'developmentPick' not in p and not args.observe:
        parser.error('phaseObserver requires --observe')
    fps = side_sample_fps(p, disk_observation=args.observe and not (
        args.live_observation or args.yolo_observer))
    sync_dispatch = p.get('syncDispatchToFrame', False)
    if type(sync_dispatch) is not bool:
        raise ValueError('invalid_dispatch_sync')
    ack_aligned_capture = p.get('ackAlignedGripperCapture', False)
    if type(ack_aligned_capture) is not bool or (ack_aligned_capture and sync_dispatch):
        raise ValueError('invalid_gripper_dispatch_alignment')
    overlap_pose = p.get('overlapPoseWithCapture', False)
    if type(overlap_pose) is not bool or (overlap_pose and not ack_aligned_capture):
        raise ValueError('overlapping_pose_requires_ack_alignment')
    async_lookup = p.get('asyncActionLookup', False)
    stream = stream_enabled(p)
    if stream:
        from learning.v2_stream_maintenance import check_stream_plan
        check_stream_plan(p, profiles)
    if type(async_lookup) is not bool:
        raise ValueError('invalid_async_action_lookup')
    if 'gripperSerial' in p:
        from learning.gripper_uart import check_config
        check_config(p['gripperSerial'], boot=p.get('gripperBootId'))
    # 제어기 조회 주기는 유지하고, 그 사이 도착한 영상 정지 판단을 먼저 읽는다.
    braking = p.get('jointTiming') in BRAKING_PROFILES
    fast_feedback = async_lookup and (short_joint == 'wrist' or
                                      (ack_aligned_capture and ('gripperSerial' in p or braking)))
    feedback_interval = .02 if fast_feedback else None
    refresh_expired_dispatch = p.get('refreshExpiredDispatch', False)
    if type(refresh_expired_dispatch) is not bool:
        raise ValueError('invalid_dispatch_refresh')
    dispatch_reserve = p.get('minDispatchVisualReserve', 0.)
    if dispatch_reserve and not ack_aligned_capture:
        raise ValueError('dispatch_visual_reserve_requires_ack_alignment')
    policy = load_policy(p)
    if args.measure_powered_elbow != ('poweredElbowMeasurement' in p):
        raise ValueError('powered_elbow_requires_explicit_mode_and_plan')
    controller_profile = p.get('controllerProfile', 'dual_view_timer_v1')
    if args.check_close:
        from learning.sequence_approach import SequenceApproachPolicy as ApproachPolicy
        from learning.visual_servo import VisualServo
        if (controller_profile != SEQUENCE_V2 or type(policy) not in (ApproachPolicy, VisualServo)
                or any(k in p for k in ('phase1M3Pilot', 'm3Agreement', 'lateralOnlyTrial', 'tableGrip'))):
            parser.error('--check-close requires a standard V2 approach')
    if controller_profile != 'dual_view_timer_v1' and (
            args.measure_powered_elbow or args.measure_shoulder_entry or short_joint):
        raise ValueError('sequence_measurement_unsupported')
    if args.measure_powered_elbow:
        from learning import powered_elbow_measurement as powered
        catalog = powered.PoweredElbowCatalog(p, profiles)
    elif args.measure_shoulder_entry or short_joint:
        # These explicit modes already restrict the catalog to one exact measurement.
        catalog = Catalog(profiles)
    else:
        catalog = live_catalog(p, profiles, policy=policy)
    verified(Path(p['helper']), p['helperSha256'])
    if (type(p['seconds']) is not int or not 2 <= p['seconds'] <= 120 or
            type(p['maxActions']) is not int or not 1 <= p['maxActions'] <= 32):
        raise ValueError('invalid_session_budget')
    ctx = multiprocessing.get_context('spawn')
    mailbox = ctx.Array('c', 16384 if 'motionReferences' in p else 8192)

    def latest():
        lock = mailbox.get_lock()
        if not lock.acquire(timeout=.02):
            return {'fault': True, 'action': 'hold'}
        try:
            data = mailbox.get_obj().value
        finally:
            lock.release()
        return json.loads(data) if data else None

    control_type = powered.PoweredElbowControl if args.measure_powered_elbow else VisualControl
    control = control_type(latest, p['maxAge'], p['maxSkew'], dispatch_reserve=dispatch_reserve)
    grip = getattr(catalog, 'table_grip', False) is True
    blocked = {'gripper/close': 'return_path_unavailable'} if 'gripper/close' in catalog.profiles and not grip else {}
    output = None
    if isinstance(catalog, LiveApproachCatalog):
        blocked.update({label: 'interrupted_approach_direction' for label in catalog.excluded})
        checks = catalog.review()
        for label, timing in catalog.timings.items():
            checks[label]['jointTiming'] = timing
        violations = {label: check['violations'] for label, check in checks.items() if check.get('violations')}
        for label, reasons in violations.items():
            blocked.setdefault(label, reasons[0])
        output = dict(limits=ordinary_output_limits(), directions=checks, compatible=not violations)
    if getattr(catalog, 'timings', {}).get('elbow/up', {}).get('preemptiveClearance'):
        blocked.update({label: 'preemptive_clearance_requires_elbow_up'
                        for label in catalog.profiles if label != 'elbow/up'})
        if not policy.clearance_trials:
            blocked['elbow/up'] = 'preemptive_reference_missing'
    if args.phase1_m3_pilot:
        blocked.update({label: 'phase1_m3_target_required' for label in catalog.profiles if label != catalog.target})
    if args.m3_agreement:
        blocked.update({label: 'm3_agreement_target_required' for label in catalog.profiles if label != 'elbow/down'})
    if args.lateral_only_trial:
        blocked.update({label: 'lateral_trial_requires_base' for label, (cmd, _, _) in catalog.profiles.items()
                        if cmd['motor'] != 5})
        if catalog.left_edge_review:
            blocked['base/right'] = 'left_review_requires_base_left'
    standard_approach = getattr(catalog, 'standard_approach', False) is True
    validation = None
    if standard_approach and not collection:
        from learning.approach_outcome import preflight
        validation, unsupported = preflight(catalog)
        for label, reason in unsupported.items():
            blocked.setdefault(label, reason)
    print(json.dumps(dict(planSha256=digest, sideSampleFps=fps, syncDispatchToFrame=sync_dispatch,
                          ackAlignedGripperCapture=ack_aligned_capture, asyncActionLookup=async_lookup,
                          overlapPoseWithCapture=overlap_pose, v2ReadStream=stream,
                          asyncFeedbackIntervalMs=20 if fast_feedback else None,
                          refreshExpiredDispatch=refresh_expired_dispatch,
                          minDispatchVisualReserve=control.dispatch_reserve,
                          demonstrated=sorted(set(policy.labels)),
                          autonomousOutput=output, motionValidation=validation, referenceCollection=collection,
                          commissioned=([] if output and not output['compatible'] else
                                        sorted(catalog.profiles.keys() - blocked.keys())),
                          executionBlocked=blocked)), flush=True)
    if output and not output['compatible'] and not args.observe:
        # Never remove one vote and silently execute another. No capture, journal or device I/O.
        return 1
    if not (args.observe or args.execute):
        return 0
    if args.execute and standard_approach and not catalog.profiles.keys() - blocked.keys():
        return 1
    if args.execute and blocked.get('elbow/up') == 'preemptive_reference_missing':
        return 1
    if args.execute and (args.confirm_plan_sha256 != digest or not catalog.profiles
                         or not os.environ.get('MOTIONBRAIN_HTTP_TOKEN')):
        raise ValueError('execution_requires_confirmed_plan_profiles_and_token')
    with capture_parent(p) as parent, ExitStack() as observers:
        session = uuid.uuid4().hex
        root = parent/session
        root.mkdir(mode=0o700)
        (root/'plan.json').write_bytes(raw)
        print(root, flush=True)
        finish_observer = None
        advice_buffer = None
        if args.yolo_observer:
            from tools.observe_policy_yolo import observer
            from learning.yolo_advice import AdviceBuffer, SequenceApproachPolicy
            if type(policy) is SequenceApproachPolicy:
                advice_buffer = AdviceBuffer(ctx)
            finish_observer = observers.enter_context(observer(
                ctx, root, args.yolo_observer, ready=_CaptureStop(ctx), finished=_CaptureStop(ctx),
                advice_buffer=advice_buffer))
        stop = _CaptureStop(ctx)
        use_response = 'responsePolicy' in p
        close_context = ctx.Array('c', 8192) if use_response else None
        active_context = ctx.Array('c', 8192) if use_response else None
        candidate_context = ctx.Array('c', 8192) if pose_aware else None
        side_ready = (_CaptureStop(ctx) if controller_profile == SEQUENCE_V2 and pose_aware
                      and ack_aligned_capture and (screened or 'gripperSerial' not in p) else None)
        def on_off_pose(labels, verified_off_at, *, alignment_history=None, angle=None):
            publish_candidates(candidate_context, session, p['controllerBootId'], labels, verified_off_at,
                               alignment_history=alignment_history, angle=angle)
        if pose_aware and args.observe:
            read_port = BoundedActionHTTP(p['controllerUrl'], timeout=.6, total_deadline=True)
            read_pose = IdlePose(read_port, p['controllerBootId'], state='IDLE',
                                boundary_margin=boundary_margin)
            angle, checked_at = read_pose()
            if side_ready is None:
                publish_observation_pose(catalog, angle, checked_at, on_off_pose)
        gripper_gate = None
        if args.execute and ack_aligned_capture:
            paused_at = ctx.RawValue('d', 0.) if overlap_pose else None
            refreshing = _CaptureStop(ctx) if controller_profile in (SEQUENCE_PROFILE, SEQUENCE_V2) and refresh_expired_dispatch else None
            requested = _CaptureStop(ctx) if refreshing is not None else ctx.Event()
            paused = _CaptureStop(ctx) if refreshing is not None else ctx.Event()
            gripper_gate = GripperDispatchGate(requested, paused, paused_at=paused_at, refreshing=refreshing)
        decision_digest = ctx.RawArray('c', 65) if args.check_close else None
        if args.execute and controller_profile == SEQUENCE_V2 and not grip:
            control.capture_deadline = ctx.RawValue('d', 0.)
        child = ctx.Process(target=capture, args=(p, root, session, stop, mailbox, close_context, active_context),
                            kwargs={'allow_observation_stop':args.allow_observation_stop,'gripper_gate':gripper_gate,
                                    'shoulder_entry':args.measure_shoulder_entry,'candidate_mailbox':candidate_context,
                                    'short_measurement':short_joint, 'live_observation':args.live_observation,
                                    'side_ready':side_ready, 'advice_buffer':advice_buffer,
                                    'observe_only':args.observe, 'decision_digest':decision_digest,
                                    'capture_deadline':control.capture_deadline})
        executor = None
        if args.execute:
            port = BoundedActionHTTP(p['controllerUrl'], token_provider=lambda: os.environ['MOTIONBRAIN_HTTP_TOKEN'],
                                     writes_enabled=True, required_profile=controller_profile, timeout=.6,
                                     total_deadline=True, allow_rolled_history=True)
            with port._deadline():
                capability = port.reader.capability()
            if (capability['bootId'] != p['controllerBootId'] or not capability['enabled']
                    or capability['active'] or capability.get('profile') != controller_profile):
                raise ValueError('dual_view_timer_owner_unavailable')
            if grip and capability.get('graspClose') != 'c105e001':
                raise ValueError('table_grip_firmware_required')
            if grip and catalog.regrip and capability.get('graspRamp') != 'c105e002':
                raise ValueError('grasp_ramp_unavailable')
            if isinstance(catalog, LiveApproachCatalog) and catalog.default_speed is not None:
                if getattr(catalog, 'depth', None) and capability.get('depthDescentMinEighths') != 1684:
                    raise ValueError('extended_depth_grid_unavailable')
                if (catalog.timings.get('shoulder/down', {}).get('visualServo')
                        and capability.get('depthDescentGrid') != 'd3e970a1'):
                    raise ValueError('depth_descent_grid_unavailable')
                # A mixed plan must not move another axis first on an incompatible controller.
                if capability.get('shoulderSpeedBinding') is not True:
                    raise ValueError('shoulder_speed_binding_unavailable')
                if controller_profile == SEQUENCE_V2 and not v2_m4_scale_matches(capability, catalog.default_speed):
                    raise ValueError('shoulder_scale_unavailable')
                with port._deadline():
                    speed = port.reader.status().get('shoulderAngle', {}).get('motorDefaultSpeed')
                if type(speed) is not int or speed != catalog.default_speed:
                    raise ValueError('shoulder_default_speed_changed')
            pose = IdlePose(port, p['controllerBootId'], shoulder_entry=args.measure_shoulder_entry,
                            boundary_margin=boundary_margin)
            pose()
            executor = BoundedActionExecutor(ROOT/'.local'/'dual-view-actions.sqlite', port, catalog, max_polls=200,
                                             async_feedback_interval=feedback_interval)
        def interrupt(signum, frame):
            raise KeyboardInterrupt()
        viewer = None
        trace_viewer = None
        previous = signal.signal(signal.SIGTERM, interrupt)
        try:
            if args.execute and controller_profile == SEQUENCE_V2:
                from learning.m3_sequence_maintenance import check_entry
                check_entry(executor.journal, p['controllerBootId'], pose.cursor)
                if standard_approach:
                    verify_history(p, executor.journal.records())
                if grip:
                    catalog.check_parent(executor.journal, p['controllerBootId'], pose.cursor)
            if args.execute and args.measure_powered_elbow:
                catalog.check_entry(pose.cursor, executor.journal)
            if args.rerun_url:
                viewer_log = (root/'display.jsonl').open('x')
                try:
                    viewer_args = [sys.executable, str(ROOT/'tools/visualization/collector_live.py'),
                                   '--source', str(root), '--rerun-url', args.rerun_url]
                    if args.part_overlay:
                        viewer_args.append('--part-overlay')
                    viewer = subprocess.Popen(viewer_args, stdout=viewer_log)
                finally:
                    viewer_log.close()
            child.start()
            startup_deadline = time.monotonic()+20

            def wait_for_side():
                while child.is_alive() and time.monotonic() < startup_deadline:
                    if side_ready.wait(.01):
                        return
                raise _SideNotReady()

            if args.rviz_trace:
                with (root/'rviz-trace.log').open('x') as trace_log:
                    trace_viewer = subprocess.Popen(
                        [sys.executable, str(ROOT/'tools/visualization/policy_trace.py'),
                         '--source', str(root), '--output', str(args.rviz_trace), '--follow'],
                        stdout=trace_log, stderr=trace_log)
            if args.observe:
                if side_ready is not None:
                    wait_for_side()
                    if screened:
                        angle, checked_at = read_pose()
                    publish_observation_pose(catalog, angle, checked_at, on_off_pose)
                # Allow the full requested recording plus camera startup and recorder teardown.
                child.join(timeout=p['seconds'] + 30)
                outcome = 'observation_timeout' if child.is_alive() else 'observation_finished'
            else:
                measurement_status = None
                if side_ready is None:
                    until = time.monotonic()+20
                    while child.is_alive() and latest() is None and time.monotonic() < until:
                        time.sleep(.05)
                http_receipts = getattr(catalog, 'http_receipts', False) is True
                lookup_context = (ActionLookupWorker(p['controllerUrl'], stream=stream, http_receipts=http_receipts)
                                  if async_lookup else nullcontext())
                with lookup_context as lookup_worker, (root/'actions.jsonl').open('x') as log:
                    if side_ready is not None:
                        # 외부 카메라와 조회 작업자를 함께 준비한다. 첫 OFF 확인은
                        # run_actions에서 그대로 수행하며 영상 두 쌍을 새로 요구한다.
                        wait_for_side()
                    def record(result):
                        nonlocal measurement_status
                        if standard_approach:
                            result = dict(result, approachPlanSha256=digest)
                        if stream:
                            result = dict(result, streamProfile=p['jointTiming'])
                        elif http_receipts:
                            result = dict(result, lookupProfile=p['jointTiming'])
                        log.write(json.dumps(result)+'\n')
                        log.flush()
                        if 'transitionOutputError' in result:
                            return
                        if result['executionState'] == 'known_terminal':
                            pose.cursor = result['action']['outputSequenceBounds']['last']
                            if args.measure_powered_elbow:
                                observed = powered.observe_result(control, pose, result, on_off_pose, catalog)
                                with (root/'powered-elbow.json').open('x') as evidence:
                                    json.dump(observed, evidence, allow_nan=False)
                                measurement_status = ('powered_elbow_verified' if observed['complete'] and observed['timing']['normal']
                                                      else 'powered_elbow_incomplete')
                            if args.measure_shoulder_entry:
                                with (root/'shoulder-entry-measurement.json').open('x') as evidence:
                                    try:
                                        measurement = shoulder_entry_measurement.observe_entry(
                                            control, pose, result, profiles[shoulder_entry_measurement.LABEL]['command'])
                                    except Exception as exc:
                                        json.dump(dict(commandId=result['commandId'], status='post_off_unverified',
                                                       reason=str(exc)), evidence)
                                        raise
                                    json.dump(measurement, evidence, allow_nan=False)
                                    measurement_status = measurement['status']
                            if short_joint:
                                with (root/f'{short_joint}-response-measurement.json').open('x') as evidence:
                                    measurement = wrist_response_measurement.observe_after_off(
                                        control, pose, result, elbow=args.measure_elbow_response)
                                    json.dump(measurement, evidence, allow_nan=False)
                                    measurement_status = measurement['status']
                            if use_response and result['actionLabel'] == 'gripper/open':
                                publish_close_context(close_context, session, p['controllerBootId'], None)
                            if use_response and result['actionLabel'] == 'gripper/close':
                                publish_close_context(close_context, session, p['controllerBootId'], result)
                    on_active = CaptureActivity(active_context, close_context, session, p['controllerBootId'],
                                                gripper_gate, control) if use_response else None
                    side_stop = None
                    if p['external']['viewConfigurationId'] == 'wide-side-manual-20261121':
                        from learning.wide_side_stop import WideSideStop
                        side_stop = WideSideStop(root, p['external'], p['maxAge'])
                    settled_digest = hashlib.sha256()
                    def record_settled(receipt):
                        line = (json.dumps(receipt, allow_nan=False)+'\n').encode()
                        with (root/'settled-pairs.jsonl').open('ab') as evidence:
                            evidence.write(line)
                        settled_digest.update(line)
                    def record_pre_lift(verdict):
                        with (root/'pre-lift.json').open('x') as evidence:
                            json.dump(verdict, evidence, allow_nan=False)
                    outcome = run_actions(control, catalog, executor, p['controllerBootId'], pose, p['maxActions'],
                                          record, on_active=on_active, sync_dispatch=sync_dispatch,
                                          record_pre_lift=record_pre_lift,
                                          record_settled=record_settled if control.capture_deadline is not None else None,
                                          gripper_gate=gripper_gate, side_stop=side_stop,
                                          finish_after=('shoulder/up' if terminal_pick else
                                                        'elbow/up' if 'developmentPick' in p else None),
                                          lookup_worker=lookup_worker, refresh_expired_dispatch=refresh_expired_dispatch,
                                          on_off_pose=on_off_pose if pose_aware else None, terminal_pick=terminal_pick,
                                          recover_cancel_reads=recover_cancel_reads, overlap_pose_with_capture=overlap_pose)
                    if (root/'settled-pairs.jsonl').exists():
                        with (root/'settled-pairs.sha256').open('x') as digest_file:
                            digest_file.write(settled_digest.hexdigest())
                if measurement_status is not None and outcome in ('action_budget', 'device_stopped'):
                    outcome = measurement_status
            if outcome in ('observe_after_lift', 'lift_cancelled'):
                # Retain fresh OFF observations for scoring without issuing further commands.
                child.join(timeout=3)
            viewer_failed = ((viewer is not None and viewer.poll() is not None)
                             or (trace_viewer is not None and trace_viewer.poll() is not None))
        except _SideNotReady:
            outcome = ('vlm_start_held' if screened and (root/'vlm-start.json').exists()
                       else 'external_camera_not_ready')
            viewer_failed = False
        finally:
            with ExitStack() as cleanup:
                cleanup.callback(signal.signal, signal.SIGTERM, previous)
                if executor is not None:
                    cleanup.callback(executor.close)
                if viewer is not None:
                    cleanup.callback(_stop_viewer, viewer)
                if trace_viewer is not None:
                    cleanup.callback(_stop_viewer, trace_viewer)
                stop.set()
                capture_failure = _stop_capture(child)
        if capture_failure == 'capture_process_failed' and args.observe:
            outcome = 'observation_failed'
        elif capture_failure is not None:
            outcome = capture_failure
        elif outcome == 'observation_finished' and finish_observer and not finish_observer():
            outcome = 'yolo_observer_failed'
        if args.check_close and outcome == 'observation_finished':
            from learning.artifacts import StorageError
            from learning.close_transition_replay import audit_observed_approach
            try:
                report = audit_observed_approach(root, plan_sha256=digest,
                                                 decisions_sha256=decision_digest.value.decode('ascii'))
                encoded = json.dumps(report, allow_nan=False, sort_keys=True)
                with (root/'close-window.json').open('x') as evidence:
                    evidence.write(encoded + '\n')
                print(encoded, flush=True)
            except (ValueError, OSError, TypeError, KeyError, IndexError, AttributeError, OverflowError, StorageError):
                outcome = 'close_observation_failed'
        if (args.execute and getattr(catalog, 'edge_clearance', False) is True
                and outcome in ('phase1_m3_observed', 'edge_clearance_unverified', 'visual_progress_unverified')):
            outcome = review_edge_motion(root, p['external'], catalog, outcome)
        print(outcome, flush=True)
        if args.execute and args.measure_powered_elbow:
            return int(viewer_failed or outcome != 'powered_elbow_verified')
        if args.execute and controller_profile == SEQUENCE_V2:
            if catalog.timings.get('elbow/up', {}).get('preemptiveClearance'):
                return int(viewer_failed or outcome != 'preemptive_clearance_observed')
            if args.phase1_m3_pilot:
                return int(viewer_failed or outcome != 'phase1_m3_observed')
            if grip:
                expected = 'table_released' if catalog.label == 'gripper/open' else 'grasp_candidate'
                return int(viewer_failed or outcome != expected)
            return int(viewer_failed or outcome != 'preclose_ready')
        return int(viewer_failed or
                   (args.execute and args.measure_shoulder_entry and outcome != 'measured_in_close_range') or
                   (args.execute and short_joint and outcome != short_measured) or
                   outcome not in ('action_budget', 'hold_or_uncommissioned', 'observation_finished', 'observe_after_lift',
                                   'measured_in_close_range', short_measured))


if __name__ == '__main__':
    raise SystemExit(main())

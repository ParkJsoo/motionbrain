"""Continuous acquisition in its own process, independent of motor HTTP latency."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import hashlib
import io
import json
import re
import stat
import time
from pathlib import Path

import numpy as np
from PIL import Image

from learning.action_recorder import ActionRecorder
from learning.artifacts import ArtifactStore, _decode_json
from learning.dual_view_policy import ACTIONS, DualViewPolicy, thumbnail, usable
from learning.action_execution import SEQUENCE_V2, V2_CLOSE_IDS, canonical_request, checked_record, finite
from learning.grasp_observation import GripperObservationSource
from learning.gripper_uart import GripperUart
from learning.lossless_frame import decode


def read(path):
    return json.loads(path.read_bytes())


def verified(path, expected):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError('camera_asset_digest_changed')
    return raw


def side_image(root, frame, config):
    metadata = json.loads(verified(root/frame['metadataFile'], frame['metadataSha256']))
    _check_side(metadata, frame, config)
    raw = verified(root/frame['imageFile'], frame['imageSha256'])
    pixels = decode(raw, frame['rawByteLength'], frame['pixelSha256'])
    return Image.frombytes('RGBA', (frame['width'], frame['height']), pixels, 'raw', 'BGRA')


def _check_side(metadata, frame, config):
    for key in ('deviceUniqueId', 'viewConfigurationId', 'configurationSha256',
                'width', 'height', 'videoRotationAngle', 'videoMirrored'):
        if metadata[key] != config[key]:
            raise ValueError('external_view_changed')
    if (metadata['sourceFrameId'] != frame['frameId'] or metadata['imageSha256'] != frame['imageSha256']
            or metadata['pixelSha256'] != frame['pixelSha256']
            or metadata['sessionId'] != frame['frameId'].rsplit(':', 1)[0]):
        raise ValueError('external_frame_identity_changed')


def gripper_image(folder, binding):
    return _jpeg(verified(folder/'esp32-frame.jpg', binding['imageSha256']))


def _jpeg(raw):
    with Image.open(io.BytesIO(raw)) as image:
        if image.format != 'JPEG' or image.size != (320, 240):
            raise ValueError('gripper_view_changed')
        return image.convert('RGB')


def policy_example(episode_file, episode, index, plan):
    """Replay only the source images available at the human action's press."""
    if (episode.get('schemaVersion') != 'motionbrain.manual_il_episode.v1'
            or episode.get('source') != 'human_teleoperation'
            or type(index) is not int or not 1 <= index <= len(episode['actions'])):
        raise ValueError('human_demonstration_required')
    event = episode['actions'][index - 1]
    command, press = event['command'], event['press']
    label = f"{command['joint']}/{command['direction']}"
    if event['index'] != index or event['motor'] != ACTIONS[label][0]:
        raise ValueError('demonstration_action_mismatch')
    prior = press['availablePriorObservation']
    selected = {}
    for view in ('external', 'gripper'):
        matches = [frame for frame in episode['frames'][view] if frame['id'] == prior[view]]
        if len(matches) != 1:
            raise ValueError('demonstration_pair_missing')
        selected[view] = matches[0]
    at = press['hostBounds'][0]
    side, folder, binding = manual_pair_sources(episode_file, episode, selected['external'], selected['gripper'],
                                                at, plan)
    return label, thumbnail(side), thumbnail(gripper_image(folder, binding))


def manual_pair_sources(episode_file, episode, side, near, at, plan):
    """외부 영상과 집게 원본의 경로·연결 기록을 반환한다. JPEG 읽기 시 해시를 대조한다."""
    for row in (side, near):
        lo, hi = row['sourceHostBounds']
        received = row['availableHostTime']
        if not all(finite(t) for t in (lo, hi, received, at)) or not 0 <= lo <= hi <= received < at:
            raise ValueError('demonstration_not_precommand')
    if not re.fullmatch(r'external-stream/frame-[0-9]{4}\.bgra\.lzbitmap', side['file']) or not re.fullmatch(
            r'gripper(?:-[0-9]{2})?/capture-[0-9]{4}/esp32-frame\.jpg', near['file']):
        raise ValueError('demonstration_frame_path_invalid')
    side_path, near_path = (episode_file.parent / row['file'] for row in (side, near))
    n = side_path.name[6:10]
    frame = read(side_path.parent/'host-ingress'/f'{n}.json')
    binding = read(near_path.parent/'source-binding.json')
    record = binding['record']
    metadata = json.loads(verified(near_path.with_suffix('.json'), binding['metadataSha256']))
    headers = {k.lower(): v for k, v in metadata['headers'].items()}
    if (side['id'] != frame['frameId'] or side['id'] != f"{episode['episode']}:{int(n)}"
            or side_path.name != frame['imageFile'] or frame['metadataFile'] != f'frame-{n}.json'
            or side['sha256'] != frame['imageSha256'] or near['sha256'] != binding['imageSha256']
            or record['frame']['frameId'] != near['id'] or headers['x-motionbrain-frame-id'] != near['id']
            or metadata['sha256'] != near['sha256'] or record['hostClockId'] != episode['episode']
            or metadata['sessionId'] != episode['episode'] or metadata['hostClockId'] != episode['episode']
            or side['sourceHostBounds'] != [frame['sourceEarliest'], frame['sourceLatest']]
            or side['availableHostTime'] != frame['stdoutReadAt']
            or not metadata['requestStartedAt'] <= near['sourceHostBounds'][0] <= near['sourceHostBounds'][1] <= metadata['receivedAt']
            or near['availableHostTime'] != record['persistedAt']
            or record['persistedAt'] != metadata['persistedAt'] or record['persistedAt'] >= at
            or any(record['context'].get(k) != v for k, v in plan['scene'].items())):
        raise ValueError('demonstration_receipt_mismatch')
    return side_image(side_path.parent, frame, plan['external']), near_path.parent, binding


def load_policy(plan, *, landmarks_only=False):
    from learning.approach_selection import approach_mode, exclusions
    restricted = exclusions(plan)
    from learning.joint_timing import check_joint_timing
    if 'tableGrip' in plan:
        from learning.table_grip import grip_contract
        grip_contract(plan)
    timings = check_joint_timing(plan, plan.get('profiles'))
    preemptive = timings.get('elbow/up', {}).get('preemptiveClearance')
    if 'preemptiveReferences' in plan and not preemptive:
        raise ValueError('unexpected_clearance_references')
    if 'forearmApproachObserver' in plan:
        if any(k in plan for k in ('responsePolicy', 'developmentPick', 'phaseObserver', 'wristHeightProposal', 'examples')):
            raise ValueError('forearm_observer_requires_standalone_plan')
        from learning.forearm_approach import ForearmApproachObserver
        return ForearmApproachObserver(plan)
    if 'responsePolicy' in plan:
        from learning.relative_response_policy import RelativeResponsePolicy
        ref = plan['responsePolicy']
        evaluation = ref.get('approachEvaluation', 'demonstrated_goal')
        open_start = ref.get('openStartApproach', False)
        if type(open_start) is not bool or (open_start and (
                evaluation != 'close_coordinates' or 'developmentPick' in plan or plan.get('terminalPickVerification'))):
            raise ValueError('open_start_requires_close_coordinate_approach')
        if evaluation != 'demonstrated_goal' and 'developmentPick' in plan:
            raise ValueError('close_coordinate_evaluation_requires_relative_response_policy')
        sequence_v2 = plan.get('controllerProfile') == SEQUENCE_V2
        policy_type = RelativeResponsePolicy
        if sequence_v2:
            from learning.sequence_approach import SequenceApproachPolicy
            from learning.edge_clearance import EdgeClearancePolicy, MODE
            from learning.dual_view_policy import Catalog
            if 'developmentPick' in plan or plan.get('terminalPickVerification'):
                raise ValueError('sequence_v2_approach_only')
            policy_type = EdgeClearancePolicy if plan.get('phase1M3Pilot') == MODE else SequenceApproachPolicy
            if 'tableGrip' in plan:
                from learning.table_grip import REGRIP, TableGripPolicy
                policy_type = TableGripPolicy
                if plan['tableGrip']['action'] == REGRIP:
                    from learning.table_regrip import RegripPolicy
                    policy_type = RegripPolicy
                elif 'cancelledClose' in plan['tableGrip']:
                    from learning.partial_release import PartialReleasePolicy
                    policy_type = PartialReleasePolicy
            if timings.get('shoulder/down', {}).get('visualServo'):
                from learning.visual_servo import VisualServo
                policy_type = VisualServo
        policy = policy_type(_decode_json(verified(Path(ref['artifact']), ref['sha256'])),
                                        view_id=plan['external']['viewConfigurationId'],
                                        approach_evaluation=evaluation,
                                        check_shallow_color_core=plan.get('terminalPickVerification') is True,
                                        open_start_approach=open_start)
        if sequence_v2:
            # Verify the demonstration direction independently of the new bounded command.
            if 'tableGrip' in plan:
                policy.configure(plan)
            if not plan['profiles'] or not set(plan['profiles']) <= set(policy.labels):
                raise ValueError('sequence_v2_approach_only')
            Catalog(plan['profiles'])
            Catalog({label: policy.responses[label] for label in plan['profiles']})
            policy.labels = sorted(plan['profiles'])
            policy.excluded = restricted
            policy.stop_at_side_window = plan.get('approachSelection', {}).get('stopAtSideWindow', False)
            policy.timings = timings
            mode = approach_mode(plan)
            if preemptive:
                from learning.clearance_reference import load_trials
                if mode == 'prediction' and plan['motionReferences'] and not plan.get('preemptiveReferences'):
                    raise ValueError('prediction_round_trip_required')
                policy.clearance_trials, policy.clearance_angles = load_trials(plan, policy, verified=bool(mode))
            if mode == 'prediction' and not landmarks_only:
                from learning.approach_outcome import MotionPolicy
                policy.motion = MotionPolicy(plan, policy, calibration=preemptive)
                policy.predictive_approach = True
            return policy
        for label, profile in plan['profiles'].items():
            if label not in policy.responses or profile['command'] != policy.responses[label]['command']:
                raise ValueError('response_profile_mismatch')
            if ACTIONS[label][0] == 4:
                speed = policy.responses[label].get('motorDefaultSpeed')
                planned = profile.get('motorDefaultSpeed')
                if speed != planned or type(speed) is not type(planned):
                    raise ValueError('response_shoulder_speed_mismatch')
        if 'developmentPick' in plan:
            from learning.wide_pick import WidePickDevelopment
            return WidePickDevelopment(WidePhaseObserver(plan), plan)
        return policy
    if 'developmentPick' in plan:
        raise ValueError('development_pick_requires_verified_profiles')
    episodes, examples, seen = {}, [], set()
    for ref in plan['examples']:
        path = Path(ref['episode'])
        key = path, ref['episodeSha256']
        if key not in episodes:
            episodes[key] = json.loads(verified(*key))
        index = ref['actionIndex']
        identity = episodes[key]['episode'], index
        if identity in seen:
            raise ValueError('duplicate_demonstration')
        seen.add(identity)
        examples.append(policy_example(path, episodes[key], index, plan))
    return DualViewPolicy(examples, plan['maxViewRmse'])


def effective_vote(vote, last_dissent, max_age, max_skew, *, stops=None, sequence_v2=False):
    """Preserve dissent even when a slower controller skips intermediate packets."""
    vote['modelAction'] = vote['action']
    if not usable(vote, 0, vote['decidedAt'], max_age, max_skew):
        vote['action'] = 'hold'
    earliest = min(vote[view]['sourceEarliest'] for view in ('extClock', 'nearClock'))
    for label in ACTIONS:
        if label != vote['action']:
            last_dissent[label] = max(earliest, last_dissent.get(label, 0.))
    vote['lastDissent'] = last_dissent.copy()
    if stops is not None:
        # A later model vote must not hide an intervening loss of observation.
        if sequence_v2:
            from learning.sequence_approach import PLANNED
            planned = vote.get('motionDecision') == 'planned_stop' and vote.get('reason') in PLANNED
        else:
            planned = vote.get('reason') in ('learned_step_observed', 'close_stop_held_geometry_observed')
        intentional = (vote.get('activeCommandId') and vote['modelAction'] == 'hold' and planned
                       and usable(vote, 0, vote['decidedAt'], max_age, max_skew))
        if vote['action'] == 'hold' and not intentional:
            stops['unsafe'] = max(stops.get('unsafe', 0.), earliest)
        vote['lastUnsafeHold'] = stops.get('unsafe', 0.)
        if sequence_v2:
            # During stop and output I/O the owner may skip multiple active frames.
            if vote.get('activeCommandId') and vote['action'] == 'hold' and not intentional:
                stops['unsafeMotion'] = vote['activeCommandId']
            vote['unsafeMotionCommandId'] = stops.get('unsafeMotion')
            cid = vote.get('closeCommandId')
            boundary = vote.get('candidateVerifiedOffAt')
            if cid and not vote.get('activeCommandId') and finite(boundary) and earliest > boundary:
                # 제어기가 OFF 확인 중 건너뛴 영상도 직전 쌍과 첫 후보에서 벗어나면 보류한다.
                from learning.table_grip import stable, stationary_object
                key = cid, boundary
                f = vote.get('features')
                if stops.get('graspEpoch') != key:
                    stops.update(graspEpoch=key, firstGrasp=f, lastGrasp=f)
                if (vote.get('reason') != 'grasp_candidate' or vote['modelAction'] != 'hold'
                        or not usable(vote, boundary, vote['decidedAt'], max_age, max_skew)
                        or not all(stable(ref, f, 'grasp_candidate') and stationary_object(ref, f)
                                   for ref in (stops['firstGrasp'], stops['lastGrasp']))):
                    stops['preLiftDissent'] = key
                stops['lastGrasp'] = f
                vote['preLiftDissent'] = stops.get('preLiftDissent') == key


def _send_context(mailbox, value):
    packet = json.dumps(value, allow_nan=False, separators=(',', ':')).encode() if value else b''
    with mailbox.get_lock():
        mailbox.get_obj().value = packet


def _read_context(mailbox, session, boot):
    if mailbox is None:
        return None
    with mailbox.get_lock():
        packet = mailbox.get_obj().value
    if not packet:
        return None
    value = _decode_json(packet)
    if value['session'] != session or value['boot'] != boot:
        raise ValueError('control_epoch_changed')
    return value


def publish_candidates(mailbox, session, boot, labels, verified_off_at, *, alignment_history=None, angle=None):
    value = dict(session=session, boot=boot, labels=labels, after=verified_off_at)
    if angle is not None:
        value['angle'] = angle
    if alignment_history is not None:
        value['alignmentHistory'] = alignment_history
    _send_context(mailbox, value)


def publish_active_context(mailbox, session, boot, request, start_vote=None, acknowledged_at=None, *,
                           max_age=None):
    """Publish only after verified running ACK. Reset at the end of the command."""
    if request is None:
        _send_context(mailbox, None)
        return
    req = canonical_request(request)
    label = start_vote['action']
    motor, sign = ACTIONS[label]
    if (req['bootId'] != boot or motor != req['motor'] or
            (motor != 4 and req['pwm'] * sign <= 0) or
            not finite(acknowledged_at) or not finite(start_vote['decidedAt']) or
            not 0 <= start_vote['decidedAt'] <= acknowledged_at or
            not isinstance(start_vote['features'], dict)):
        raise ValueError('active_context_mismatch')
    context = dict(session=session, boot=boot, commandId=req['commandId'],
        after=acknowledged_at, action=dict(label=label, startFeatures=start_vote['features']))
    if 'descentLimits' in start_vote:
        context['action']['descentLimits'] = start_vote['descentLimits']
    if max_age is not None:
        context['firstPairDeadline'] = (min(start_vote[k]['sourceEarliest'] for k in ('extClock','nearClock'))
                                        + max_age)
    _send_context(mailbox, context)


class CaptureActivity:
    """Publish a model action or a supervised capture window, never both."""
    def __init__(self, mailbox, close_mailbox, session, boot, gate, control):
        self.mailbox, self.close_mailbox = mailbox, close_mailbox
        self.session, self.boot = session, boot
        self.gate, self.control = gate, control

    def __call__(self, req, vote, at):
        if vote and vote['action'] == 'gripper/open':
            publish_close_context(self.close_mailbox, self.session, self.boot, None)
        publish_active_context(self.mailbox, self.session, self.boot, req, vote, at,
                               max_age=self.control.age if self.gate is not None else None)

    @contextmanager
    def supervised_shoulder(self, request):
        """Bind the first running ACK to the admitted clocks without relabelling the observer."""
        expected = canonical_request(request)
        if (expected['bootId'] != self.boot or expected['kind'] != 'shoulder' or self.gate is None
                or _read_context(self.mailbox, self.session, self.boot) is not None):
            raise ValueError('supervised_alignment_unavailable')
        acknowledged = None

        def align(req, vote, ack):
            nonlocal acknowledged
            if canonical_request(req) != expected or not finite(ack):
                raise ValueError('supervised_ack_mismatch')
            if acknowledged is not None:
                if ack != acknowledged:
                    raise ValueError('supervised_ack_changed')
                return
            if (not self.gate.paused.is_set() or not isinstance(vote, dict)
                    or not finite(vote.get('decidedAt')) or not vote['decidedAt'] <= ack <= self.control.clock()
                    or not usable(vote, 0, vote['decidedAt'], self.control.age, self.control.skew)
                    or vote.get('activeCommandId') or vote.get('fault')
                    or vote.get('action') not in ACTIONS or vote['action'] != vote.get('modelAction')):
                raise ValueError('supervised_admission_invalid')
            deadline = min(vote[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + self.control.age
            _send_context(self.mailbox, dict(session=self.session, boot=self.boot, commandId=req['commandId'],
                          supervisedMotor=expected['motor'], after=ack, firstPairDeadline=deadline))
            acknowledged = ack
            self.gate.resume()

        try:
            yield align
        finally:
            try:
                _send_context(self.mailbox, None)
            finally:
                self.gate.resume()


def publish_close_context(mailbox, session, boot, result):
    """Keep evidence of commanded closure separate from visual contact evidence."""
    # Let run_actions report a lost or late cancel without publishing a close vote.
    if (result is None or result.get('closeTransitionBlocked')
            or (result.get('cancelAttempted') is True and result.get('cancelConfirmed') is False)):
        _send_context(mailbox, None)
        return
    receipt = verified_close_receipt(boot, result)
    after = receipt['action']['outputOffHostBounds']['latest']
    _send_context(mailbox, dict(session=session, boot=boot, after=after, receipt=receipt))


def _close_terminal_supported(result, record):
    """닫기 출력 증거로 쓸 수 있는 종료인지 확인한다. 파지 여부는 별도 판정한다."""
    if result.get('commandId') != record.get('commandId') or result.get('replayed'):
        return False
    # A failed lookup triggers a defensive cancel even if the policy voted to continue.
    if result.get('recoveredAfterReadError') or 'failedReadStage' in result:
        if result.get('failedReadStage') != 'terminal_outputs' or result.get('recoveredAfterReadError') is not True:
            return False
        if record.get('state') != 'cancelled' or not result.get('cancelHostBounds'):
            return False
    if record.get('state') == 'cancelled':
        return (record.get('reason') == 'cancelled' and result.get('cancelAttempted') is True
                and result.get('cancelConfirmed') is True)
    return (record.get('state') in ('completed', 'timed_out')
            and result.get('cancelAttempted', False) is False and result.get('cancelConfirmed', False) is False)


def verified_close_receipt(boot, result):
    a = result['action']
    req = canonical_request(a['request'])
    rec = checked_record(a['record'], req)
    log = a['outputLog']
    entries = [e for e in log['entries'] if e['motor'] == 1]
    after = a['outputOffHostBounds']['latest']
    if (result['executionState'] != 'known_terminal' or req['bootId'] != boot or req['motor'] != 1
            or req['pwm'] >= 0 or not finite(after) or after <= 0 or not rec['outputOff']
            or log['bootId'] != boot or log['evidence'] != 'driver_write' or log['dropped'] != 0
            or not entries or entries[-1]['pwm'] != 0 or not any(e['pwm'] < 0 for e in entries)
            or any(e['actionOrdinal'] != rec['ordinal'] or type(e['pwm']) is not int
                   or not req['pwm'] <= e['pwm'] <= 0 for e in entries)
            or not _close_terminal_supported(result, rec)):
        raise ValueError('close_context_unproven')
    final_power = max(i for i, e in enumerate(entries) if e['pwm'] < 0)
    if (entries[final_power + 1]['atMs'] - rec['startedAtMs']) % 2**32 > req['durationMs'] + 1:
        raise ValueError('close_driver_deadline_exceeded')
    receipt = dict(executionState='known_terminal', commandId=req['commandId'],
                   action=dict(request=req, record=rec, outputLog=log, outputOffHostBounds=a['outputOffHostBounds']))
    if rec['state'] == 'cancelled':
        receipt.update(cancelAttempted=result['cancelAttempted'], cancelConfirmed=result['cancelConfirmed'])
    return receipt


def _previous_vote(vote, *, measure_m3, session, response, sequence_v2, candidates, agreement):
    """다음 관측에 필요한 한 쌍만 전달한다. 앞선 쌍을 재귀적으로 포함하지 않는다."""
    previous = {key: vote[key] for key in ('action', 'extClock', 'nearClock', 'frameId', 'nearFrameId')}
    if measure_m3:
        previous = {key: value for key, value in vote.items() if key != 'previousPair'}
        previous['session'] = session
    elif response:
        previous.update(activeCommandId=vote['activeCommandId'], closeCommandId=vote['closeCommandId'])
        if sequence_v2:
            previous.update(features=vote.get('features'), reason=vote.get('reason'), profile=vote.get('profile'))
            if 'motionEstimate' in vote:
                previous['motionEstimate'] = vote['motionEstimate']
            if vote['activeCommandId'] and vote['action'] == 'shoulder/down':
                previous.update({k: vote[k] for k in ('activeAcknowledgedAt', 'modelAction', 'motionDecision',
                                  'unsafeMotionCommandId', 'supervisedMotor', 'lastUnsafeHold') if k in vote})
            if vote['closeCommandId']:
                previous.update(decidedAt=vote['decidedAt'], preLiftDissent=vote.get('preLiftDissent'))
            if 'closeEvidence' in vote or 'preemptiveBracket' in (vote.get('features') or {}):
                if 'clearanceEstimate' in vote:
                    previous['clearanceEstimate'] = vote['clearanceEstimate']
                from learning.close_gate import STATIONARY_FIELDS
                previous.update({k: vote[k] for k in (*STATIONARY_FIELDS, 'closeEvidence', 'modelAction',
                                                       'eligibleActions', 'decidedAt') if k in vote})
        elif 'sideTracking' in (vote.get('features') or {}):
            previous['features'] = dict(sideTracking=vote['features']['sideTracking'])
        for key in ('nearObservationMode', 'sideObservationMode', 'alignmentEdge'):
            if key in vote:
                previous[key] = vote[key]
    if candidates:
        if 'candidateShoulderDeg' in vote:
            previous['candidateShoulderDeg'] = vote['candidateShoulderDeg']
        previous['candidateVerifiedOffAt'] = vote.get('candidateVerifiedOffAt')
    if agreement:
        previous['m3Rear'] = vote.get('m3Rear')
    return previous


def response_vote(policy, side, near, earliest, active, close, *, measure=False, candidates=None,
                  require_candidates=False):
    # 구동 중 요청한 마지막 쌍은 늦게 도착해도 같은 닫기의 동작 감시에만 쓴다.
    # OFF 이후 판정은 active가 없는 별도의 새 영상으로 시작한다.
    if (active and close and active['commandId'].startswith(V2_CLOSE_IDS)
            and active['commandId'] == close['receipt']['commandId']
            and active.get('action', {}).get('label') == 'gripper/close'):
        close = None
    close_ready = close is not None and earliest > close['after']
    active_ready = active is not None and earliest > active['after']
    supervised = active is not None and 'supervisedMotor' in active
    if require_candidates and (candidates is None or earliest <= candidates['after']):
        vote = dict(action='hold', reason='await_pair_after_candidate_readback', viewVotes=['hold', 'hold'], features={})
    elif close is not None and not close_ready:
        vote = dict(action='hold', reason='await_post_close_pair', viewVotes=['hold', 'hold'], features={})
    else:
        # The OFF pose only describes admission. During motion keep the
        # unrestricted model's ability to change its vote and request a stop.
        # A supervised action is only a timing boundary. Keep the OFF observer
        # and its candidates unchanged so its dissent still stops the trial.
        kwargs = {'eligible': candidates['labels']} if candidates is not None and (active is None or supervised) else {}
        if 'eligible' in kwargs and 'angle' in candidates and active is None and not close_ready:
            kwargs['motion_pose'] = dict(session=candidates['session'], angle=candidates['angle'])
        if 'eligible' in kwargs and 'alignmentHistory' in candidates and not close_ready:
            kwargs['alignment_history'] = candidates['alignmentHistory']
        action = active['action'] if active_ready and not measure and not supervised else None
        if action and getattr(policy, 'timings', None):
            # 가장 이른 영상 원시각과 ACK 수신 시각의 차이. 제어기 통전 시간과 구분한다.
            action = dict(action, observedAfterAckMs=int((earliest-active['after'])*1000))
        vote = policy.predict(side, near, close_receipt=close['receipt'] if close_ready else None,
                              active_action=action, **kwargs)
    if active is None and close is None and vote.get('reason') in ('preclose_ready', 'approach_depth_unverified'):
        from learning.close_gate import near_depth_limit
        from learning.close_observation import measure_vote
        if vote['reason'] == 'preclose_ready' or near_depth_limit(vote):
            evidence = measure_vote(policy, side, near, eligible=None, vote=vote)
            vote['closeEvidence'] = {k: evidence.get(k) for k in ('features', 'projection', 'blockers')}
    if supervised and active_ready:
        vote['supervisedMotor'] = active['supervisedMotor']
    vote.update(activeCommandId=active['commandId'] if active_ready else None,
                activeAcknowledgedAt=active['after'] if active_ready else None,
                closeCommandId=close['receipt']['commandId'] if close_ready else None)
    for key in ('nearObservationMode', 'sideObservationMode'):
        if key in (vote.get('features') or {}):
            vote[key] = vote['features'][key]
    if candidates is not None:
        vote['eligibleActions'] = candidates['labels']
        vote['candidateVerifiedOffAt'] = candidates['after']
        if 'angle' in candidates:
            vote['candidateShoulderDeg'] = candidates['angle']
    return vote


class WidePhaseObserver:
    """Score the frozen wide-view RGB exemplars without changing the control vote."""

    def __init__(self, plan):
        ref = plan['phaseObserver']
        model = _decode_json(verified(Path(ref['artifact']), ref['sha256']))
        self.labels = [entry['action'] for entry in model['exemplars']]
        self.bank = np.asarray([entry['rgb'] for entry in model['exemplars']], dtype=np.float32)
        if (model['schema'] != 'wide_manual_phase_prototype_v1' or model['controlEligible'] is not False
                or model['view'] != plan['external']['viewConfigurationId']
                or not self.labels or self.labels != model['classes'] or not set(self.labels) <= ACTIONS.keys()
                or self.bank.shape != (len(self.labels), 2 * 24 * 16 * 3)
                or not np.isfinite(self.bank).all()):
            raise ValueError('invalid_wide_phase_observer')

    def predict(self, side, near):
        rgb = np.concatenate([np.asarray(image.convert('RGB').resize((24, 16), Image.Resampling.BOX),
                                         dtype=np.float32).ravel() for image in (side, near)])
        errors = np.mean((self.bank - rgb) ** 2, axis=1)
        best = int(errors.argmin())
        return dict(action=self.labels[best], meanSquaredError=float(errors[best]))


RELEASE_OBSERVATION_FPS = 16


def side_sample_fps(plan, *, disk_observation=False):
    fps = plan.get('sideSampleFps', 4)
    if type(fps) is int and fps == RELEASE_OBSERVATION_FPS:
        grip = plan.get('tableGrip')
        if (disk_observation is not True or plan.get('controllerProfile') != SEQUENCE_V2
                or not isinstance(grip, dict) or grip.get('action') != 'gripper/open'
                or 'cancelledClose' not in grip or 'gripperSerial' in plan
                or plan.get('poseAwareCandidates') is not True or plan.get('ackAlignedGripperCapture') is not True
                or type(plan.get('seconds')) is not int or not 2 <= plan['seconds'] <= 40):
            raise ValueError('release_timing_requires_disk_observation')
        return fps
    if type(fps) is not int or fps not in (4, 8):
        raise ValueError('invalid_side_sample_fps')
    return fps


def _release_observation_frame(camera, stopping, item, previous, after, until, max_age, *,
                               clock=time.monotonic):
    """Match by host time only. HTTP bounds do not establish optical simultaneity."""
    start, end = item['sourceEarliest'], item['sourceLatest']
    if not (finite(start) and finite(end) and start <= end):
        raise ValueError('invalid_release_request_interval')
    if not finite(after) or start <= after:
        return None, 'before_off'
    deadline = min(until, start + max_age, clock() + .125)
    while not stopping.is_set():
        remaining = deadline - clock()
        if remaining <= 0 or not camera.lock.acquire(timeout=remaining):
            return None, 'deadline'
        try:
            if stopping.is_set():
                return None, 'stopped'
            if clock() >= deadline:
                return None, 'deadline'
            camera.check()
            # JPEG verification can span multiple side arrivals. Consider only
            # unused frames from this request, newest first, without reading pixels.
            for frame in reversed(camera.frames):
                if frame['frameIndex'] <= previous or frame['sourceEarliest'] < start:
                    break
                if start <= frame['sourceEarliest'] <= frame['sourceLatest'] <= end:
                    if clock() >= deadline:
                        return None, 'deadline'
                    return frame.copy(), 'matched'
            if camera.frames[-1]['sourceLatest'] > end:
                return None, 'outside_request'
        finally:
            camera.lock.release()
        if stopping.wait(min(.005, max(0., deadline - clock()))):
            break
    return None, 'stopped'


def observation_stop_requested(root):
    try:
        marker = (root/'stop-observation').lstat()
    except FileNotFoundError:
        return False
    if not stat.S_ISREG(marker.st_mode) or marker.st_size != 0:
        raise ValueError('invalid_observation_stop_marker')
    return True


def _side_for_gripper(camera, stopping, boundary, deadline, *, clock=time.monotonic):
    """Let a fresh gripper frame meet a pending post-ACK side frame once."""
    while True:
        with camera.lock:
            frame = (camera.latest_frame if getattr(camera, 'stream_option', None) == '--live-stream' else camera.frames[-1]).copy()
        if boundary is None or frame['sourceEarliest'] > boundary or clock() >= deadline:
            return frame
        if stopping.wait(min(.005,max(0.,deadline-clock()))):
            return frame
        camera.check()


def _aligned_side(camera, stopping, active, near_start, until, fps, max_age, *,
                  sequence=False, previous_pair=None, sequence_v2=False, clock=time.monotonic):
    # At 4 fps the next exposure plus transport can exceed one frame period.
    # Keep the first post-ACK near image only within the original admission window.
    boundary = active['after'] if active and near_start > active['after'] else None
    deadline = (min(until, near_start+max_age, active.get('firstPairDeadline', boundary))
                if boundary is not None else 0.)
    # Supervised M4 also supplies the original admission expiry. At 8 fps
    # transport alone can outlast one period, even with a timely exposure.
    if boundary is not None and not (sequence and ('action' in active or
            (active.get('supervisedMotor') in (3, 4) and active.get('commandId')))):
        deadline = min(deadline, clock()+1/fps)
    # A second near image may arrive before the next side exposure. Reuse
    # neither image from the last vote. The feedback thread still expires
    # that vote on its original clocks even while this worker is waiting.
    if (boundary is not None and sequence and (active.get('supervisedMotor') in (3, 4) or sequence_v2)
            and active.get('commandId') and previous_pair
            and previous_pair.get('activeCommandId') == active['commandId']
            and previous_pair.get('action') != 'hold'
            and min(previous_pair[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) > boundary
            and near_start > previous_pair['nearClock']['sourceLatest']):
        expiry = min(previous_pair[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + max_age
        boundary = previous_pair['extClock']['sourceLatest']
        deadline = min(until, expiry, near_start+max_age, clock()+1/fps)
    return _side_for_gripper(camera, stopping, boundary, deadline, clock=clock)


def _overlap_first_pair(process, first, read_next, fault):
    """Keep one HTTP reader and one ordered decision writer, including on failure."""
    def evaluate():
        try:
            process(*first)
        except BaseException:
            fault()
            raise

    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(evaluate)
        try:
            second = read_next()
        except BaseException:
            fault()
            raise
        result.result()
        return second


def _initial_candidates(camera, ready, candidates, session, boot, stopping, until):
    """첫 OFF 확인 전에는 판단에 쓸 수 없는 집게 요청을 보내지 않는다."""
    ready.set()
    while not stopping.is_set():
        camera.check()
        now = time.monotonic()
        if now >= until:
            raise TimeoutError('initial_candidate_timeout')
        value = _read_context(candidates, session, boot)
        if value is not None:
            after = value['after']
            if not finite(after) or not 0 < after <= time.monotonic():
                raise ValueError('invalid_initial_candidate_time')
            return after
        stopping.wait(min(.005, until-now))
    return None


def capture(plan, root, session, stopping, mailbox, context_mailbox=None, active_mailbox=None, *,
            allow_observation_stop=False, gripper_gate=None, shoulder_entry=False, candidate_mailbox=None,
            short_measurement=None, on_decoded_side=None, live_observation=False, measure_m3=False,
            sample_idle_after=None, side_ready=None, advice_buffer=None, observe_only=False, decision_digest=None,
            capture_deadline=None):
    idle = None
    pose_return = plan.get('returnCurrentView', False)
    if type(pose_return) is not bool or (pose_return and (
            sample_idle_after is None or 'sampleCurrentView' in plan or 'sampleRegistration' in plan)):
        raise ValueError('invalid_m3_current_view')
    current_view = plan.get('sampleCurrentView', False)
    if type(current_view) is not bool or (current_view and (
            sample_idle_after is None or 'sampleRegistration' in plan)):
        raise ValueError('invalid_m3_current_view')
    if sample_idle_after is not None:
        from learning.action_execution import M3_SAMPLE_PROFILE, M3_RETURN_PROFILE
        if pose_return:
            from learning.m3_pose_return_vision import IdleReference
        else:
            from learning.m3_sample_vision import IdleReference
        expected = M3_RETURN_PROFILE if pose_return else M3_SAMPLE_PROFILE
        if measure_m3 is not True or plan.get('controllerProfile') != expected:
            raise ValueError('invalid_m3_observation_mode')
        idle = IdleReference(session, plan['controllerBootId'], sample_idle_after, current_view=pose_return or current_view)
    if measure_m3:
        from learning.action_execution import (M3_OUTPUT_PROFILE, M3_RETURN_PROFILE, M3_SAMPLE_PROFILE,
                                                M3_OUTPUT_PREFIX, M3_RETURN_PREFIX, M3_SAMPLE_PREFIX)
        if plan.get('controllerProfile') == M3_SAMPLE_PROFILE:
            from learning.m3_sample_vision import FixedAnchor, measure, check_motion
            prefix = M3_SAMPLE_PREFIX
        elif plan.get('controllerProfile') == M3_RETURN_PROFILE:
            if pose_return:
                from learning.m3_pose_return_vision import FixedAnchor, measure, check_motion
            else:
                from learning.m3_return_vision import FixedAnchor, measure, check_motion
            prefix = M3_RETURN_PREFIX
        elif plan.get('controllerProfile') == M3_OUTPUT_PROFILE:
            from learning.m3_visual_measurement import FixedAnchor, measure, check_motion
            prefix = M3_OUTPUT_PREFIX
        else:
            raise ValueError('invalid_m3_observation_mode')
        if (measure_m3 is not True or plan.get('maxAge') != .69 or plan.get('maxSkew') != .69
                or gripper_gate is None or active_mailbox is None or plan.get('maxActions') != 1
                or any(k in plan for k in ('examples','responsePolicy','developmentPick','phaseObserver',
                                           'poweredElbowMeasurement'))
                or shoulder_entry or short_measurement or live_observation or on_decoded_side):
            raise ValueError('invalid_m3_observation_mode')
        last_m3 = anchor = pre_anchor = None
    registration = None
    if 'sampleRegistration' in plan:
        if idle is None:
            raise ValueError('m3_sample_idle_required')
        from learning.m3_sample_registration import Registration
        registration = Registration.load(plan['sampleRegistration'], plan['external'], session,
                                         plan['controllerBootId'])
    if live_observation and (gripper_gate is not None or shoulder_entry or short_measurement):
        raise ValueError('live_stream_observation_only')
    if on_decoded_side is not None and (not allow_observation_stop or not callable(on_decoded_side)
            or any(context is not None for context in (context_mailbox, active_mailbox, candidate_mailbox, gripper_gate))):
        raise ValueError('decoded_side_callback_requires_observation_only')
    sequence_v2 = plan.get('controllerProfile') == SEQUENCE_V2
    if decision_digest is not None and (not observe_only or not sequence_v2 or gripper_gate is not None
                                        or measure_m3 or live_observation):
        raise ValueError('decision_digest_requires_v2_disk_observation')
    running_digest = hashlib.sha256() if decision_digest is not None else None
    if 'm3BrakeObserver' in plan and (
            not observe_only or not sequence_v2 or gripper_gate is not None or live_observation
            or measure_m3 or shoulder_entry or short_measurement or advice_buffer is not None
            or candidate_mailbox is None or 'responsePolicy' not in plan):
        raise ValueError('m3_requires_stationary_observation')
    if 'vlmStart' in plan:
        from learning.vlm_start import load_screen, screen_start, validate
        model_dir = validate(plan)
        if (side_ready is None or candidate_mailbox is None or live_observation
                or measure_m3 or advice_buffer is not None or side_ready.is_set()):
            raise ValueError('vlm_start_requires_new_off_handshake')
    if advice_buffer is not None:
        if (not sequence_v2 or gripper_gate is not None or live_observation or measure_m3
                or 'tableGrip' in plan or 'responsePolicy' not in plan):
            raise ValueError('yolo_advice_requires_stationary_observation')
        from learning.yolo_advice import advise
    root = Path(root)
    faulted = False
    tracking_failure = None

    def publish(value):
        nonlocal faulted
        # Detailed observation-only calibration records stay in decisions.jsonl.
        # The bounded mailbox carries the vote, not the variable-size evidence table.
        if 'timedPick' in value or 'goalSetProposal' in value:
            value = {k:v for k,v in value.items() if k not in ('timedPick', 'goalSetProposal')}
        packet = json.dumps(dict(value, session=session), allow_nan=False).encode()
        with mailbox.get_lock():
            # A writer can fail between the final storage check and publication.
            # A vote already in progress must not clear that session fault.
            if faulted and not value.get('fault'):
                raise ValueError('live_observation_fault')
            mailbox.get_obj().value = packet
            faulted = (live_observation or measure_m3 or sequence_v2) and bool(value.get('fault'))

    def publish_fault():
        closed = dict(fault=True, action='hold')
        if tracking_failure is not None:
            closed.update(trackingFailure=tracking_failure)
        publish(closed)

    camera = gripper = None
    emitted = 0
    try:
        if 'vlmStart' in plan:
            def cancelled():
                return stopping.is_set() or (allow_observation_stop and observation_stop_requested(root))
            if cancelled():
                return
            detect = load_screen(model_dir)
            if cancelled():
                return
        uart = GripperUart(plan['gripperSerial'], plan['gripperBootId']) if 'gripperSerial' in plan else None
        policy = None if measure_m3 else load_policy(plan)
        agreement = None
        if 'm3Agreement' in plan:
            from learning.m3_agreement import AgreementMonitor
            if (live_observation or advice_buffer is not None or candidate_mailbox is None
                    or not observe_only and (gripper_gate is None or active_mailbox is None)):
                raise ValueError('m3_agreement_capture_context_required')
            agreement = AgreementMonitor(plan, policy, side_image)
        brake_observer = None
        if 'm3BrakeObserver' in plan:
            from learning.m3_brake_observer import M3BrakeObserver
            brake_observer = M3BrakeObserver.load(plan, policy, side_image)
        observer = WidePhaseObserver(plan) if 'phaseObserver' in plan and 'developmentPick' not in plan else None
        duration = plan['seconds']
        fps = side_sample_fps(plan, disk_observation=observe_only is True and not live_observation
                              and gripper_gate is None and advice_buffer is None and side_ready is not None
                              and candidate_mailbox is not None)
        frames = fps*duration+20
        config = plan['external']
        helper = Path(plan['helper'])
        verified(helper, plan['helperSha256'])
        recorder = ActionRecorder
        if live_observation:
            from learning.live_recorder import LiveRecorder
            recorder = LiveRecorder
            (root/'observation-only.json').write_text(json.dumps(dict(
                livePipeVersion=1, trainingEligible=False, controlEligible=False)))
        if 'vlmStart' in plan and cancelled():
            return
        camera = recorder(root/'external-stream', helper, dict(
            deviceId=config['deviceUniqueId'], viewId=config['viewConfigurationId'], sessionId=session,
            maxFrames=frames, seconds=duration, sampleFps=fps, maxBytes=frames*(1920*1080*4+65536)))
        until = time.monotonic()+duration
        if capture_deadline is not None:
            capture_deadline.value = until
        camera.start()
        camera.wait_ready()
        if 'vlmStart' in plan:
            # 진입 검사에서만 추론한다. 실패 시 ready를 올리지 않고 양안 투표도 게시하지 않는다.
            if not screen_start(plan, root, camera, stopping, until, side_image, detect,
                                executing=gripper_gate is not None, cancelled=cancelled):
                return
            camera.check()
            if cancelled():
                return
        if live_observation:
            camera.watch(publish_fault)
        initial_after = None
        if side_ready is not None:
            initial_after = _initial_candidates(camera, side_ready, candidate_mailbox, session,
                                                plan['controllerBootId'], stopping, until)
            if initial_after is None:
                return
        previous = -1
        block = 0
        last_dissent, stops = {}, {}
        close_dissent = 0.
        previous_pair = None
        previous_capture_us = None
        with (root/'decisions.jsonl').open('x') as log:
            def read_near():
                nonlocal previous_capture_us
                at_request = reserved_candidates = None
                if gripper_gate is None:
                    camera.check()
                elif not gripper_gate.before_capture(stopping, until, check=camera.check):
                    return None
                # A slow first post-ACK GET can finish after cancellation. Bind
                # that in-flight exposure before the owner clears its command.
                if measure_m3 or sequence_v2:
                    at_request = _read_context(active_mailbox, session, plan['controllerBootId'])
                    if sequence_v2 and at_request:
                        reserved_candidates = _read_context(candidate_mailbox, session, plan['controllerBootId'])
                item = gripper.capture(deadline=time.monotonic()+2.)
                previous_capture_us = gripper.previous_capture_us
                if live_observation:
                    near = _jpeg(gripper.live_image(item))
                else:
                    gripper.verify(item)
                    binding = gripper._bindings[item['frame']['frameId']]
                    near = gripper_image(gripper.store.root/binding['folder'], binding)
                active = (_read_context(active_mailbox, session, plan['controllerBootId'])
                          if gripper_gate is not None and active_mailbox is not None else None)
                if (measure_m3 or sequence_v2) and at_request is not None:
                    if active is not None and active != at_request:
                        raise ValueError('m3_command_changed_during_capture' if measure_m3
                                         else 'command_changed_during_capture')
                    active = at_request
                return item, near, active, at_request, reserved_candidates

            def process_pair(item, near, active, at_request, reserved_candidates):
                nonlocal previous, previous_pair, close_dissent, emitted
                nonlocal tracking_failure, anchor, pre_anchor, last_m3
                if measure_m3 and active:
                    # Freeze the original template even when the external frame
                    # is late and this iteration cannot emit a new pair.
                    if (active['supervisedMotor'] != 3 or active['commandId'] != prefix+plan['controllerBootId']
                            or pre_anchor is None or pre_anchor.frame_id != active['anchorFrameId']):
                        raise ValueError('m3_unbound_frame')
                    anchor = pre_anchor
                if fps == RELEASE_OBSERVATION_FPS:
                    if active is not None:
                        raise ValueError('release_timing_requires_idle')
                    frame, reason = _release_observation_frame(
                        camera, stopping, item, previous, initial_after, until, plan['maxAge'])
                    with (root/'release-pairing.jsonl').open('a') as audit:
                        audit.write(json.dumps(dict(nearFrameId=item['frame']['frameId'],
                            frameId=frame['frameId'] if frame else None, reason=reason,
                            controlEligible=False, trainingEligible=False))+'\n')
                    if frame is None:
                        previous_pair = None
                        return
                elif initial_after is not None and previous_pair is None and active is None:
                    # 첫 집게 응답이 빨라도 OFF 이전의 외부 영상과 짝짓지 않는다.
                    deadline = min(until, item['sourceEarliest'] + plan['maxAge'])
                    frame = _side_for_gripper(camera, stopping, initial_after, deadline)
                    if frame['sourceEarliest'] <= initial_after:
                        return
                else:
                    frame = _aligned_side(camera, stopping, active, item['sourceEarliest'], until, fps, plan['maxAge'],
                                          sequence=measure_m3 or sequence_v2 or plan.get('controllerProfile') == 'dual_view_sequence_v1',
                                          previous_pair=previous_pair, sequence_v2=sequence_v2)
                if frame['frameIndex'] <= previous:
                    return
                previous = frame['frameIndex']
                if live_observation:
                    _check_side(frame['metadata'], frame, config)
                    side = Image.frombytes('RGBA', (frame['width'], frame['height']), frame['pixels'], 'raw', 'BGRA')
                else:
                    side = side_image(camera.root, frame, config)
                if measure_m3:
                    if active and min(frame['sourceEarliest'], item['sourceEarliest']) <= active['after']:
                        raise ValueError('m3_unbound_frame')
                    vote = dict(action='observe', reason='supervised_m3',
                                activeCommandId=active['commandId'] if active else None,
                                activeAcknowledgedAt=active['after'] if active else None)
                    if tracking_failure is None:
                        rgb = side.convert('RGB')
                        original = None
                        try:
                            if registration is not None:
                                first = registration.record is None
                                if first and (active or anchor is not None or idle.ready):
                                    raise ValueError('m3_sample_idle_required')
                                rgb, original = registration.apply(rgb, frame['frameId'])
                                if first:
                                    with (root/'registration.json').open('x') as evidence:
                                        json.dump(registration.record, evidence, allow_nan=False)
                            if idle is not None and not idle.ready:
                                if active or anchor is not None:
                                    raise ValueError('m3_sample_idle_required')
                            else:
                                options = dict(idle=idle, source=original) if idle is not None else {}
                                features = measure(rgb, near, config['viewConfigurationId'], anchor=anchor, **options)
                                if anchor is None:
                                    pre_anchor = FixedAnchor(rgb, frame['frameId'], features)
                                if active:
                                    last_m3 = check_motion(active['reference'], features, last_m3 or active['last'])
                                vote['features'] = features
                        except ValueError as exc:
                            # A bad initial observation still blocks admission. After ACK
                            # keep the raw streams alive without ever resuming control.
                            if anchor is None:
                                raise
                            tracking_failure = dict(reason=str(exc)[:96], frameId=frame['frameId'],
                                nearFrameId=item['frame']['frameId'], commandId=vote['activeCommandId'])
                elif 'responsePolicy' in plan:
                    earliest = min(frame['sourceEarliest'], item['sourceEarliest'])
                    boot = plan['controllerBootId']
                    # A terminal reply can clear the slot while the side frame
                    # arrives. Keep the supervised binding used for this wait.
                    if active is None or (not sequence_v2 and 'supervisedMotor' not in active):
                        active = _read_context(active_mailbox, session, boot)
                    close = _read_context(context_mailbox, session, boot)
                    candidates = (reserved_candidates if sequence_v2 and at_request else
                                  _read_context(candidate_mailbox, session, boot))
                    vote = response_vote(policy, side, near, earliest, active, close,
                                         measure=shoulder_entry or short_measurement == 'wrist',
                                         candidates=candidates, require_candidates=candidate_mailbox is not None)
                    if agreement is not None:
                        binding = {k: vote[k] for k in ('activeCommandId', 'activeAcknowledgedAt',
                                   'closeCommandId', 'candidateVerifiedOffAt', 'eligibleActions') if k in vote}
                        try:
                            vote = dict(agreement.compare(camera, frame, side, vote, active,
                                                          candidates, earliest), **binding)
                        except ValueError as exc:
                            vote = dict(binding, action='hold', reason=str(exc), fault=True, features=None)
                    if plan.get('compareApproachGoals') and vote.get('features'):
                        comparison = policy.decide(vote['features'], compare_goal_set=True,
                                                   eligible=candidates['labels'] if candidates else None)
                        vote['goalSetProposal'] = {key: comparison[key] for key in ('action', 'reason')}
                else:
                    vote = policy.predict(side, near)
                if observer:
                    vote['phaseProposal'] = observer.predict(side, near)
                if fps == RELEASE_OBSERVATION_FPS:
                    vote.update(timingProposal=vote['action'], action='hold', controlEligible=False,
                                trainingEligible=False, evidenceOnly=True)
                vote.update(frameId=frame['frameId'], nearFrameId=item['frame']['frameId'],
                    extClock=dict(sourceEarliest=frame['sourceEarliest'], sourceLatest=frame['sourceLatest'],
                                  availableAt=frame['stdoutReadAt']),
                    nearClock=dict(sourceEarliest=item['sourceEarliest'], sourceLatest=item['sourceLatest'],
                                   availableAt=item['validatedAt' if live_observation else 'persistedAt']), decidedAt=time.monotonic())
                if shoulder_entry:
                    from learning.shoulder_entry_measurement import measurement_vote, supports_close
                    measurement_vote(vote)
                    if (not supports_close(vote) or
                            not usable(vote, 0, vote['decidedAt'], plan['maxAge'], plan['maxSkew'])):
                        close_dissent = max(close_dissent, min(frame['sourceEarliest'], item['sourceEarliest']))
                    vote['closeDissentAt'] = close_dissent
                if short_measurement:
                    from learning.wrist_response_measurement import measurement_vote
                    measurement_vote(vote, policy, plan['profiles'], elbow=short_measurement == 'elbow')
                if 'poweredElbowMeasurement' in plan:
                    from learning.powered_elbow_measurement import guard_vote
                    guard_vote(vote)
                if measure_m3:
                    if idle is not None and not idle.ready:
                        # No calibration image enters the mailbox or the previous-pair chain.
                        idle.add(rgb, near, config['viewConfigurationId'], dict(vote, session=session),
                                 clock=time.monotonic, source=original)
                        if idle.ready:
                            with (root/'idle-reference.json').open('x') as evidence:
                                json.dump(idle.pairs, evidence, allow_nan=False)
                        return
                    valid = usable(vote, 0, vote['decidedAt'], plan['maxAge'], plan['maxSkew'])
                    if not valid and tracking_failure is None:
                        if anchor is None:
                            raise ValueError('m3_expired_observation')
                        tracking_failure = dict(reason='m3_expired_observation', frameId=vote['frameId'],
                            nearFrameId=vote['nearFrameId'], commandId=vote['activeCommandId'])
                    if tracking_failure is not None:
                        vote.pop('features', None)
                        vote.update(action='hold', reason='m3_tracking_failed', fault=True,
                                    trackingFailure=tracking_failure, evidenceOnly=True,
                                    controlEligible=False, trainingEligible=False)
                        # 상승은 첫 중단 쌍을 명령 해제까지 유지한다. 후속 원본은 계속 기록하고
                        # 해제 뒤에는 정지 확인용 새 영상이 다시 전달된다.
                        if not (pose_return and active and faulted):
                            publish(vote)
                        log.write(json.dumps(vote, allow_nan=False)+'\n')
                        log.flush()
                        emitted += 1
                        return
                else:
                    effective_vote(vote, last_dissent, plan['maxAge'], plan['maxSkew'], stops=stops,
                                   sequence_v2=sequence_v2)
                if 'phaseProposal' in vote:
                    vote['phaseProposal']['fresh'] = usable(vote, 0, vote['decidedAt'], plan['maxAge'], plan['maxSkew'])
                vote['previousPair'] = previous_pair
                previous_pair = _previous_vote(
                    vote, measure_m3=measure_m3, session=session, response='responsePolicy' in plan,
                    sequence_v2=sequence_v2, candidates=candidate_mailbox is not None, agreement=agreement is not None)
                if live_observation:
                    gripper.check_storage()
                    with camera.lock:
                        camera.check()
                        publish(vote)
                logged = vote
                if brake_observer is not None:
                    # 비교 결과는 기록에만 남긴다. 원래 판정과 제어 우편함은 바꾸지 않는다.
                    logged = dict(vote, m3BrakeProposal=brake_observer.observe(
                        camera, frame, side, vote, plan, side_image))
                if advice_buffer is not None:
                    # Keep decidedAt and the control mailbox independent of the advisory pass.
                    detection = advice_buffer.snapshot(frame)
                    logged = dict(vote, yoloAdvice=advise(policy, vote, frame, detection, side, plan))
                line = json.dumps(logged, allow_nan=False)+'\n'
                log.write(line)
                log.flush()
                if running_digest is not None:
                    running_digest.update(line.encode())
                if not live_observation:
                    publish(vote)
                if on_decoded_side is not None:
                    # Do not expose the mutable decision or admission clocks to the observer.
                    on_decoded_side(side, dict(frameId=vote['frameId'], nearFrameId=vote['nearFrameId'],
                        imageSha256=frame['imageSha256'], decidedAt=vote['decidedAt'], action=vote['action'],
                        hasFeatures=vote.get('features') is not None,
                        extClock=vote['extClock'].copy(), nearClock=vote['nearClock'].copy()))
                emitted += 1

            # HTTP deadlines use SIGALRM on the main thread. Only the first pair's
            # side wait and decision can overlap one subsequent gripper GET.
            overlapped = None
            while not stopping.is_set() and time.monotonic() < until:
                # Finish the current capture and persist its full result before checking.
                # A capture or recorder failure keeps its original unsuccessful exit.
                if allow_observation_stop and observation_stop_requested(root):
                    camera.check()
                    break
                if gripper is None or gripper.count == gripper.max_captures:
                    if gripper is not None:
                        gripper.close(keep_uart=uart is not None)
                    block += 1
                    folder = root/('gripper' if block == 1 else f'gripper-{block:02d}')
                    gripper = GripperObservationSource(plan['gripperUrl'] if uart is None else None,
                        session, plan['gripperBootId'], plan['scene'], ArtifactStore(folder),
                        timeout=2., max_captures=100, uart=uart,
                        **(dict(async_storage=True, on_storage_fault=publish_fault) if live_observation else {}))
                    # The directory rotates, but device time and the camera boot continue.
                    gripper.previous_capture_us = previous_capture_us
                    gripper.start(deadline=time.monotonic()+2.)
                first = read_near()
                if first is None:
                    break
                item, _, active, at_request, _ = first
                if (sequence_v2 and gripper_gate is not None and uart is None
                        and 'responsePolicy' in plan and at_request and 'action' in active
                        and active['commandId'] != overlapped and item['sourceEarliest'] > active['after']
                        and gripper.count < gripper.max_captures
                        and time.monotonic() < active.get('firstPairDeadline', 0)
                        and _read_context(active_mailbox, session, plan['controllerBootId']) == active):
                    overlapped = active['commandId']
                    second = _overlap_first_pair(process_pair, first, read_near, publish_fault)
                    if second is None:
                        break
                    process_pair(*second)
                else:
                    process_pair(*first)
        if tracking_failure is not None:
            # The last in-flight pair can fail after the owner has read its
            # final sample. Report failure on join even if the mailbox is missed.
            raise ValueError('m3_tracking_failed_evidence_only')
        if emitted == 0 and not stopping.is_set():
            raise ValueError("no_paired_observations")
        if running_digest is not None:
            decision_digest.value = running_digest.hexdigest().encode()
    finally:
        try:
            publish_fault()
        finally:
            try:
                if gripper is not None:
                    gripper.close()
            finally:
                if camera is not None:
                    closure = camera.close()
                    if closure["status"] == "failed" or not closure["clockBridge"]:
                        raise ValueError("external_capture_closure_unverified")

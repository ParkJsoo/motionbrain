"""저장한 두 카메라의 정지 특징으로 접근 시작과 구동 중 후보 선택을 비교한다.

후보 제한 비교에서는 두 관측 각각에서 이동량을 0으로 둔다.
좌우 변위 비교에서는 정지 후 수평 이동량을 가정해 중심 띠와 영상 범위를 대조한다.
선택적으로 원래 명령과 호스트 판단·제어기 출력 기록을 대조한다. 실물 이동이나 전송 가능 여부는 판정하지 않는다.
"""
from collections import Counter
from itertools import pairwise

from learning.action_journal import digest
from learning.dual_view_policy import (DispatchObservationExpired, VisualControl, intentional_stop,
                                       timely_motion_feedback, usable)
from learning.relative_response_policy import OPEN_START_ACTIONS


def _in_motion(row):
    return any(row.get(k) is not None for k in ('activeCommandId', 'activeAcknowledgedAt',
                                                 'supervisedMotor', 'closeCommandId'))


def lateral_offsets(policy, features, *, left_px, right_px):
    """검토한 정지 장면에서 M5 단발과 왕복의 기하만 비교한다.

    두 입력은 방향별 정지 변위 크기의 (최소, 최대) 픽셀 가정이다. 각 장면에서
    nx와 양쪽 여백만 평행 이동하고 두 변위의 모든 조합을 고려한다. 방향 전환 시
    응답 변화나 실제 궤적, 예외 복귀 창, 정책 선택 및 구동 허용은 추론하지 않는다.
    """
    from learning.action_execution import finite
    from learning.relative_response_policy import normalized
    from learning.sequence_approach import SequenceApproachPolicy

    band = float(policy.center_band)
    if not finite(band) or band <= 0 or not features or not all(map(finite, policy.bounds.ravel().tolist())):
        raise ValueError('invalid_lateral_scene')
    for interval in (left_px, right_px):
        if (len(interval) != 2 or not all(map(finite, interval))
                or not 0 < interval[0] <= interval[1]):
            raise ValueError('invalid_lateral_displacement')

    # 모든 시작점에서 허용되는 공통 이동량. 왼쪽 구동 시 nx가 증가한다.
    starts, lower, upper = [], [], []
    for f in features:
        if (not all(finite(f[k]) for k in ('sx', 'sy', 'nx', 'ny', 'width', 'height', 'gap',
                                          'leftMargin', 'rightMargin'))
                or min(f['width'], f['height']) <= 0 or not 100 <= f['gap'] <= 150
                or f.get('nearObservationMode') or f.get('sideObservationMode')
                or not all(map(finite, f['distalDepth'] or ()))
                or not SequenceApproachPolicy._sweep_clear(f)
                or not all(lo <= q <= hi for lo, q, hi in
                           zip(policy.bounds[0], normalized(f), policy.bounds[1], strict=True))):
            raise ValueError('invalid_lateral_scene')
        starts.append(f['nx'])
        lower.append(max(3-f['leftMargin'], policy.bounds[0, 2]*f['gap']-f['nx']))
        upper.append(min(f['rightMargin']-3, policy.bounds[1, 2]*f['gap']-f['nx']))
    low, high = float(max(lower)), float(min(upper))
    if not low <= 0 <= high:
        raise ValueError('invalid_lateral_scene')

    def projection(first, reverse):
        a, b = first
        lo, hi = min(starts)+a, max(starts)+b
        # 첫 정지 위치의 산포 전체를 중심 띠에 넣을 수 있는 부호 있는 복귀량.
        back_low, back_high = -band-lo, band-hi
        if a > 0:
            back_high = min(0., back_high)
        else:
            back_low = max(0., back_low)
        end_low, end_high = a+reverse[0], b+reverse[1]
        return dict(firstNxPx=[lo, hi], firstWithinView=low <= a and b <= high,
                    firstCentered=-band <= lo and hi <= band,
                    returnDeltaPx=[back_low, back_high] if back_low <= back_high else None,
                    finalNxPx=[min(starts)+end_low, max(starts)+end_high],
                    finalWithinView=low <= end_low and end_high <= high,
                    finalCentered=-band <= min(starts)+end_low and max(starts)+end_high <= band)

    left, right = left_px, (-right_px[1], -right_px[0])
    center = [-band-min(starts), band-max(starts)]
    return dict(controlEligible=False, trainingEligible=False, viewDeltaPx=[low, high],
                centerDeltaPx=center if center[0] <= center[1] else None,
                leftFirst=projection(left, right), rightFirst=projection(right, left))


def _compare(plan, policy, first, last, excluded, last_motion):
    boundary = last.get('candidateVerifiedOffAt')
    menu = last.get('eligibleActions')
    if _in_motion(first) or _in_motion(last):
        return dict(skipped='active_or_postclose')
    if boundary is None or menu is None or first.get('candidateVerifiedOffAt') != boundary:
        return dict(skipped='no_common_off_observation')
    if last_motion is not None and boundary <= last_motion:
        return dict(skipped='await_new_off_confirmation')
    if first.get('eligibleActions') != menu:
        raise ValueError('inconsistent_candidate_menu')
    control = VisualControl(lambda: last, plan['maxAge'], plan['maxSkew'], clock=lambda: last['decidedAt'],
                            dispatch_reserve=plan.get('minDispatchVisualReserve', 0.))
    if first['decidedAt'] >= last['decidedAt'] or any(
            not usable(row, boundary, row['decidedAt'], control.age, control.skew) for row in (first, last)):
        return dict(skipped='invalid_observation_time')
    if any(not row.get('features') for row in (first, last)):
        return dict(skipped='missing_features')
    starts = []
    for row in (first, last):
        features = row['features']
        kwargs = {}
        if 'motionReferences' in plan:
            kwargs['motion_pose'] = dict(session=row['frameId'].rpartition(':')[0], angle=row['candidateShoulderDeg'])
        original = policy.decide(features, eligible=menu, **kwargs)
        if 'motionReferences' in plan and any(digest(original.get(k)) != digest(row.get(k))
                for k in ('reason', 'motionEstimate', 'predictedGainsPx', 'predictionHolds')):
            raise ValueError('recorded_prediction_changed')
        if original['action'] != row['modelAction'] or row['modelAction'] != row['action']:
            raise ValueError('recorded_approach_changed')
        start = original if excluded is None else policy.decide(
            features, eligible=[a for a in menu if a != excluded], **kwargs)
        if kwargs:
            updated = dict(row)
            updated.pop('motionEstimate', None)
            updated.update(start, modelAction=start['action'])
            starts.append(updated)
        else:
            starts.append(dict(row, action=start['action']))
    before, current = starts
    if current['action'] != before['action']:
        return dict(skipped='start_changed')
    if current['action'] not in OPEN_START_ACTIONS:
        return dict(skipped='not_approach', action=current['action'])
    if 'motionReferences' in plan:
        from learning.dual_view_policy import stable_sequence_pair
        if not stable_sequence_pair(policy, before, current):
            return dict(skipped='unstable_prediction')
    # Use the recorded decision time, never the wall clock of the replay.
    if not control.admission(dict(current, previousPair=before), boundary):
        return dict(skipped='ineligible_pair')
    try:
        control.require_dispatch_reserve(last, last['decidedAt'])
    except DispatchObservationExpired:
        return dict(skipped='insufficient_reserve')
    feedback = []
    for row in starts:
        features = row['features']
        active = dict(label=row['action'], startFeatures=features)
        vote = policy.decide(features, active_action=active)
        feedback.append(dict(action=vote['action'], reason=vote['reason']))
    return dict(start=current['action'], feedback=feedback,
                disagreements=sum(v['action'] != current['action'] for v in feedback))


def replay_approach(plan, policy, rows, *, session, excluded=None):
    """Compare adjacent decisions in one log. Never join across missing observations."""
    if excluded is not None and (excluded not in OPEN_START_ACTIONS or excluded not in plan['profiles']):
        raise ValueError('invalid_replay_exclusion')
    if not rows or rows[0]['previousPair'] is not None:
        raise ValueError('missing_observation_start')
    sources = {'frameId': session, 'nearFrameId': plan['gripperBootId']}
    previous_index = dict.fromkeys(sources, -1)
    for row in rows:
        for key, source in sources.items():
            prefix, _, index = row[key].rpartition(':')
            if prefix != source or not index.isdecimal() or int(index) <= previous_index[key]:
                raise ValueError('unordered_or_foreign_frame')
            previous_index[key] = int(index)
        menu = row.get('eligibleActions', [])
        if not isinstance(menu, list) or len(set(menu)) != len(menu) or not set(menu).issubset(plan['profiles']):
            raise ValueError('unregistered_candidate')
    windows = []
    last_motion = None
    required = ('frameId', 'nearFrameId', 'action', 'extClock', 'nearClock')
    context = ('activeCommandId', 'closeCommandId', 'candidateVerifiedOffAt',
               'nearObservationMode', 'sideObservationMode')
    for first, last in pairwise(rows):
        prior = last.get('previousPair')
        if (not prior or any(prior[k] != first[k] for k in required)
                or any(prior.get(k) != first.get(k) for k in context)
                or 'motionReferences' in plan and digest(prior.get('motionEstimate')) != digest(first.get('motionEstimate'))
                or (prior.get('features') or {}).get('sideTracking')
                != (first.get('features') or {}).get('sideTracking')):
            raise ValueError('broken_observation_history')
        # Clearing the command slot does not establish a new stationary pose.
        if _in_motion(first):
            last_motion = max(last_motion or 0, first['decidedAt'])
        result = _compare(plan, policy, first, last, excluded, last_motion)
        windows.append(dict(frames=[[r['frameId'], r['nearFrameId']] for r in (first, last)], **result))
    counts = Counter(str(w['disagreements']) for w in windows if 'disagreements' in w)
    skipped = Counter(w['skipped'] for w in windows if 'skipped' in w)
    return dict(scope='offline_stationary_features_only', excludedFromStart=excluded,
                observations=len(rows), compared=sum(counts.values()), disagreementCounts=counts,
                skipped=skipped, windows=windows)


def _receipt(plan, catalog, result, admitted, previous):
    """Check the selected output slice. This cannot prove physical movement."""
    from learning.action_execution import canonical_request, checked_record, finite, selected_outputs
    from learning.dual_view_policy import ACTIONS
    from learning.runner import KNOWN_TERMINAL

    cid, label = result['commandId'], result['actionLabel']
    action = result['action']
    request = canonical_request(action['request'])
    pose = result['startPoseChecks'][-1]
    boot = plan['controllerBootId']
    if (result['dispatchAttempted'] is not True or request != catalog.request(label, pose['shoulderDeg'], boot, cid)
            or admitted['eligibleActions'] != catalog.eligible_at(pose['shoulderDeg'])
            or result['offConfirmedAt'] != admitted['candidateVerifiedOffAt']):
        raise ValueError('unverified_dispatch')
    rec = checked_record(action['record'], request)
    bounds = action['outputSequenceBounds']
    if (rec['state'] not in KNOWN_TERMINAL or type(bounds['first']) is not int or bounds['first'] < 1
            or type(bounds['last']) is not int or bounds['evidenceRef'] != 'host-journal:' + cid):
        raise ValueError('unverified_terminal')
    start, end = action['startHostBounds'], action['outputOffHostBounds']
    if (not start['clockId'] or start['clockId'] != end['clockId'] or not finite(pose['offConfirmedAt'])
            or not all(finite(b[k]) for b in (start, end) for k in ('earliest', 'latest'))
            or not admitted['decidedAt'] <= start['earliest'] <= start['latest'] <= end['latest']
            or not result['offConfirmedAt'] <= pose['offConfirmedAt'] <= start['earliest']
            or not start['earliest'] <= end['earliest'] <= end['latest']
            or end['latest']-start['earliest']+.001 < rec['elapsedMs']/1000):
        raise ValueError('unverified_command_time')
    if previous and (previous['ordinal']+1 != rec['ordinal'] or previous['last']+1 != bounds['first']
                     or previous['clockId'] != start['clockId'] or previous['off'] >= result['offConfirmedAt']):
        raise ValueError('discontinuous_command_history')
    baseline = dict(bootId=boot, entries=[dict(sequence=bounds['first']-1)], dropped=0)
    writes = selected_outputs(action['outputLog'], rec, baseline)['entries']
    if (writes != action['outputLog']['entries'] or writes[-1]['sequence'] != bounds['last']
            or any(not 0 <= e['pwm']*ACTIONS[label][1] <= (abs(request['pwm']) or 255) for e in writes)):
        raise ValueError('unverified_command_output')
    return dict(ordinal=rec['ordinal'], first=bounds['first'], last=bounds['last'], clockId=start['clockId'],
                off=end['latest'], nonzeroOutput=any(e['pwm'] for e in writes), controllerState=rec['state'],
                controllerReason=rec['reason'])


def _polls(plan, result, admitted, pairs, *, request, now, ack, off=None):
    """Replay the actual polling times, including repeated reads of the same pair."""
    from learning.action_execution import finite

    sample = admitted
    control = VisualControl(lambda: sample, plan['maxAge'], plan['maxSkew'], clock=lambda: now,
                            dispatch_reserve=plan.get('minDispatchVisualReserve', 0.))
    if not control.admission(admitted, result['offConfirmedAt']):
        raise ValueError('expired_admission')
    control.require_dispatch_reserve(admitted, now)
    trace = []
    poll = control.feedback(result['actionLabel'], result['offConfirmedAt'], trace,
                            active_context='lastUnsafeHold' in admitted)
    observed = set()
    first = None
    for saved in result['motionFeedback']:
        frames = tuple(saved['frames'])
        row = pairs.get(frames)
        if off is None and frames == (None, None):
            # A stopped camera or mailbox timeout publishes a veto without a frame.
            # Reproduce that exact poll, never count it as an observation.
            row = dict(fault=True, action='hold', decidedAt=saved['at'])
        if (not row or not finite(saved['at']) or not max(now, ack) <= saved['at']
                or off is not None and saved['at'] > off
                or not sample['decidedAt'] <= row['decidedAt'] <= saved['at']
                or trace and (saved['at'] <= now or trace[-1]['decision'] == 'cancel')):
            raise ValueError('unverified_feedback_time_or_pair')
        now, sample = saved['at'], row
        poll(request, ack)
        vote = trace[-1]
        # Earlier recordings omitted the active context or the visual deadline.
        if (saved.get('unsafeHoldSinceAdmission') is not vote.get('unsafeHoldSinceAdmission')
                or type(saved['postAckPair']) is not bool or any(saved[k] != v for k, v in vote.items()
                if k not in ('activeCommandId', 'activeAcknowledgedAt', 'visualDeadline') or k in saved)
                or vote['postAckPair'] and (row['activeCommandId'] != result['commandId']
                                            or row['activeAcknowledgedAt'] != ack)):
            raise ValueError('recorded_feedback_changed')
        if vote['postAckPair']:
            observed.add(frames)
            if first is None:
                first = vote
    if result.get('gripperReleaseAfterAckAt') is not None:
        release = result['gripperReleaseAfterAckAt']
        if not trace or not finite(release) or not ack <= release <= trace[0]['at']:
            raise ValueError('unverified_feedback_release')
    if type(result['observedRunningPairs']) is not int or len(observed) != result['observedRunningPairs']:
        raise ValueError('inconsistent_feedback_outcome')
    return dict(firstPostAck=first, lastPoll=trace[-1] if trace else None, polls=len(trace),
                observedPairs=len(observed))


def _feedback(plan, result, admitted, pairs):
    from learning.action_execution import finite

    action = result['action']
    start = action['startHostBounds']
    off = action['outputOffHostBounds']['latest']
    votes = _polls(plan, result, admitted, pairs, request=action['request'],
                   now=start['earliest'], ack=start['latest'], off=off)
    last = votes['lastPoll']
    attempted = result.get('cancelAttempted', False)
    confirmed = result.get('cancelConfirmed', False)
    if (type(confirmed) is not bool
            or attempted is not bool(last and last['decision'] == 'cancel')
            or confirmed and (not attempted or action['record']['state'] != 'cancelled'
                              or action['record']['reason'] != 'cancelled')):
        raise ValueError('inconsistent_feedback_outcome')
    if attempted:
        cancel = result.get('cancelHostBounds')
        if (not cancel or cancel['clockId'] != start['clockId'] or not finite(cancel['earliest'])
                or not finite(cancel['latest']) or not last['at'] <= cancel['earliest'] <= cancel['latest'] == off):
            raise ValueError('unverified_cancel_time')
    elif 'cancelHostBounds' in result:
        raise ValueError('unexpected_cancel_time')
    # 구버전 원장에 사유가 없어도 출력 완료와 구동 중 영상 확인은 별개다.
    missing = action['record']['state'] == 'completed' and not timely_motion_feedback(action, votes['firstPostAck'])
    if 'visualTerminationUnverified' in result and (result['visualTerminationUnverified'] is not True or not missing):
        raise ValueError('inconsistent_feedback_outcome')
    if missing:
        votes['visualTerminationUnverified'] = True
    deadline = (last['visualDeadline'] if last else
                min(admitted[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + plan['maxAge'])
    if 'observationExpiredAt' in result and (confirmed or result['observationExpiredAt'] != deadline or off < deadline):
        raise ValueError('unverified_terminal_expiry')
    if 'observationExpiredAt' in result or not attempted and off >= deadline:
        votes['observationExpiredAt'] = deadline
    return dict(votes, cancelAttempted=attempted, cancelConfirmed=confirmed)


def _host_ready(plan, result, admitted, ack):
    """Bound the pre-submit check using only recorded host events."""
    from learning.action_execution import finite

    pose = result['startPoseChecks'][-1]
    boundary, proved, decision = result['offConfirmedAt'], pose['offConfirmedAt'], admitted['decidedAt']
    aligned = plan.get('ackAlignedGripperCapture', False)
    overlap = plan.get('overlapPoseWithCapture', False)
    pause = result.get('gripperPauseConfirmedAt') if aligned else ack
    if (not all(finite(t) for t in (ack, pause, proved, boundary, decision))
            or type(aligned) is not bool or type(overlap) is not bool
            or not aligned and ('gripperPauseConfirmedAt' in result or 'gripperReleaseAfterAckAt' in result)
            or not overlap and ('gripperPausedAt' in result or 'queryStartedAt' in pose)
            or not boundary <= proved <= pause <= ack or decision > pause):
        raise ValueError('unverified_host_feedback')
    if aligned:
        admissions = result.get('alignedPoseAdmissions')
        if (not admissions or admissions[-1] != result['admissionPairs']
                or result.get('gripperReleaseAfterAckAt') is None
                or not usable(admitted, boundary, pause, plan['maxAge'], plan['maxSkew'])
                or not overlap and decision > proved):
            raise ValueError('unverified_aligned_admission')
    if overlap:
        paused, query = result.get('gripperPausedAt'), pose.get('queryStartedAt')
        if (not aligned or not finite(paused) or not finite(query)
                or not boundary <= query <= proved or not decision <= paused <= proved):
            raise ValueError('unverified_pose_overlap')
    ready = max(decision, proved)
    reserve = plan.get('minDispatchVisualReserve', 0.)
    if reserve:
        remaining = result.get('dispatchVisualRemainingMs')
        deadline = min(admitted[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) + plan['maxAge']
        if (not finite(remaining) or remaining < reserve * 1000
                or not (deadline - pause) * 1000 <= remaining <= (deadline - ready) * 1000):
            raise ValueError('unverified_dispatch_reserve')
    return ready


def _host_polls(plan, catalog, result, admitted, pairs, previous):
    """Reconcile the host's observations without assuming a dispatch time or an OFF receipt."""
    from learning.action_execution import checked_record, finite

    pose = result['startPoseChecks'][-1]
    ack = result['motionFeedback'][0]['acknowledged']
    ready = _host_ready(plan, result, admitted, ack)
    if (result['offConfirmedAt'] != admitted['candidateVerifiedOffAt']
            or previous and previous['off'] >= result['offConfirmedAt']
            or admitted['eligibleActions'] != catalog.eligible_at(pose['shoulderDeg'])):
        raise ValueError('unverified_host_feedback')
    request = catalog.request(result['actionLabel'], pose['shoulderDeg'], plan['controllerBootId'], result['commandId'])
    votes = _polls(plan, result, admitted, pairs, request=request, now=ready, ack=ack)
    last = votes['lastPoll']
    # A read failure can trigger a defensive cancel even after a continue vote.
    if last['decision'] == 'cancel' and result.get('cancelAttempted') is not True:
        raise ValueError('inconsistent_feedback_outcome')
    if 'cancelHostBounds' in result:
        cancel = result['cancelHostBounds']
        if (last['decision'] != 'cancel' or not cancel or not cancel.get('clockId')
                or not finite(cancel.get('earliest')) or not finite(cancel.get('latest'))
                or not last['at'] <= cancel['earliest'] <= cancel['latest']):
            raise ValueError('unverified_cancel_time')
    if 'cancelRecord' in result:
        if result.get('cancelAttempted') is not True:
            raise ValueError('inconsistent_feedback_outcome')
        checked_record(result['cancelRecord'], request)
    return votes


def _blocked_close(plan, catalog, result, pairs, windows, previous):
    """A rejected close has two model votes and one final pose, but no executor receipt."""
    from learning.action_execution import SCHEMA, finite

    frames = result['admissionPairs']
    checks = result['startPoseChecks']
    boundary = result['offConfirmedAt']
    if (set(result) != {'schemaVersion', 'commandId', 'executionState', 'reason', 'dispatchAttempted',
                        'automaticRetry', 'physicalArrivalVerified', 'trainingEligible', 'observedRunningPairs',
                        'motionFeedback', 'actionLabel', 'offConfirmedAt', 'admissionPairs', 'shoulderRangeDeg',
                        'candidateShoulderDeg', 'startPoseChecks'}
            or result['schemaVersion'] != SCHEMA or result['physicalArrivalVerified'] is not False
            or result['trainingEligible'] is not False or result['motionFeedback'] != []
            or type(result['observedRunningPairs']) is not int or result['observedRunningPairs'] != 0
            or len(checks) != 1 or len(frames) != 2 or not finite(boundary)
            or previous and previous['off'] >= boundary):
        raise ValueError('unverified_close_rejection')
    window = windows.get(tuple(frames[-1]))
    if (not window or window['frames'] != frames or window.get('skipped') != 'not_approach'
            or window.get('action') != 'gripper/close'):
        raise ValueError('unmatched_close_admission')
    first, last = (pairs[tuple(pair)] for pair in frames)
    pose = checks[0]
    angle, proved = pose['shoulderDeg'], pose['offConfirmedAt']
    _, lo, hi = catalog.profiles['gripper/close']
    control = VisualControl(lambda: last, plan['maxAge'], plan['maxSkew'], clock=lambda: last['decidedAt'])
    query = pose.get('queryStartedAt', proved)
    if (first.get('fault') or last.get('fault') or not finite(proved) or not finite(query)
            or ('queryStartedAt' in pose) != plan.get('overlapPoseWithCapture', False)
            or not last['decidedAt'] <= query <= proved
            or not control.admission(dict(last, previousPair=first), boundary, candidate_boundary=boundary)
            or last['eligibleActions'] != catalog.eligible_at(result['candidateShoulderDeg'])
            or result['shoulderRangeDeg'] != ([lo, hi] if lo is not None else None)):
        raise ValueError('unverified_close_pose_or_votes')
    # The ordinary replay catalog checks the pose and identity without submitting a command.
    catalog.request('gripper/close', angle, plan['controllerBootId'], result['commandId'])
    return frames


def replay_commands(plan, policy, catalog, rows, report, actions):
    """One entry per logged command, never per window or independent trial."""
    from learning.dual_view_capture import effective_vote

    if report['excludedFromStart'] is not None:
        raise ValueError('counterfactual_command_link')
    if type(plan['maxActions']) is not int or not 0 <= len(actions) <= plan['maxActions']:
        raise ValueError('command_budget_exceeded')
    pairs = {(r['frameId'], r['nearFrameId']): r for r in rows}
    windows = {tuple(w['frames'][-1]): w for w in report['windows']}
    commands, active, dissent = [], {}, {}
    stops = {} if any('lastUnsafeHold' in row for row in rows) else None
    if stops is None and any('transitionOffSequence' in a or 'transitionOutputError' in a
                             or any('unsafeHoldSinceAdmission' in f for f in a.get('motionFeedback', ()))
                             for a in actions):
        raise ValueError('recorded_feedback_changed')
    cancelled = set()
    previous = None
    for i, result in enumerate(actions):
        cid, label = result['commandId'], result['actionLabel']
        state = result['executionState']
        if ('transitionOutputError' in result or 'observationExpiredAt' in result) and i+1 < len(actions):
            raise ValueError('continued_after_stop')
        if label in cancelled:
            raise ValueError('cancelled_action_reselected')
        blocked = result['reason'] == 'return_path_unavailable'
        if (not cid or cid in active or result['automaticRetry'] is not False or result.get('replayed')
                or result.get('recoveredAfterReadError')
                or blocked and (label != 'gripper/close' or state != 'not_sent')
                or not blocked and label not in OPEN_START_ACTIONS):
            raise ValueError('unsupported_or_repeated_command')
        item = dict(commandId=cid, actionLabel=label, executionState=state, reason=result['reason'])
        commands.append(item)
        if state != 'known_terminal':
            if (state not in ('not_sent', 'outcome_unknown') or i+1 != len(actions)
                    or 'action' in result or state == 'not_sent' and result['dispatchAttempted'] is not False):
                raise ValueError('unverified_command_history')
            if blocked:
                item['admissionPairs'] = _blocked_close(plan, catalog, result, pairs, windows, previous)
            item.update(dispatchAttempted=result['dispatchAttempted'], feedbackVerified=False)
            if not result.get('motionFeedback'):
                if result.get('observedRunningPairs', 0) != 0:
                    raise ValueError('inconsistent_feedback_outcome')
                break
            if state != 'outcome_unknown' or result['dispatchAttempted'] is not True:
                raise ValueError('unverified_command_history')
        frames = result['admissionPairs']
        if len(frames) != 2 or not result['startPoseChecks']:
            raise ValueError('unmatched_admission')
        key = tuple(frames[-1])
        window = windows.get(key)
        if not window or frames != window['frames'] or window.get('start') != label:
            raise ValueError('unmatched_admission')
        admitted = pairs[key]
        if state == 'outcome_unknown':
            votes = _host_polls(plan, catalog, result, admitted, pairs, previous)
            item['hostFeedback'] = dict(votes, admissionPairs=frames, disagreements=window['disagreements'])
            active[cid] = dict(ack=votes['lastPoll']['acknowledged'], polls=votes['polls'],
                               action=dict(label=label, startFeatures=admitted['features']))
            break
        previous = _receipt(plan, catalog, result, admitted, previous)
        feedback = _feedback(plan, result, admitted, pairs)
        item.update(previous, **feedback, admissionPairs=frames, disagreements=window['disagreements'])
        if i+1 < len(actions) and ('visualTerminationUnverified' in feedback or 'observationExpiredAt' in feedback):
            raise ValueError('continued_after_stop')
        if stops is not None and feedback['cancelConfirmed']:
            if i+1 < len(actions) and not intentional_stop(result, label, feedback['lastPoll'], active_context=True):
                raise ValueError('continued_after_stop')
            cancelled.add(label)
        if (i+1 < len(actions) and not feedback['cancelConfirmed']
                and (feedback['cancelAttempted'] or previous['controllerState'] != 'completed')):
            raise ValueError('continued_after_stop')
        active[cid] = dict(ack=result['action']['startHostBounds']['latest'], polls=feedback['polls'],
                           action=dict(label=label, startFeatures=admitted['features']))
    for row in rows:
        cid = row.get('activeCommandId')
        ack = row.get('activeAcknowledgedAt')
        if ((cid is None) != (ack is None) or cid is not None
                and min(row[k]['sourceEarliest'] for k in ('extClock', 'nearClock')) <= ack):
            raise ValueError('invalid_active_capture_time')
        if cid is not None:
            if cid not in active or not active[cid]['polls'] or ack != active[cid]['ack']:
                raise ValueError('unmatched_active_observation')
            if row.get('features'):
                vote = policy.decide(row['features'], active_action=active[cid]['action'])
                if vote['action'] != row['modelAction'] or vote['reason'] != row['reason']:
                    raise ValueError('recorded_active_choice_changed')
            elif row['modelAction'] != 'hold':
                raise ValueError('missing_active_features')
        check = dict(row, action=row['modelAction'])
        effective_vote(check, dissent, plan['maxAge'], plan['maxSkew'], stops=stops)
        if stops is not None and (type(row.get('lastUnsafeHold')) not in (float, int)
                                  or check['lastUnsafeHold'] != row['lastUnsafeHold']):
            raise ValueError('recorded_hold_changed')
        if check['action'] != row['action'] or dissent != row['lastDissent']:
            raise ValueError('recorded_dissent_changed')
    return commands


def observed_changes(plan, rows, commands):
    """재생을 통과한 명령별 영상 변화 진단. 저장된 특징만 사용하며 학습과 구동에서 제외한다."""
    from learning.action_execution import finite

    keys = ('sx', 'sy', 'nx', 'ny', 'gap')
    frames = {(r['frameId'], r['nearFrameId']): i for i, r in enumerate(rows)}
    out = []
    for i, cmd in enumerate(commands):
        item = dict(commandId=cmd['commandId'], trainingEligible=False, controlEligible=False)
        out.append(item)
        if cmd.get('controllerState') != 'completed':
            item['excluded'] = cmd.get('controllerState', cmd['executionState'])
            continue
        if cmd['cancelAttempted'] or not cmd['nonzeroOutput']:
            item['excluded'] = 'cancel_attempted_or_no_output'
            continue
        if 'visualTerminationUnverified' in cmd or 'observationExpiredAt' in cmd:
            item['excluded'] = 'visual_termination_unverified'
            continue
        start = frames[tuple(cmd['admissionPairs'][-1])]
        before = rows[start]
        limit = len(rows)
        if i+1 < len(commands):
            following = commands[i+1]
            # The next admission predates dispatch, even when the receipt is missing.
            admission = following.get('admissionPairs') or following.get('hostFeedback', {}).get('admissionPairs')
            if admission:
                limit = frames[tuple(admission[-1])] + 1
            elif following['executionState'] != 'not_sent':
                item['excluded'] = 'unknown_next_dispatch'
                continue
        item['excluded'] = 'missing_two_fresh_off_pairs'
        for first, last in pairwise(rows[start+1:limit]):
            boundary = first.get('candidateVerifiedOffAt')
            if (not finite(boundary) or boundary <= cmd['off'] or boundary != last.get('candidateVerifiedOffAt')
                    or first['decidedAt'] >= last['decidedAt'] or last['decidedAt'] > rows[limit-1]['decidedAt']
                    or any(first[k]['sourceEarliest'] >= last[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
                    or any(_in_motion(r) or r.get('fault') or not r.get('features')
                           or not usable(r, boundary, r['decidedAt'], plan['maxAge'], plan['maxSkew'])
                           for r in (first, last))):
                continue
            samples = (before, first, last)
            if any(not finite(r['features'].get(k)) for k in keys for r in samples):
                item['excluded'] = 'invalid_features'
                break
            if any(before.get(k) != r.get(k) for k in ('nearObservationMode', 'sideObservationMode')
                   for r in (first, last)):
                item['excluded'] = 'observation_mode_changed'
                break
            del item['excluded']
            item.update(frames=[[r['frameId'], r['nearFrameId']] for r in samples],
                        featureDelta={k: last['features'][k]-before['features'][k] for k in keys},
                        postPairDifference={k: last['features'][k]-first['features'][k] for k in keys})
            break
    return out

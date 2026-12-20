"""M3 단발 감독 계측. 영상은 동작을 보류하거나 취소할 수 있다."""
import time
from learning.action_execution import finite
from learning.dual_view_capture import _send_context
from learning.dual_view_policy import usable


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def earliest(pair):
    return min(pair[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))


def validate_pair(pair, boundary, now, session, previous=None, cid=None, ack=None):
    require(isinstance(pair, dict) and not pair.get('fault') and pair['session'] == session
            and pair['action'] == 'observe' and pair['reason'] == 'supervised_m3'
            and pair['activeCommandId'] == cid and pair['activeAcknowledgedAt'] == ack
            and finite(pair['decidedAt']) and pair['decidedAt'] <= now
            and usable(pair, boundary, pair['decidedAt'], .69, .69)
            and usable(pair, boundary, now, .69, .69), 'm3_pair_invalid')
    for key, stamp in (('frameId', 'extClock'), ('nearFrameId', 'nearClock')):
        require(isinstance(pair[key], str) and pair[key] and (previous is None or (
            previous[key] != pair[key] and previous[stamp]['sourceLatest'] < pair[stamp]['sourceEarliest'])),
            'm3_frame_reused_or_reordered')


def _archive_failed_pairs(first, latest, session, boundary, count, until, clock, sleep):
    """정지 후에도 첫 실패는 유지한다. 새로운 양안 원본을 기다린 뒤 반드시 실패로 끝낸다."""
    failure = first['trackingFailure']
    pair, previous = first, None
    seen = {'frameId': set(), 'nearFrameId': set()}
    while clock() < until:
        require(pair and pair.get('fault') is True and pair.get('evidenceOnly') is True
                and pair.get('controlEligible') is False and pair.get('trainingEligible') is False
                and pair.get('action') == 'hold' and pair.get('session') == session
                and pair.get('trackingFailure') == failure, 'm3_fault_archive_interrupted')
        # Only count independent pairs after the owner has cleared the active
        # command and both source intervals start after the supplied boundary.
        if (pair['activeCommandId'] is None and pair['activeAcknowledgedAt'] is None
                and usable(pair, boundary, pair['decidedAt'], .69, .69)
                and pair['decidedAt'] <= clock() and usable(pair, boundary, clock(), .69, .69)
                and all(isinstance(pair[key], str) and pair[key] and pair[key] not in seen[key] for key in seen)
                and (previous is None or all(
                    previous[k]['sourceLatest'] < pair[k]['sourceEarliest'] for k in ('extClock', 'nearClock')))):
            for key in seen:
                seen[key].add(pair[key])
            if len(seen['frameId']) == count:
                raise ValueError('m3_tracking_failed_evidence_only')
            previous = pair
        sleep(.01)
        pair = latest()
    raise ValueError('m3_fault_archive_incomplete')


def stable_samples(latest, session, boundary, count=4, *, clock=time.monotonic, sleep=time.sleep):
    samples = []
    until = clock()+6
    while clock() < until:
        pair = latest()
        if pair:
            if pair.get('fault') and pair.get('evidenceOnly') and pair.get('trackingFailure'):
                _archive_failed_pairs(pair, latest, session, boundary, count, until, clock, sleep)
            require(not pair.get('fault'), 'm3_camera_unavailable')
            if earliest(pair) > boundary and (not samples or pair['frameId'] != samples[-1]['frameId']):
                validate_pair(pair, boundary, clock(), session, samples[-1] if samples else None)
                samples.append(pair)
                if len(samples) == count:
                    return samples
        sleep(.01)
    raise ValueError('m3_stable_samples_missing')


def _vision(request, reference):
    from learning.action_execution import M3_RETURN_PREFIX, M3_SAMPLE_PREFIX
    if request['commandId'].startswith(M3_SAMPLE_PREFIX):
        from learning import m3_sample_vision as vision
    elif request['commandId'].startswith(M3_RETURN_PREFIX):
        if reference.get('sideMode') == 'm3_pose_return_start':
            from learning import m3_pose_return_vision as vision
        else:
            from learning import m3_return_vision as vision
    else:
        from learning import m3_visual_measurement as vision
    return vision


class MeasurementFeedback:
    def __init__(self, request, session, latest, mailbox, gate, boundary, reference,
                 *, clock=time.monotonic, sleep=time.sleep):
        self.request, self.session = request, session
        self.latest, self.mailbox, self.gate = latest, mailbox, gate
        self.boundary, self.reference = boundary, reference
        self.clock, self.sleep = clock, sleep
        self.ack = self.deadline = self.last = None
        self.anchor_id = self.anchor_x = None
        self.trace = []
        self.abort = None
        self.dispatch_pair = self.failure_pair = self.failure_received_at = None

    def guard(self, request):
        require(self.request == request and self.last is None, 'm3_dispatch_changed')
        vision = _vision(request, self.reference)
        self.gate.request_pause()
        until = self.clock()+.69
        while not self.gate.paused.is_set():
            require(self.clock() < until, 'm3_pause_timeout')
            self.sleep(.002)
        pair = self.latest()
        validate_pair(pair, self.boundary, self.clock(), self.session)
        previous = pair['previousPair']
        validate_pair(previous, self.boundary, self.clock(), self.session)
        validate_pair(pair, self.boundary, self.clock(), self.session, previous)
        vision.baseline([self.reference, previous['features'], pair['features']])
        vision.check_motion(self.reference, pair['features'], previous['features'])
        self.dispatch_pair = self.last = pair
        self.anchor_id, self.anchor_x = pair['frameId'], pair['features']['anchorX']
        self.deadline = earliest(pair)+.69
        self.verify_dispatch(request)

    def expiry(self):
        return self.deadline

    def verify_dispatch(self, request):
        require(self.request == request and self.last and self.ack is None and not self.abort
                and self.gate.paused.is_set() and self.latest() == self.last, 'm3_dispatch_changed')
        now = self.clock()
        require(self.deadline-now >= .4 and usable(self.last['previousPair'], self.boundary, now, .69, .69),
                'm3_dispatch_reserve_missing')

    def __call__(self, request, ack):
        try:
            now = self.clock()
            require(self.request == request and self.last and not self.abort
                    and finite(ack) and ack <= now < self.deadline, 'm3_feedback_expired')
            cid = request['commandId']
            if self.ack is None:
                require(self.gate.paused.is_set() and self.last['decidedAt'] <= ack, 'm3_ack_unaligned')
                self.ack = ack
                _send_context(self.mailbox, dict(session=self.session, boot=request['bootId'],
                    commandId=cid, supervisedMotor=3, after=ack, reference=self.reference,
                    last=self.last['features'], anchorFrameId=self.last['frameId'], firstPairDeadline=self.deadline))
                self.gate.resume()
            require(self.ack == ack, 'm3_ack_changed')
            current = self.latest()
            if current and current.get('fault') and current.get('trackingFailure'):
                # 취소에 앞서 추가 판독을 하지 않는다. 사후 심사에서 최초 실패의 시각과 명령을 대조한다.
                self.failure_pair, self.failure_received_at = current, self.clock()
                raise ValueError('m3_tracking_failed_' + current['trackingFailure']['reason'])
            require(current and not current.get('fault'), 'm3_camera_lost')
            if current['frameId'] != self.last['frameId']:
                validate_pair(current, ack, self.clock(), self.session, self.last, cid, ack)
                require(current['features']['anchorFrameId'] == self.anchor_id
                        and current['features']['anchorX'] == self.anchor_x, 'm3_anchor_reference_changed')
                previous = self.trace[-1]['delta'] if self.trace else self.last['features']
                delta = _vision(request, self.reference).check_motion(self.reference, current['features'], previous)
                require(self.clock() < self.deadline, 'm3_feedback_gap')
                self.trace.append(dict(acceptedAt=self.clock(), pair=current, delta=delta))
                self.last = current
                self.deadline = earliest(current)+.69
            else:
                require(current == self.last, 'm3_frame_changed')
            require(self.clock() < self.deadline, 'm3_feedback_expired')
            return 'continue'
        except Exception as exc:
            self.abort = self.abort or type(exc).__name__ + ' ' + str(exc)[:100]
            return 'cancel'

    def close(self):
        _send_context(self.mailbox, None)
        self.gate.resume()

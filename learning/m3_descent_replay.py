"""모의 V2 실행기에서 M3 한 구간을 재생한다. 장치 전송 경로는 없다."""
from copy import deepcopy

from learning.dual_view_capture import effective_vote
from learning.dual_view_policy import transition_output, usable
from learning.occluded_jaw import _require
from learning.sequence_approach import observed_progress, stable_pair

LABEL = 'elbow/down'


class M3DescentReplay:
    """run_actions의 ACK 및 출력 검증 경계와 연속 영상 판독을 연결한다."""

    def __init__(self, observer):
        self.observer = observer
        self.request = self.start = self.ack = self.off = None
        self.last = None
        self.failed = False
        self.dissent, self.stops = {}, {}
        self.seen = set()

    def _begin(self):
        # 한 번이라도 입력이 끊기거나 검사에 실패하면 같은 구간을 재개하지 않는다.
        _require(not self.failed, 'm3_replay_ended')
        self.failed = True

    def active(self, request, vote, ack):
        if request is None:
            return
        self._begin()
        _require(self.request is None and vote == self.last and vote.get('previousPair')
                 and vote['action'] == LABEL and request['motor'] == 3 and request['pwm'] > 0
                 and vote['decidedAt'] <= ack and usable(vote, 0, ack, .69, .69),
                 'invalid_m3_replay_ack')
        self.request, self.start, self.ack = deepcopy(request), deepcopy(vote['features']), ack
        self.failed = False

    def terminal(self, result, cursor):
        """출력 전이와 다섯 축 OFF를 확인해야 정지 후 관측으로 넘어간다."""
        self._begin()
        _require(self.request is not None and self.off is None
                 and type(cursor) is int and self.observer.replay_stopped
                 and self.observer.flow.brake is not None
                 and result['executionState'] == 'known_terminal'
                 and result.get('plannedStopConfirmed') is True and not result.get('cancelAttempted')
                 and result['action']['record']['reason'] == 'planned_stop'
                 and result['action']['record']['state'] == 'completed'
                 and result['action']['record']['outputOff'] is True, 'unconfirmed_m3_brake')
        output = transition_output(result, LABEL, self.request, cursor, None)
        _require(output['off'] >= self.last['decidedAt'] >= self.ack, 'invalid_m3_stop_time')
        self.off, self.last = output['off'], None
        self.failed = False

    def pair(self, index, rgb, features, sample, labels, boundary):
        """sample은 판정 시각과 두 영상의 식별자·원시각을 포함한다."""
        self._begin()
        _require(sample.get('fault', False) is False, 'm3_replay_camera_fault')
        now = sample['decidedAt']
        running = self.request is not None and self.off is None
        command = self.request['commandId'] if running else None
        ack = self.ack if running else None
        _require(sample.get('activeCommandId', command) == command
                 and sample.get('activeAcknowledgedAt', ack) == ack
                 and sample.get('closeCommandId') is None
                 and sample.get('candidateVerifiedOffAt', boundary) == boundary,
                 'm3_replay_context_mismatch')
        after = self.ack if running else boundary
        _require((self.off is None or boundary >= self.off)
                 and (self.last is None or now >= self.last['decidedAt'])
                 and usable(sample, after, now, .69, .69), 'stale_m3_replay_pair')
        for view, key in (('extClock', 'frameId'), ('nearClock', 'nearFrameId')):
            identity = (key, sample[key])
            _require(identity not in self.seen and (self.last is None or
                     sample[view]['sourceEarliest'] > self.last[view]['sourceEarliest']),
                     'reused_m3_replay_pair')
            self.seen.add(identity)
        active = None
        if running:
            earliest = min(sample[k]['sourceEarliest'] for k in ('extClock', 'nearClock'))
            active = dict(label=LABEL, startFeatures=self.start,
                          observedAfterAckMs=int((earliest-self.ack)*1000))
        self.observer.advance(index, rgb)
        decision = self.observer.compare(features, labels, replay_action=active)
        if self.off is not None:
            # 기록용 정지 판정이다. 다음 방향으로의 실행은 허용하지 않는다.
            f = decision['features']
            _require(observed_progress(self.start, f, LABEL), 'visual_progress_unverified')
            final = self.observer.policy.decide(f, eligible=labels)
            decision.update(action='hold', reason=final['reason'], profile=final.get('profile'),
                            nextProposal=final['action'])
        elif not running:
            _require(decision['action'] == LABEL and LABEL in labels, 'm3_descent_not_selected')
        packet = {k: sample[k] for k in ('frameId', 'nearFrameId', 'extClock', 'nearClock', 'decidedAt')}
        packet.update(decision, candidateVerifiedOffAt=boundary, eligibleActions=labels,
                      activeCommandId=command, activeAcknowledgedAt=ack, closeCommandId=None)
        effective_vote(packet, self.dissent, .69, .69, stops=self.stops, sequence_v2=True)
        if not running and self.last is not None and stable_pair(
                self.last, packet, check_depth=True, check_side=True):
            packet['previousPair'] = {k: v for k, v in self.last.items() if k != 'previousPair'}
        self.last = deepcopy(packet)
        self.failed = False
        return packet

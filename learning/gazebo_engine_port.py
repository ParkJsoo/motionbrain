"""공통 bounded 실행기에 엔진 적용 시각과 사후 OFF 확인을 연결한다."""
import copy

from learning.gazebo_action_port import GazeboActionPort
from learning.gazebo_deadline import MS, checked_engine_row


class GazeboEnginePort(GazeboActionPort):
    def __init__(self, world, *, radians_per_pwm_second):
        super().__init__(world, radians_per_pwm_second=radians_per_pwm_second)
        state = world.engine_snapshot()
        if {int(k): v for k, v in state['coefficients'].items()} != self.coefficients:
            raise ValueError('engine_coefficient_mismatch')
        self.boot = state['epoch']
        self.host_clock_id = 'gazebo-simulation:' + self.boot
        self.messages = {}
        self.cancel_sent = set()
        self.tick()

    def _snapshot(self):
        state = self.world.engine_snapshot()
        if state['epoch'] != self.boot:
            raise ValueError('engine_epoch_changed')
        if state['owner'] not in (None, self.world.owner):
            raise ValueError('engine_owner_mismatch')
        self.records = {cid: checked_engine_row(row, row['payload']['request'])
                        for cid, row in state['rows'].items()}
        self.entries = state['entries']
        self.active = (state['rows'][state['active']]['payload']['request']
                       if state['active'] is not None else None)
        return state

    def tick(self):
        self._snapshot()

    def sleep(self, seconds):
        if seconds > 1e-9:
            self.world.step(seconds)

    def preflight(self, request):
        self._check(request)
        state = self._snapshot()
        if state['failed'] or self.active is not None or not state['ready']:
            raise ValueError('engine_output_not_verified_off')
        return self.outputs()

    def submit(self, request):
        request = self._check(request)
        cid = request['commandId']
        if cid in self.messages:
            if self.messages[cid]['request'] != request:
                raise ValueError('engine_payload_conflict')
            return dict(accepted=True, code='duplicate', record=self.lookup(request))
        now = round(self.monotonic()*1e9)
        payload = dict(epoch=self.boot, owner=self.world.owner, request=request,
                       issuedAtNs=now, validUntilNs=now+50*MS)
        self.messages[cid] = copy.deepcopy(payload)  # Failed/uncertain sends are never replaced.
        self.submit_count += 1
        response = self.world.engine_exchange('start', payload)
        self._snapshot()
        return dict(accepted=True, code=response['code'], record=copy.deepcopy(self.records[cid]))

    def lookup(self, request):
        request = self._check(request)
        state = self._snapshot()
        row = state['rows'][request['commandId']]
        record = checked_engine_row(row, request)
        if record['state'] == 'running' and row['phase'] == 'stopping':
            record = self._await_applied_off(request, state)
        if self.hide_terminal and record['state'] != 'running':
            raise TimeoutError('injected_simulation_terminal_loss')
        return record

    def _await_applied_off(self, request, state):
        """이미 쓴 OFF의 남은 확인창만 읽는다. 출력 요청·취소를 새로 보내지 않는다."""
        cid = request['commandId']
        first = state['rows'][cid]
        off = first['offAppliedAtNs']
        identity = (first['record']['ordinal'], first['record']['startedAtMs'])
        previous = None
        for _ in range(50):
            row = state['rows'][cid]
            record = checked_engine_row(row, request)
            at = state['atNs']
            if (type(off) is not int or off % MS or off < identity[1]*MS
                    or type(at) is not int or at % MS or at != round(self.monotonic()*1e9)
                    or at <= off or at > off+50*MS
                    or (previous is not None and at != previous+MS)
                    or state['owner'] != self.world.owner
                    or row['offAppliedAtNs'] != off
                    or (record['ordinal'], record['startedAtMs']) != identity):
                raise ValueError('engine_off_confirmation_clock_or_identity_invalid')
            if record['state'] != 'running':
                if record['state'] != 'outcome_unknown' and row['offVerifiedAtNs'] > at:
                    raise ValueError('engine_off_verification_time_invalid')
                return record  # Preserve timed_out / unknown; never relabel the result.
            last = state['entries'][-1] if state['entries'] else {}
            if (state['failed'] or state['active'] != cid
                    or row['phase'] != 'stopping'
                    or any(last.get(k) != v for k, v in dict(actionOrdinal=identity[0],
                           motor=request['motor'], pwm=0, reason='forced_off', atMs=off//MS).items())
                    or not row['offChecks'] or row['offChecks'][-1]['stepEndNs'] != at):
                raise ValueError('engine_applied_off_evidence_missing')
            if at == off+50*MS:
                raise TimeoutError('engine_off_confirmation_window_expired')
            previous = at
            self.world.step(.001, notify=False)
            state = self._snapshot()
        raise TimeoutError('engine_off_confirmation_window_expired')

    def cancel(self, request):
        request = self._check(request)
        cid = request['commandId']
        self._snapshot()
        record = self.records.get(cid)
        applied = False
        if cid not in self.cancel_sent and (record is None or record['state'] == 'running'):
            self.cancel_sent.add(cid)
            self.cancel_count += 1
            response = self.world.engine_exchange('cancel', dict(
                epoch=self.boot, owner=self.world.owner, request=request))
            applied = response['cancelApplied']
            self._snapshot()
        return dict(copy.deepcopy(self.records[cid]), cancelApplied=applied)

    def outputs(self):
        self._snapshot()
        return dict(bootId=self.boot, clockDomain='controller_boot_millis', evidence='driver_write',
                    dropped=0, entries=copy.deepcopy(self.entries), simulation=True,
                    outputMeaning='engine_preupdate_velocity_command_verified_by_postupdate')

    def close(self):
        self._snapshot()
        if self.active is not None and self.active['commandId'] not in self.cancel_sent:
            self.cancel(self.active)

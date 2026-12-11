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
        self._check(request)
        self._snapshot()
        record = copy.deepcopy(self.records[request['commandId']])
        checked_engine_row(self.world.engine_snapshot()['rows'][request['commandId']], request)
        if self.hide_terminal and record['state'] != 'running':
            raise TimeoutError('injected_simulation_terminal_loss')
        return record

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

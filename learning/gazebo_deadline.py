"""Gazebo SDK와 독립적인 엔진 내부 유한 출력·영수증 상태기계."""
from __future__ import annotations

import copy
import math
import re

from learning.action_execution import canonical_request, checked_record, simulated_m4_pwm
from learning.gazebo_action_port import JOINTS, standard_motor_coefficients
from learning.gazebo_transport import velocity_confirmed

MS = 1_000_000
SCHEMA = 'motionbrain.gazebo_deadline.v1'
REQUEST_TOPIC = '/motionbrain/policy/engine/request'
STATE_TOPIC = '/motionbrain/policy/engine/state'


def finite_vector(velocities):
    return (set(velocities) == set(JOINTS)
            and all(type(v) in (float, int) and math.isfinite(v) for v in velocities.values()))


def all_off(velocities):
    return finite_vector(velocities) and all(velocity_confirmed(0., v) for v in velocities.values())


class DeadlineDriver:
    """1ms 스텝·표준 URDF 계수 전용. 실패는 해당 epoch에서 복구하지 않는다."""
    def __init__(self, epoch):
        self.epoch = epoch
        self.coefficients = standard_motor_coefficients()
        self.owner = None
        self.rows = {}
        self.tombstones = set()
        self.active = None
        self.failed = False
        self.ready = False
        self.entries = []
        self.now = 0
        self.pending = None
        self.fault = None
        self.last_readback = None

    def identity(self, message):
        if message.get('epoch') != self.epoch:
            raise ValueError('engine_epoch_mismatch')
        owner = message.get('owner')
        if not isinstance(owner, str) or not re.fullmatch('[0-9a-f]{32}', owner):
            raise ValueError('engine_owner_invalid')
        if self.owner is not None and self.owner != owner:
            raise ValueError('engine_owner_mismatch')
        request = canonical_request(message['request'])
        if request['bootId'] != self.epoch:
            raise ValueError('engine_epoch_mismatch')
        return request

    def start(self, message, at, positions):
        if at != self.now:
            raise ValueError('engine_admission_time_mismatch')
        if set(message) != {'epoch', 'owner', 'request', 'issuedAtNs', 'validUntilNs'}:
            raise ValueError('engine_command_fields_invalid')
        request = self.identity(message)
        cid = request['commandId']
        if cid in self.rows:
            if self.rows[cid]['payload'] != message:
                raise ValueError('engine_payload_conflict')
            return 'duplicate'
        if cid in self.tombstones:
            raise ValueError('engine_cancelled_before_accept')
        if self.failed or self.active is not None or not self.ready:
            raise ValueError('engine_owner_unavailable')
        if len(self.rows) + len(self.tombstones) >= 256:
            raise ValueError('engine_registry_full')
        issued, until = message['issuedAtNs'], message['validUntilNs']
        if (type(issued) is not int or issued < 0 or issued % MS
                or type(until) is not int or not issued < until <= issued + 50*MS
                or until % MS or at % MS or issued > at):
            raise ValueError('invalid_engine_command_time')
        if at >= until:
            self.tombstones.add(cid)
            raise ValueError('engine_expired_before_accept')
        pwm = request['pwm']
        start_angle = None
        if request['kind'] == 'shoulder':
            position = positions.get(4)
            if position is None or not math.isfinite(position):
                raise ValueError('engine_shoulder_position_missing')
            start_angle = 180 + math.degrees(position)
            if start_angle == request['targetDegrees']:
                raise ValueError('engine_shoulder_already_at_target')
            pwm = (1 if request['targetDegrees'] > start_angle else -1) * simulated_m4_pwm(request)
        self.owner = message['owner']
        ordinal = len(self.rows)+1
        record = {k: v for k, v in request.items() if k != 'pwm'}
        record.update(requestedPwm=request['pwm'], ordinal=ordinal, startedAtMs=at//MS,
                      endedAtMs=0, elapsedMs=0, overrunMs=0, outputOff=False,
                      targetReached=False, state='running', reason='none')
        self.rows[cid] = dict(payload=copy.deepcopy(message), record=record, phase='starting',
                             pwm=pwm, velocity=pwm*self.coefficients[request['motor']],
                             startAngleDegrees=start_angle, deadlineNs=at+request['durationMs']*MS,
                             admissionOffReadback=copy.deepcopy(self.last_readback),
                             admissionPositions=dict(positions),
                             startAppliedAtNs=at, startVerifiedAtNs=None,
                             offAppliedAtNs=None, offVerifiedAtNs=None, checks=[], offChecks=[])
        self.active = cid
        self.ready = False
        self._entry(cid, pwm, at, 'driver_write')
        return 'accepted'

    def _entry(self, cid, pwm, at, reason):
        row = self.rows[cid]
        self.entries.append(dict(sequence=len(self.entries)+1, atMs=at//MS,
                                 actionOrdinal=row['record']['ordinal'], motor=row['record']['motor'],
                                 pwm=pwm, reason=reason))

    def _off(self, cid, at, state, reason, *, reached=False):
        row = self.rows[cid]
        if row['offAppliedAtNs'] is not None:
            return
        row.update(offAppliedAtNs=at, phase='stopping', terminalState=state,
                   terminalReason=reason, targetReached=reached)
        self._entry(cid, 0, at, 'forced_off')

    def cancel(self, message, at):
        if at != self.now:
            raise ValueError('engine_cancel_time_mismatch')
        if set(message) != {'epoch', 'owner', 'request'}:
            raise ValueError('engine_cancel_fields_invalid')
        request = self.identity(message)
        cid = request['commandId']
        if cid not in self.rows:
            if len(self.rows)+len(self.tombstones) >= 256:
                raise ValueError('engine_registry_full')
            self.owner = message['owner']
            self.tombstones.add(cid)
            return False
        row = self.rows[cid]
        if row['payload']['request'] != request:
            raise ValueError('engine_payload_conflict')
        if row['offAppliedAtNs'] is not None or self.active != cid:
            return False
        if at >= row['deadlineNs']:
            self.expire(at)  # Deadline wins an exactly simultaneous cancellation.
            return False
        self._off(cid, at, 'cancelled', 'cancelled')
        return True

    def expire(self, at):
        if self.active is None:
            return
        row = self.rows[self.active]
        if row['phase'] == 'unknown':
            return
        if row['offAppliedAtNs'] is None and at >= row['deadlineNs']:
            exact = at == row['deadlineNs'] and row['record']['kind'] == 'pulse'
            self._off(self.active, at, 'completed' if exact else 'timed_out',
                      'duration_elapsed' if exact else 'deadline_exceeded')

    def pre_update(self, start, end, positions):
        if self.pending is not None or start != self.now or end-start != MS or start % MS:
            self._fault('engine_clock_invalid', start, end)
        self.pending = (start, end)
        self.now = start
        self.expire(start)
        return self.outputs(positions)

    def _fault(self, code, start, end):
        if self.fault is None:
            self.fault = dict(code=code, startNs=start, endNs=end, expectedNs=self.now)
        self.failed, self.ready = True, False
        if self.active is not None:
            row = self.rows[self.active]
            if row['phase'] != 'unknown':
                row['record'].update(state='outcome_unknown', reason=code)
                row['phase'] = 'unknown'

    def outputs(self, positions):
        outputs = {motor: 0. for motor in JOINTS}
        if self.active is not None:
            row = self.rows[self.active]
            request = row['payload']['request']
            if not self.failed and row['offAppliedAtNs'] is None and request['kind'] == 'shoulder':
                angle = 180 + math.degrees(positions[4])
                reached = angle >= request['targetDegrees'] if row['velocity'] > 0 else angle <= request['targetDegrees']
                if reached:
                    self._off(self.active, self.now, 'completed', 'target_reached', reached=True)
            if row['offAppliedAtNs'] is None and not self.failed:
                outputs[request['motor']] = row['velocity']
        return outputs

    def post_update(self, start, end, velocities):
        if self.pending != (start, end):
            self._fault('engine_post_step_mismatch', start, end)
        self.pending = None
        self.now = end
        self.last_readback = dict(stepStartNs=start, stepEndNs=end,
                                  allVelocities={m: (v if v is None or math.isfinite(v) else repr(v))
                                                 for m, v in velocities.items()},
                                  allOff=all_off(velocities))
        self.ready = all_off(velocities) and self.active is None and not self.failed
        if self.active is None:
            return
        cid = self.active
        row = self.rows[cid]
        if row['phase'] == 'unknown':
            return  # The failure receipt is immutable; zero continues in PreUpdate.
        motor = row['record']['motor']
        measured = velocities.get(motor)
        stopping = row['offAppliedAtNs'] is not None
        applied = row['offAppliedAtNs'] if stopping else row['startAppliedAtNs']
        requested = 0. if stopping else row['velocity']
        complete = finite_vector(velocities)
        valid = measured is not None and velocity_confirmed(requested, measured)
        valid = valid and (all_off(velocities) if stopping else complete)
        if stopping:
            row['offChecks'].append(copy.deepcopy(self.last_readback))
        if valid and (stopping or row['startVerifiedAtNs'] is None):
            row['checks'].append(dict(appliedAtNs=applied, verifiedAtNs=end, stepStartNs=start,
                                     stepEndNs=end, requestedVelocity=requested, measuredVelocity=measured,
                                     requestedVelocities={m: (requested if m == motor else 0.) for m in JOINTS},
                                     allVelocities=dict(velocities)))
            if not stopping:
                row.update(startVerifiedAtNs=end, phase='running')
            else:
                row['offVerifiedAtNs'] = end
                state = row['terminalState']
                if self.failed or row['startVerifiedAtNs'] is None:
                    state = 'outcome_unknown'
                    self.failed = True
                record = row['record']
                elapsed = applied//MS-record['startedAtMs']
                record.update(endedAtMs=applied//MS, elapsedMs=elapsed,
                              overrunMs=max(0, elapsed-record['durationMs']), outputOff=True,
                              state=state, reason=row['terminalReason'], targetReached=row['targetReached'])
                row['phase'] = 'terminal' if state != 'outcome_unknown' else 'unknown'
                self.active = None if state != 'outcome_unknown' else cid
                self.ready = not self.failed
        elif not complete or (not valid and (not stopping or end-applied >= 50*MS)):
            self._fault('engine_readback_unverified', end, end)
            self.fault['readback'] = dict(stepStartNs=start, stepEndNs=end,
                                          requestedVelocity=requested,
                                          requestedVelocities={m: (requested if m == motor else 0.)
                                                               for m in JOINTS},
                                          allVelocities={m: (v if v is None or math.isfinite(v) else repr(v))
                                                         for m, v in velocities.items()})

    def snapshot(self):
        return copy.deepcopy(dict(schema=SCHEMA, epoch=self.epoch, atNs=self.now,
                                  owner=self.owner, coefficients=self.coefficients,
                                  ready=self.ready, failed=self.failed, active=self.active,
                                  fault=self.fault,
                                  lastReadback=self.last_readback,
                                  rows=self.rows, entries=self.entries))


def checked_engine_row(row, request):
    if row['payload']['request'] != canonical_request(request):
        raise ValueError('engine_receipt_request_mismatch')
    record = checked_record(row['record'], request)
    start = row['startAppliedAtNs']
    if (type(start) is not int or start % MS or record['startedAtMs'] != start//MS
            or row['deadlineNs'] != start + request['durationMs']*MS):
        raise ValueError('engine_admission_unverified')
    if record['state'] not in ('running', 'outcome_unknown'):
        applied, verified = row['offAppliedAtNs'], row['offVerifiedAtNs']
        checks = row['checks']
        first_vector = {int(k): v for k, v in checks[0]['allVelocities'].items()} if checks else {}
        if (type(applied) is not int or type(verified) is not int or not applied < verified <= applied+50*MS
                or record['endedAtMs'] != applied//MS or row['startVerifiedAtNs'] is None
                or not checks or checks[-1]['requestedVelocity'] != 0
                or checks[-1]['appliedAtNs'] != applied or checks[-1]['verifiedAtNs'] != verified
                or checks[-1]['stepStartNs'] != verified-MS or checks[-1]['stepEndNs'] != verified
                or row['startVerifiedAtNs'] != start+MS
                or checks[0]['appliedAtNs'] != start or checks[0]['stepStartNs'] != start
                or checks[0]['verifiedAtNs'] != start+MS or checks[0]['stepEndNs'] != start+MS
                or not finite_vector(first_vector)
                or first_vector[request['motor']] != checks[0]['measuredVelocity']
                or checks[0]['requestedVelocity'] != row['velocity']
                or not velocity_confirmed(row['velocity'], checks[0]['measuredVelocity'])
                or not all_off({int(k): v for k, v in checks[-1]['allVelocities'].items()})):
            raise ValueError('engine_off_receipt_unverified')
    return record

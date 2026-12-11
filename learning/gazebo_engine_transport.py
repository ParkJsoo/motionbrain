"""옵트인 엔진 유한 출력의 단발 요청과 실제 적용/확인 영수증 수신."""
import copy
import json
import time
import uuid

from learning.gazebo_action_port import JOINTS
from learning.gazebo_deadline import MS, REQUEST_TOPIC, SCHEMA, STATE_TOPIC
from learning.gazebo_transport import GazeboWorld


class GazeboEngineWorld(GazeboWorld):
    engine_deadline = True

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        from gz.msgs10.stringmsg_pb2 import StringMsg
        self.owner = uuid.uuid4().hex
        self.engine = None
        self.engine_epoch = None
        self.engine_failure = None
        self.engine_checks = set()
        self.command_publisher = self.node.advertise(REQUEST_TOPIC, StringMsg)
        self.node.subscribe(StringMsg, STATE_TOPIC, self._engine_state)

    def _engine_state(self, message):
        try:
            snapshot = json.loads(message.data)
            if snapshot['schema'] != SCHEMA or type(snapshot['atNs']) is not int:
                return
            with self.condition:
                if self.engine_epoch is not None and snapshot['epoch'] != self.engine_epoch:
                    self.engine_failure = 'engine_epoch_changed'
                if (self.engine is None or snapshot['epoch'] != self.engine['epoch']
                        or snapshot['atNs'] >= self.engine['atNs']):
                    self.engine = snapshot
                    for cid, row in snapshot['rows'].items():
                        for check in row['checks']:
                            key = (snapshot['epoch'], cid, check['appliedAtNs'], check['requestedVelocity'])
                            if key not in self.engine_checks:
                                self.engine_checks.add(key)
                                self.motor_checks.append(dict(
                                    check, commandId=cid, joint=JOINTS[row['record']['motor']],
                                    publishedAt=check['appliedAtNs']/1e9,
                                    observedAt=check['verifiedAtNs']/1e9))
                self.condition.notify_all()
        except (ValueError, KeyError, TypeError):
            return

    def engine_snapshot(self):
        deadline = time.monotonic()+self.timeout
        with self.condition:
            while self.engine is None or self.engine['atNs'] != round(self.time*1e9):
                if self.engine_failure:
                    raise ValueError(self.engine_failure)
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('engine_current_receipt_missing')
                self.condition.wait(remaining)
            if self.engine_failure:
                raise ValueError(self.engine_failure)
            if self.engine.get('fatal'):
                raise ValueError('engine_system_failed:' + self.engine['fatal'])
            if self.engine_epoch is None:
                self.engine_epoch = self.engine['epoch']
            return copy.deepcopy(self.engine)

    def engine_exchange(self, op, payload):
        """Publish once. Extra steps wait for readback; they never resend a command."""
        from gz.msgs10.stringmsg_pb2 import StringMsg
        deadline = time.monotonic()+self.timeout
        while not self.command_publisher.has_connections():
            if time.monotonic() >= deadline:
                raise TimeoutError('engine_request_subscriber_missing')
            time.sleep(.01)
        token = uuid.uuid4().hex
        envelope = dict(token=token, op=op, payload=payload)
        self.command_publisher.publish(StringMsg(data=json.dumps(envelope, allow_nan=False)))
        for _ in range(60):
            self.step(.001, notify=False)
            state = self.engine_snapshot()
            response = state['responses'].get(token)
            if response is None:
                continue
            if not response['ok']:
                raise ValueError(response['error'])
            row = state['rows'].get(payload['request']['commandId'])
            if row is None:  # Cancellation before an unseen admission: tombstone only.
                return response
            if (row['record']['state'] != 'running'
                    or (op == 'start' and row['startVerifiedAtNs'] is not None)):
                return response
        raise TimeoutError('engine_request_readback_missing')

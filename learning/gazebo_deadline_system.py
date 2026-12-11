"""PythonSystemLoader용 단일 JointVelocityCmd 작성자. 기본 world에는 설치하지 않는다."""
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid
import xml.etree.ElementTree as ET

from gz.sim8 import Joint, Model
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg

from learning.gazebo_action_port import JOINTS
from learning.gazebo_deadline import DeadlineDriver, REQUEST_TOPIC, STATE_TOPIC
from learning.gazebo_initial_pose_system import InitialPoseGate, OPPOSING_JOINT


class DeadlineSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        model = Model(entity)
        self.joints = {motor: Joint(model.joint_by_name(ecm, name)) for motor, name in JOINTS.items()}
        for joint in self.joints.values():
            if not joint.valid(ecm):
                raise ValueError('engine_joint_missing')
            joint.enable_position_check(ecm)
            joint.enable_velocity_check(ecm)
        self.lock = threading.Lock()
        self.queue = []
        self.responses = {}
        self.driver = DeadlineDriver(uuid.uuid4().hex)
        self.pending = None
        self.fatal = None
        self.last_publish = 0.
        self.initial_pose = None
        config = ET.fromstring(sdf.to_string(''))
        initial_json = config.findtext('initial_pose_json')
        if initial_json is not None:
            self.initial_pose = InitialPoseGate(json.loads(initial_json))
            self.opposing_joint = Joint(model.joint_by_name(ecm, OPPOSING_JOINT))
            if not self.opposing_joint.valid(ecm):
                raise ValueError('layout_opposing_joint_missing')
            self.opposing_joint.enable_position_check(ecm)
            try:
                self.initial_pose.apply(self.joints, ecm, self.opposing_joint)
            except ValueError as exc:
                self.fatal = str(exc)
                self.driver._fault('layout_initialization_failed', 0, 0)
        self.trace_path = Path(os.environ['MOTIONBRAIN_GAZEBO_SERVER_LOGS'])/'engine-steps.jsonl'
        self.trace = self.trace_path.open('x', buffering=1)
        self.node = Node()
        self.publisher = self.node.advertise(STATE_TOPIC, StringMsg)
        self.node.subscribe(StringMsg, REQUEST_TOPIC, self.receive)

    def receive(self, message):
        try:
            envelope = json.loads(message.data)
            if (not isinstance(envelope, dict) or set(envelope) != {'token', 'op', 'payload'}
                    or not isinstance(envelope['token'], str) or len(envelope['token']) != 32
                    or envelope['op'] not in ('start', 'cancel') or not isinstance(envelope['payload'], dict)):
                return
            with self.lock:
                if len(self.queue) < 64:
                    self.queue.append(envelope)
        except (ValueError, TypeError):
            return

    def reset(self, info, ecm):
        with self.lock:
            self.queue.clear()
        self.driver = DeadlineDriver(uuid.uuid4().hex)
        self.responses.clear()
        self.pending = None
        self.fatal = None
        if self.initial_pose is not None:
            self.initial_pose.invalidate_reset()
            self.fatal = self.initial_pose.error
            self.driver._fault('layout_initialization_failed', 0, 0)
        for joint in self.joints.values():
            joint.set_velocity(ecm, [0.])

    def pre_update(self, info, ecm):
        if info.paused:
            return
        end = round(info.sim_time.total_seconds()*1_000_000_000)
        start = end-round(info.dt.total_seconds()*1_000_000_000)
        outputs = {motor: 0. for motor in JOINTS}
        try:
            positions = {motor: (joint.position(ecm) or [None])[0] for motor, joint in self.joints.items()}
            # Clock validation and expiry precede admission/cancellation at this boundary.
            self.driver.pre_update(start, end, positions)
            with self.lock:
                queue, self.queue = self.queue, []
            for envelope in queue:
                token = envelope['token']
                if token in self.responses:
                    continue
                if len(self.responses) >= 512:
                    raise ValueError('engine_response_registry_full')
                try:
                    if envelope['op'] == 'start':
                        if self.initial_pose is not None and self.initial_pose.state != 'verified':
                            raise ValueError('layout_initial_pose_not_verified')
                        code = self.driver.start(envelope['payload'], start, positions)
                        result = dict(ok=True, code=code)
                    else:
                        applied = self.driver.cancel(envelope['payload'], start)
                        result = dict(ok=True, cancelApplied=applied)
                except (ValueError, TypeError, KeyError) as exc:
                    result = dict(ok=False, error=str(exc))
                self.responses[token] = result
            outputs = self.driver.outputs(positions)
        except Exception as exc:
            self.fatal = type(exc).__name__ + ':' + str(exc)
            self.driver._fault('engine_system_failed', start, end)
        for motor, joint in self.joints.items():
            joint.set_velocity(ecm, [outputs[motor]])
        self.pending = (start, end, outputs.copy())

    def post_update(self, info, ecm):
        if not info.paused and self.pending is not None:
            start, end, outputs = self.pending
            velocities = {motor: (joint.velocity(ecm) or [None])[0] for motor, joint in self.joints.items()}
            active = self.driver.active
            trace = dict(epoch=self.driver.epoch, commandId=active, stepStartNs=start, stepEndNs=end,
                         requestedVelocities=outputs,
                         measuredVelocities={m: v if v is None or math.isfinite(v) else repr(v)
                                             for m, v in velocities.items()},
                         positions={m: (j.position(ecm) or [None])[0] for m, j in self.joints.items()})
            try:
                self.trace.write(json.dumps(trace, allow_nan=False)+'\n')
            except (OSError, ValueError):
                self.driver._fault('engine_step_journal_failed', end, end)
            initial_pose = getattr(self, 'initial_pose', None)
            opposing = ((self.opposing_joint.position(ecm) or [None])[0]
                        if initial_pose is not None else None)
            if initial_pose is not None and not initial_pose.observe(trace['positions'], end, opposing):
                self.fatal = initial_pose.error or 'layout_initial_pose_not_verified'
                self.driver._fault('layout_initialization_failed', start, end)
            self.driver.post_update(start, end, velocities)
            self.pending = None
        elif time.monotonic()-self.last_publish < .05:
            return
        snapshot = self.driver.snapshot()
        snapshot.update(responses=self.responses, fatal=self.fatal, stepJournal=str(self.trace_path))
        if getattr(self, 'initial_pose', None) is not None:
            snapshot['initialPose'] = self.initial_pose.snapshot()
        self.publisher.publish(StringMsg(data=json.dumps(snapshot, allow_nan=False)))
        self.last_publish = time.monotonic()


def get_system():
    return DeadlineSystem()

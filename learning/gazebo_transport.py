"""격리된 Gazebo Harmonic 서버의 시각·카메라·관절 transport 연결."""
from __future__ import annotations

import math
import os
import subprocess
import threading
import time

from PIL import Image as PILImage

from learning.gazebo_action_port import JOINTS


def velocity_confirmed(requested, measured):
    """가상 비영 속도의 수치 추종 오차와 OFF 판정 한도를 구분한다."""
    tolerance = 1e-5 if requested == 0 else min(1e-4, abs(requested) * .01)
    return (math.isfinite(requested) and math.isfinite(measured)
            and abs(measured - requested) <= tolerance)


class GazeboWorld:
    def __init__(self, *, world_name='motionbrain_policy', timeout=10.):
        if not os.environ.get('GZ_PARTITION', '').startswith('motionbrain_policy_'):
            raise ValueError('dedicated_gazebo_partition_required')
        from gz.transport13 import Node
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.model_pb2 import Model
        self.node = Node()
        self.name = world_name
        self.timeout = timeout
        self.condition = threading.Condition()
        self.time = 0.
        self.clock_seen = False
        self.joints = {}
        self.joint_time = -1.
        self.frames = {}
        self.on_step = None
        self.events = []
        self.motor_checks = []
        self.publishers = {joint: self.node.advertise('/motionbrain/policy/' + joint + '/cmd_vel', Double)
                           for joint in JOINTS.values()}
        self.node.subscribe(Clock, '/world/' + self.name + '/clock', self._clock)
        self.node.subscribe(Model, '/motionbrain/policy/joint_states', self._joints)
        for name in ('external', 'gripper'):
            self.node.subscribe(Image, '/motionbrain/policy/' + name,
                                lambda message, name=name: self._image(name, message))

    def _clock(self, message):
        stamp = message.sim.sec + message.sim.nsec * 1e-9
        with self.condition:
            self.clock_seen = True
            if stamp >= self.time:
                self.time = stamp
            self.condition.notify_all()

    def _joints(self, message):
        with self.condition:
            self.joints = {joint.name: (joint.axis1.position, joint.axis1.velocity)
                           for joint in message.joint}
            self.joint_time = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
            self.condition.notify_all()

    def _image(self, name, message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        # RGB_INT8 is the explicit SDF camera contract, including row stride.
        from gz.msgs10.image_pb2 import RGB_INT8
        if message.pixel_format_type != RGB_INT8 or message.step < message.width * 3:
            return
        try:
            image = PILImage.frombytes('RGB', (message.width, message.height), message.data,
                                       'raw', 'RGB', message.step)
        except ValueError:
            return
        with self.condition:
            if stamp > self.frames.get(name, {}).get('sourceAt', -1):
                self.frames[name] = dict(id=f'{name}:{message.header.stamp.sec}:{message.header.stamp.nsec}',
                                         sourceAt=stamp, availableAt=max(stamp, self.time), image=image)
            self.condition.notify_all()

    def monotonic(self):
        with self.condition:
            return self.time

    def positions(self):
        deadline = time.monotonic() + self.timeout
        with self.condition:
            target = self.time
            while self.joint_time + 1e-8 < target:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('gazebo_current_joint_state_missing')
                self.condition.wait(remaining)
            if not set(JOINTS.values()) <= self.joints.keys():
                raise ValueError('gazebo_joint_state_incomplete')
            return {name: value[0] for name, value in self.joints.items()}

    def step(self, seconds, *, notify=True):
        if not math.isfinite(seconds) or not 0 < seconds <= 1:
            raise ValueError('invalid_gazebo_step')
        deadline = time.monotonic() + self.timeout
        with self.condition:
            while not self.clock_seen:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('gazebo_initial_clock_missing')
                self.condition.wait(remaining)
        steps = max(1, math.ceil(seconds * 1000 - 1e-9))
        target = self.monotonic() + steps * .001
        # In the packaged Python binding a synchronous request holds up Python
        # subscription callbacks. Use the installed CLI for this one service.
        response = subprocess.run(
            ['gz', 'service', '-s', '/world/' + self.name + '/control',
             '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
             '--timeout', str(round(self.timeout * 1000)),
             '--req', f'pause: true multi_step: {steps}'],
            capture_output=True, text=True, timeout=self.timeout + 2, check=True)
        accepted = response.stdout.strip() == 'data: true'
        deadline = time.monotonic() + self.timeout
        with self.condition:
            while self.time + 1e-8 < target:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    self.events.append(dict(target=target, actual=self.time, accepted=accepted,
                                            response=response.stdout.strip(), error=response.stderr.strip()))
                    raise TimeoutError('gazebo_step_clock_missing')
                self.condition.wait(remaining)
        if not accepted:
            self.events.append(dict(target=target, actual=self.monotonic(), accepted=False,
                                    response=response.stdout.strip(), error=response.stderr.strip(),
                                    completion='verified_by_simulation_clock'))
        if notify and self.on_step is not None:
            self.on_step()

    def velocity(self, joint, value):
        from gz.msgs10.double_pb2 import Double
        publisher = self.publishers[joint]
        deadline = time.monotonic() + self.timeout
        while not publisher.has_connections():
            if time.monotonic() >= deadline:
                raise TimeoutError('gazebo_motor_subscriber_missing')
            time.sleep(.01)
        publisher.publish(Double(data=value))
        # One publication. Require a fresh engine joint-state measurement before
        # recording the virtual driver write, including every zero output.
        started = self.monotonic()
        while self.monotonic() - started < .05:
            self.step(.001, notify=False)
            target = self.monotonic()
            deadline = time.monotonic() + self.timeout
            with self.condition:
                while self.joint_time + 1e-8 < target:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError('gazebo_joint_state_missing_after_write')
                    self.condition.wait(remaining)
                measured = self.joints.get(joint, (None, None))[1]
                if measured is not None and velocity_confirmed(value, measured):
                    self.motor_checks.append(dict(joint=joint, requestedVelocity=value,
                                                  measuredVelocity=measured,
                                                  publishedAt=started, observedAt=self.joint_time))
                    return
        raise TimeoutError('gazebo_velocity_application_unverified')

    def pair(self, *, after):
        bounds = after if isinstance(after, dict) else {name: after for name in ('external', 'gripper')}
        deadline = time.monotonic() + self.timeout
        with self.condition:
            while (set(self.frames) != {'external', 'gripper'}
                   or any(frame['sourceAt'] <= bounds[name] for name, frame in self.frames.items())):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('gazebo_camera_pair_missing')
                self.condition.wait(remaining)
            return tuple(self.frames[name].copy() for name in ('external', 'gripper'))

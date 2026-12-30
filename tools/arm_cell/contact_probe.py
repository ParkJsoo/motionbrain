"""Run only inside the isolated Gazebo container started by gazebo_sorting.py."""
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import time
from uuid import uuid4

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from cycle import ARMS, JOINTS
from sim import OUT, ms, service
from learning.gazebo_contact import OBJECT


def stamp(message):
    t = message.header.stamp
    return t.sec*1000000000 + t.nsec


def command(plan, elapsed):
    prev = plan["initial"]["arm_a"]
    for name, end, ramp, dwell in plan["stages"]:
        if elapsed < ramp+dwell:
            return name, [x+(y-x)*min(1., elapsed/ramp) for x, y in zip(prev, end)]
        elapsed -= ramp+dwell
        prev = end
    return None, None


def run(plan, node):
    poses, contacts = [], []
    transport = Node()

    def pose(msg):
        for p in msg.pose:
            if p.name == OBJECT:
                a, q = p.position, p.orientation
                poses.append(dict(ns=stamp(p), position=[a.x, a.y, a.z], rotation=[q.x, q.y, q.z, q.w]))

    def touch(msg):
        contacts.append(dict(ns=stamp(msg), pairs=[(c.collision1.name, c.collision2.name) for c in msg.contact]))

    if not (transport.subscribe(Pose_V, plan["poseTopic"], pose)
            and transport.subscribe(Contacts, "/motionbrain/contact/object", touch)):
        raise RuntimeError("gazebo_subscription_failed")
    clock = None
    joints = {}
    frames = []
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]

    def tick(msg):
        nonlocal clock
        at = ms(msg.clock)
        if clock is not None and at < clock:
            raise ValueError("clock_reversed")
        clock = at

    def receive(name, msg):
        if len(set(msg.name)) != len(msg.name):
            raise ValueError("duplicate_joint")
        sample = dict(zip(msg.name, msg.position, strict=True))
        values = [sample[j] for j in JOINTS]
        at = ms(msg.header.stamp)
        if not all(map(math.isfinite, values)) or name in joints and at < joints[name]["at"]:
            raise ValueError("invalid_observation")
        joints[name] = dict(at=at, q=values, opposing=sample["gripper_opposing_joint"])

    node.create_subscription(Clock, "/clock", tick, qos_profile_sensor_data)
    for arm in ARMS:
        path = "/factory/"+arm+"/joint_states"
        node.create_subscription(JointState, path, lambda msg, a=arm: receive(a, msg), qos_profile_sensor_data)
        bridge.append(path+"@sensor_msgs/msg/JointState[gz.msgs.Model")
    pubs = []
    for joint in JOINTS:
        path = "/factory/arm_a/"+joint
        pubs.append(node.create_publisher(Float64, path, 1))
        bridge.append(path+"@std_msgs/msg/Float64]gz.msgs.Double")

    try:
        with ExitStack() as stack:
            gz = stack.enter_context(service("gazebo", ["gz", "sim", "-r", "-s", "/output/world.sdf"]))
            ros = stack.enter_context(service("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", *bridge]))
            start = time.monotonic()
            while time.monotonic()-start < 40:
                rclpy.spin_once(node, timeout_sec=.02)
                if gz.poll() is not None or ros.poll() is not None:
                    raise RuntimeError("server_exit")
                if clock is None or (frames and clock-frames[-1]["at"] < 20):
                    continue
                ready = (len(joints) == 2 and all(p.get_subscription_count() == 1 for p in pubs)
                         and node.count_publishers("/clock") == 1 and all(
                             node.count_publishers("/factory/"+a+"/joint_states") == 1 for a in ARMS))
                if not frames and (not ready or not poses or not contacts or clock < 1000):
                    continue
                if (not ready or (frames and clock-frames[-1]["at"] > 120)
                        or any(not -20 <= clock-s["at"] <= 120 for s in joints.values())):
                    raise ValueError("stale_stream")
                elapsed = clock-frames[0]["at"] if frames else 0
                if not frames:
                    mismatch = max(abs(x-y) for a in ARMS
                                   for x, y in zip(joints[a]["q"], plan["initial"][a]))
                    part = poses[-1]
                    expected = [*plan["case"]["offset"], plan["baseline"]+plan["size"][2]/2]
                    if (mismatch > .012 or math.dist(part["position"], expected) > .001
                            or not -20 <= clock-part["ns"]/1e6 <= 120
                            or not -20 <= clock-contacts[-1]["ns"]/1e6 <= 120
                            or not contacts[-1]["pairs"] or any("supply::supply::supply" not in pair
                                                                for pair in contacts[-1]["pairs"])):
                        raise ValueError("invalid_initial_state")
                if (any(not abs(s["opposing"]+s["q"][-1]) <= .012 for s in joints.values())
                        or any(abs(x-y) > .012 for x, y in zip(joints["arm_b"]["q"], plan["initial"]["arm_b"]))):
                    raise ValueError("coupling_or_peer_motion")
                stage, target = command(plan, elapsed)
                if not stage:
                    return
                frames.append(dict(at=clock, stage=stage, target=target, joints=joints.copy()))
                for pub, value in zip(pubs, target):
                    pub.publish(Float64(data=value))
            raise TimeoutError(f"stream_timeout {clock} {len(poses)} {len(contacts)}")
    finally:
        for name, rows in (("poses", poses), ("contacts", contacts), ("frames", frames)):
            (OUT / (name+".json")).write_text(json.dumps(rows, allow_nan=False))


if __name__ == "__main__":
    devices = Path("/sys/class/net").iterdir()
    if {p.name for p in devices if p.is_dir() and int((p/"flags").read_text(), 16) & 1} != {"lo"}:
        raise RuntimeError("isolated_simulation_only")
    os.environ.update(GZ_PARTITION="sort_"+uuid4().hex, ROS_DOMAIN_ID=str(1+uuid4().int % 100))
    rclpy.init()
    node = rclpy.create_node("sorting_contact_check")
    try:
        run(json.loads((OUT/"plan.json").read_text()), node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

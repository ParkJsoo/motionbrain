"""Run two fixed MotionBrain models in one isolated, headless Gazebo world."""
from contextlib import contextmanager, ExitStack
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from learning.robot_visualization import generate_models
from cycle import ARMS, JOINTS, REST, Cycle, check_outcome

OUT = Path("/output")
URDF = Path("/work/arm.urdf")


def world():
    generate_models(URDF, OUT)
    tree = ET.parse(OUT / "world.sdf")
    scene = tree.find("world")
    scene.set("name", "factory")
    scene.find("gravity").text = "0 0 0"
    physics = ET.SubElement(scene, "physics", name="factory_step", type="ignored")
    ET.SubElement(physics, "max_step_size").text = "0.002"
    ET.SubElement(physics, "real_time_factor").text = "1"
    model = scene.find("model[@name='MotionBrain_uncalibrated']")
    scene.remove(model)
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    for name, y in zip(ARMS, (-.4, .4)):
        arm = deepcopy(model)
        arm.set("name", name)
        ET.SubElement(arm, "pose").text = f"0 {y} 0 0 0 0"
        scene.append(arm)
        root = "/factory/" + name
        targets = dict(zip(JOINTS, (0., *REST)))
        for plugin in arm.findall("plugin"):
            joint = plugin.findtext("joint_name")
            if joint is None:
                plugin.find("topic").text = root + "/joint_states"
            else:
                plugin.find("initial_position").text = str(targets.pop(joint))
                ET.SubElement(plugin, "topic").text = root + "/" + joint
        if targets:
            raise ValueError("joint_set")
        bridge += [root + "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                   root + "/" + JOINTS[0] + "@std_msgs/msg/Float64]gz.msgs.Double"]
    tree.write(OUT / "world.sdf", encoding="unicode")
    return bridge


@contextmanager
def service(name, args):
    with (OUT / (name + ".log")).open("xb") as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield proc
        finally:
            if proc.poll() is not None:
                raise RuntimeError(name + "_exited")
            os.killpg(proc.pid, signal.SIGINT)
            try:
                code = proc.wait(6)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
                raise
            if code not in (0, -signal.SIGINT):
                raise RuntimeError(f"{name}_shutdown_{code}")


def ms(stamp):
    return stamp.sec * 1000 + stamp.nanosec // 1000000


def execute(node, mode, services):
    selected = os.environ["CELL_ARM"] if mode == "assigned" else None
    cycle = Cycle(selected)
    clock = last = waiting = None
    samples, outputs = {}, {}
    frames = []
    dropped = 0

    def tick(msg):
        nonlocal clock
        at = ms(msg.clock)
        if clock is not None and at < clock:
            raise ValueError("clock_reversed")
        clock = at

    def receive(arm, msg):
        nonlocal dropped
        if len(set(msg.name)) != len(msg.name) or len(msg.name) != len(msg.position):
            raise ValueError("joint_state")
        angles = dict(zip(msg.name, msg.position))
        sample = dict(stamp=ms(msg.header.stamp), q=[round(angles[k], 6) for k in JOINTS])
        if arm in samples and sample["stamp"] < samples[arm]["stamp"]:
            raise ValueError("joint_reversed")
        if mode == "drop-a" and cycle.owner == arm == "arm_a":
            if sample["stamp"] > cycle.since:
                dropped += 1
            return
        if waiting is not None:
            cycle.check_wait_sample(waiting, arm, sample)
        samples[arm] = sample

    node.create_subscription(Clock, "/clock", tick, qos_profile_sensor_data)
    for arm in ARMS:
        prefix = "/factory/" + arm
        outputs[arm] = node.create_publisher(Float64, prefix + "/" + JOINTS[0], 1)
        node.create_subscription(JointState, prefix + "/joint_states",
                                 lambda msg, a=arm: receive(a, msg), qos_profile_sensor_data)

    def connected():
        return node.count_publishers("/clock") == 1 and all(
            p.get_subscription_count() == 1 and node.count_publishers("/factory/" + a + "/joint_states") == 1
            for a, p in outputs.items())

    start = progress = time.monotonic()
    with (OUT / "frames.jsonl").open("x") as log:
        while cycle.phase not in ("complete", "held"):
            rclpy.spin_once(node, timeout_sec=.03)
            now = time.monotonic()
            if now - progress > (2 if frames else 20) or now - start > 40:
                raise TimeoutError(f"stream_timeout {clock} {samples}")
            if any(proc.poll() is not None for proc in services):
                raise RuntimeError("service_exited")
            if clock is None or len(samples) != 2 or (last is not None and clock - last < 20):
                continue
            if not connected():
                if frames:
                    raise RuntimeError("topology_changed")
                continue
            last, progress = clock, now
            batch = samples.copy()
            before = cycle.phase
            commands = cycle.step(clock, batch)
            row = dict(at=clock, samples=batch, phase=cycle.phase, owner=cycle.owner, commands=commands)
            log.write(json.dumps(row, allow_nan=False) + "\n")
            log.flush()
            frames.append(row)
            if before != cycle.phase:
                print(clock, cycle.phase, cycle.reason or "", commands)
            if selected and commands:
                # Each transition needs a live, one-shot permit. Never reuse a previous reply.
                waiting = before
                nonce = uuid4().hex
                print("PERMIT", cycle.phase, nonce, flush=True)
                while not select.select([sys.stdin], [], [], 0)[0]:
                    if time.monotonic() - progress > .12:
                        raise TimeoutError("permit_timeout")
                    rclpy.spin_once(node, timeout_sec=.001)
                for _ in range(8):
                    rclpy.spin_once(node, timeout_sec=0.)
                if (sys.stdin.readline(64).strip() != nonce or not connected()
                        or not cycle.can_publish(before, clock, samples)
                        or time.monotonic() - progress > .12):
                    raise RuntimeError("permit_denied_or_late")
                waiting = None
            for arm, target in commands.items():
                outputs[arm].publish(Float64(data=target))
    if selected:
        if cycle.phase != "complete":
            raise ValueError(cycle.reason)
    else:
        check_outcome(mode, cycle, frames, dropped)
    return frames, cycle.reason, dropped


def main(mode):
    active = {p.name for p in Path("/sys/class/net").iterdir() if p.is_dir() and int((p / "flags").read_text(), 16) & 1}
    if mode not in ("normal", "drop-a", "assigned") or active != {"lo"}:
        raise RuntimeError("isolated_simulation_only")
    run = uuid4().hex
    os.environ.update(GZ_PARTITION="factory_" + run, ROS_DOMAIN_ID=str(1 + int(run[:4], 16) % 100))
    bridge = world()
    rclpy.init()
    node = rclpy.create_node("factory_supervisor")
    try:
        with ExitStack() as stack:
            gz = stack.enter_context(service("gazebo", ["gz", "sim", "-r", "-s", "/output/world.sdf"]))
            ros = stack.enter_context(service("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge", *bridge]))
            frames, reason, dropped = execute(node, mode, (gz, ros))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    report = dict(schema="motionbrain.cell.v1", simulation=True, run=run, mode=mode, reason=reason, dropped=dropped,
                  model=hashlib.sha256(URDF.read_bytes()).hexdigest(), frames=frames)
    if mode == "assigned":
        report.update(schema="motionbrain.operation.v1", job=os.environ["CELL_JOB"],
                      arm=os.environ["CELL_ARM"], generation=int(os.environ["CELL_GENERATION"]))
    (OUT / "report.json").write_text(json.dumps(report, allow_nan=False, separators=(",", ":")))


if __name__ == "__main__":
    main(sys.argv[1])

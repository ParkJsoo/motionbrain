"""Run only the two fixed Office tasks inside a disposable, loopback-only container."""
import asyncio
import hashlib
import json
import os
import platform
import re
from pathlib import Path
import shutil
import signal
import select
import sys
import socket
import subprocess
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rmf_building_map_msgs.msg import BuildingMap
from rmf_door_msgs.msg import DoorState, SupervisorHeartbeat
from rmf_fleet_msgs.msg import FleetState, RobotState
from rmf_task_msgs.msg import ApiRequest, ApiResponse, DispatchStates
from rmf_traffic_msgs.msg import Participants, ItinerarySet
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.convert import message_to_ordereddict
import websockets

from evidence import (DOORS, FLEET, ROBOTS, SCENARIOS, SECOND, Trial, clean_exits,
                      ready, replay, require, within_deadline)

OUT = Path("/output")
PORT = 18600
WEB = "--supervised" in sys.argv
LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def nanos(stamp):
    return stamp.sec * SECOND + stamp.nanosec


class Office:
    def __init__(self, run_id, log):
        self.run_id = run_id
        self.log = log
        self.seq = 0
        self.sim = self.tick = 0
        self.map_ok = False
        self.participants = set()
        self.robots = {}
        self.fleet = set()
        self.fleet_at = 0
        self.doors = {}
        self.connections = 0
        self.error = None
        self.trials = []
        self.cancel_publisher = None
        self.cancel_id = self.cancel_deadline = None
        self.cancelled = self.cancel_ack = False
        self.node = rclpy.create_node("motionbrain_office")
        self.subs = {
            "/clock": (Clock, self.clock, qos_profile_sensor_data),
            "/map": (BuildingMap, self.building, LATCHED),
            "/rmf_traffic/participants": (Participants, self.schedule, LATCHED),
            "/robot_state": (RobotState, self.robot, 50),
            "/fleet_states": (FleetState, self.fleet_state, 10),
            "/door_states": (DoorState, self.door, 10),
            "/door_supervisor_heartbeat": (SupervisorHeartbeat, self.record("sessions"), 10),
            "/rmf_traffic/itinerary_set": (ItinerarySet, self.record("itinerary"), 20),
            "/dispatch_states": (DispatchStates, self.dispatch, 10),
            "/task_api_responses": (ApiResponse, self.response, LATCHED),
        }
        for topic, (msg, callback, qos) in self.subs.items():
            self.node.create_subscription(msg, topic, callback, qos)

    def emit(self, kind, data):
        self.seq += 1
        row = dict(run_id=self.run_id, seq=self.seq, sim_ns=self.sim,
                   received_ns=time.monotonic_ns(), type=kind, data=data)
        line = json.dumps(row, allow_nan=False)
        self.log.write(line + "\n")
        if WEB:
            print("EV", line, flush=True)
        for trial in self.trials:
            if self.cancel_id:
                if kind == "response" and data["request_id"] == self.cancel_id and data["type"] == 2:
                    require(data["payload"].get("success") is True, "cancel_rejected")
                    self.cancel_ack = True
                if kind == "task" and data["status"] == "canceled" and data["booking"]["id"] == trial.booking:
                    require(data["booking"]["requester"] == self.run_id and
                            data["assigned_to"] == dict(group=FLEET, name=trial.robot), "wrong_cancel_target")
                    self.cancelled = True
                if self.cancelled:
                    if kind == "task" and data["booking"]["id"] == trial.booking:
                        require(data["status"] == "canceled", "cancel_conflict")
                    return
            trial.apply(row)

    def record(self, kind):
        return lambda msg: self.emit(kind, message_to_ordereddict(msg))

    def clock(self, msg):
        now = nanos(msg.clock)
        require(now >= self.sim, "clock_reversed")
        if now > self.sim:
            self.sim, self.tick = now, time.monotonic_ns()

    def building(self, msg):
        levels = [level.name for level in msg.levels]
        doors = [d.name for level in msg.levels for d in level.doors]
        self.emit("map", dict(name=msg.name, levels=levels, doors=doors))
        self.map_ok = msg.name == "building" and levels == ["L1"] and set(doors) == DOORS

    def schedule(self, msg):
        self.emit("schedule", message_to_ordereddict(msg))
        self.participants = {p.description.name for p in msg.participants
                             if p.description.owner == FLEET}

    def robot(self, msg):
        if msg.name not in ROBOTS:
            return
        loc = msg.location
        stamp = nanos(loc.t)
        if msg.name in self.robots and self.robots[msg.name]["stamp"] >= stamp:
            return
        row = dict(name=msg.name, stamp=stamp, received=time.monotonic_ns(),
                   level=loc.level_name, pose=[loc.x, loc.y, loc.yaw], seq=msg.seq)
        self.robots[msg.name] = row
        self.emit("robot", row)

    def fleet_state(self, msg):
        if msg.name == FLEET:
            self.fleet_at = time.monotonic_ns()
            self.fleet = {robot.name for robot in msg.robots}
            self.emit("fleet", message_to_ordereddict(msg))

    def door(self, msg):
        if self.doors.get(msg.door_name) != msg.current_mode.value:
            self.doors[msg.door_name] = msg.current_mode.value
            self.emit("door", message_to_ordereddict(msg))

    def dispatch(self, msg):
        for state in [*msg.active, *msg.finished]:
            self.emit("dispatch", message_to_ordereddict(state))

    def response(self, msg):
        self.emit("response", dict(request_id=msg.request_id, type=msg.type,
                                   payload=json.loads(msg.json_msg)))

    async def receive(self, ws):
        self.connections += 1
        try:
            async for raw in ws:
                update = json.loads(raw)
                if update["type"] == "task_state_update":
                    self.emit("task", update["data"])
        except Exception as exc:
            self.error = exc
        finally:
            self.connections -= 1

    def check(self):
        now = time.monotonic_ns()
        return dict(clock=self.node.count_publishers("/clock") == 1 and self.sim >= 3 * SECOND,
                    building=self.map_ok, doors=set(self.doors) == DOORS,
                    schedule=self.participants == ROBOTS,
                    fleet=self.fleet == ROBOTS and now - self.fleet_at <= 2 * SECOND,
                    poses=ready(now, self.sim, self.tick, self.robots),
                    websocket=self.connections >= 2,
                    dispatcher=any(p.node_name == "rmf_dispatcher_node" for p in
                                   self.node.get_subscriptions_info_by_topic("/task_api_requests")))

    def endpoints(self):
        result = {}
        for topic in [*self.subs, "/task_api_requests"]:
            read = (self.node.get_subscriptions_info_by_topic if topic == "/task_api_requests"
                    else self.node.get_publishers_info_by_topic)
            result[topic] = [dict(node=p.node_name, type=p.topic_type,
                                  reliability=p.qos_profile.reliability.name,
                                  durability=p.qos_profile.durability.name) for p in read(topic)]
        return result

    def healthy(self, launch):
        require(launch.poll() is None, "launch_exited")
        if self.error:
            raise self.error
        checks = self.check()
        if self.trials and not all(checks.values()):
            raise ValueError(f"lost_readiness: {checks}")
        return all(checks.values())

    async def wait(self, launch, predicate, seconds, reason):
        deadline = time.monotonic() + seconds
        while True:
            for _ in range(8):
                rclpy.spin_once(self.node, timeout_sec=0)
            await asyncio.sleep(0.004)
            satisfied = self.healthy(launch) and predicate()
            if self.cancel_deadline is not None:
                within_deadline(time.monotonic(), self.cancel_deadline, "cancel_timeout")
            if WEB and reason == "incomplete_task" and not satisfied:
                self.check_cancel()
            within_deadline(time.monotonic(), deadline, reason)
            if satisfied:
                return deadline

    def check_cancel(self):
        trial = self.trials[0]
        if self.cancel_publisher is None:
            if not select.select([sys.stdin], [], [], 0)[0]:
                return
            cancel = json.loads(sys.stdin.readline(512))
            require(trial.dispatched and trial.fleet_match and trial.robot and not trial.completed
                    and cancel["booking"] == trial.booking and cancel["run"] == self.run_id
                    and re.fullmatch("cancel_task_[a-f0-9-]{36}", cancel["id"]), "invalid_cancel")
            self.cancel_deadline = time.monotonic() + 10
            self.cancel = cancel
            self.cancel_publisher = self.node.create_publisher(ApiRequest, "/task_api_requests", LATCHED)
        within_deadline(time.monotonic(), self.cancel_deadline, "cancel_timeout")
        if self.cancel and self.cancel_publisher.get_subscription_count() >= 2:
            payload = dict(type="cancel_task_request", task_id=trial.booking)
            self.cancel_id = self.cancel["id"]
            self.cancel_publisher.publish(ApiRequest(request_id=self.cancel["id"], json_msg=json.dumps(payload)))
            self.emit("cancel_sent", self.cancel)
            self.cancel = None

    async def run(self, launch):
        for category in ([None] if WEB else SCENARIOS):
            kind = category
            publisher = self.node.create_publisher(ApiRequest, "/task_api_requests", LATCHED)
            try:
                deadline = await self.wait(launch, lambda: publisher.get_subscription_count() >= 2,
                                           45, "not_ready")
                endpoints = self.endpoints()
                require(all(endpoints.values()) and len(endpoints["/clock"]) == 1,
                        "missing_or_ambiguous_endpoint")
                self.emit("endpoints", endpoints)
                self.emit("preflight", self.check())
                if WEB:
                    print("READY", self.run_id, flush=True)
                    deadline = await self.wait(launch, lambda: bool(select.select([sys.stdin], [], [], 0)[0]),
                                               5, "no_dispatch_right")
                    permit = json.loads(sys.stdin.readline(512))
                    kind, request_id = permit["kind"], permit["request_id"]
                    require(kind in SCENARIOS and permit["run"] == self.run_id
                            and re.fullmatch(kind + "_[a-f0-9-]{36}", request_id), "invalid_dispatch_right")
                else:
                    request_id = f"{kind}_{uuid.uuid4()}"
                description = SCENARIOS[kind]
                ms = self.sim // 1_000_000
                task = dict(category=kind, description=description, requester=self.run_id,
                            unix_millis_request_time=ms, unix_millis_earliest_start_time=ms)
                msg = ApiRequest(request_id=request_id, json_msg=json.dumps(
                    dict(type="dispatch_task_request", request=task)))
                trial = Trial(kind, request_id)
                self.trials.append(trial)
                self.emit("request", dict(request_id=request_id, **task))
                self.log.flush()
                os.fsync(self.log.fileno())
                self.healthy(launch)
                require(publisher.get_subscription_count() >= 2, "preflight_changed")
                within_deadline(time.monotonic(), deadline, "preflight_timeout")
                publisher.publish(msg)
                if WEB:
                    self.emit("published", dict(request_id=request_id))
                print("Published", kind, request_id)
                await self.wait(launch, lambda: trial.booking, 15, "unknown_response")
            finally:
                self.node.destroy_publisher(publisher)
            print("Accepted", trial.booking)
            await self.wait(launch, lambda: trial.done or (self.cancelled and self.cancel_ack),
                            600, "incomplete_task")
            if self.cancelled:
                return
            print("Verified", trial.result())


def stop_office(launch):
    # Signalling gz and the ROS plugins together can tear down the context mid-tick.
    log = OUT / "launch.log"
    try:
        result = subprocess.run(
            ["gz", "service", "-s", "/server_control", "--reqtype", "gz.msgs.ServerControl",
             "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", "stop: true"],
            capture_output=True, text=True, timeout=6, check=True)
        require(result.stdout.strip() == "data: true", "gazebo_stop_rejected")
        deadline = time.monotonic() + 5
        while not re.search(r"^\[INFO\] \[gz-\d+\]: process has finished cleanly", log.read_text(), re.M):
            within_deadline(time.monotonic(), deadline, "gazebo_stop_timeout")
            time.sleep(0.05)
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
        code = launch.wait(timeout=20)
    require(code == 0, f"shutdown_failed: {code}")
    return dict(exit_code=code, clean_exits=clean_exits(log.read_text()))


def write_json(name, obj):
    with (OUT / name).open("x") as stream:
        json.dump(obj, stream, indent=2, allow_nan=False)


async def main():
    # Docker Desktop can expose dormant kernel tunnel devices even with --network none.
    up = {name for _, name in socket.if_nameindex()
          if int((Path("/sys/class/net") / name / "flags").read_text(), 16) & 1}
    require(up == {"lo"}, "network_must_be_none")
    run_id = uuid.UUID(os.environ["OFFICE_RUN"]).hex if WEB else uuid.uuid4().hex
    os.environ.update(GZ_PARTITION="office_" + run_id, ROS_DOMAIN_ID=str(1 + int(run_id[:6], 16) % 100))
    for name in ("packages.tsv", "packages.lock", "assets.sha256", "models.lock"):
        shutil.copyfile(name, OUT / name)
    shutil.copyfile("install/share/rmf_demos_maps/maps/office/nav_graphs/0.yaml", OUT / "graph.yaml")
    with (OUT / "events.jsonl").open("x", buffering=1) as stream, (OUT / "launch.log").open("x") as logs:
        rclpy.init()
        office = Office(run_id, stream)
        write_json("run.json", dict(run_id=run_id, machine=platform.machine(), simulation=True,
                   domain=os.environ["ROS_DOMAIN_ID"], rmw=rclpy.get_rmw_implementation_identifier(),
                   assets_sha256=hashlib.sha256(Path("assets.sha256").read_bytes()).hexdigest()))
        try:
            async with websockets.serve(office.receive, "127.0.0.1", PORT):
                launch = subprocess.Popen(
                    ["ros2", "launch", "rmf_demos_gz", "office.launch.xml", "headless:=true",
                     f"server_uri:=ws://127.0.0.1:{PORT}"],
                    stdout=logs, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    await office.run(launch)
                    office.healthy(launch)
                except BaseException as exc:
                    try:
                        await asyncio.to_thread(stop_office, launch)
                    except Exception as cleanup:
                        exc.add_note(f"Office shutdown: {cleanup}")
                    raise
                shutdown = await asyncio.to_thread(stop_office, launch)
            office.emit("shutdown", shutdown)
            write_json("result.json", dict(run_id=run_id, shutdown=shutdown,
                                           tasks=([t.result() for t in office.trials] if WEB
                                                  else replay(OUT / "events.jsonl"))))
        except BaseException as exc:
            write_json("failed.json", dict(run_id=run_id, error=str(exc),
                       notes=getattr(exc, "__notes__", []), tasks=[trial.result() for trial in office.trials]))
            raise
        finally:
            office.node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    asyncio.run(main())

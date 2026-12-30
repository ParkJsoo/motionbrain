"""ROS-independent checks shared by the Office runner and its saved-event replay."""
from contextlib import nullcontext
import json
import math
import re
from pathlib import Path

FLEET = "tinyRobot"
ROBOTS = {"tinyRobot1", "tinyRobot2"}
DOORS = {"coe_door", "hardware_door", "main_door"}
SECOND = 10**9
SCENARIOS = {
    "delivery": {
        "pickup": {"place": "pantry", "handler": "coke_dispenser", "payload": []},
        "dropoff": {"place": "hardware_2", "handler": "coke_ingestor", "payload": []},
    },
    "patrol": {"places": ["coe", "lounge"], "rounds": 3},
}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


PROCESSES = {"rmf_traffic_schedule", "rmf_traffic_blockade", "building_map_server",
             "door_supervisor", "lift_supervisor", "rmf_task_dispatcher", "fleet_manager",
             "fleet_adapter", "gz", "parameter_bridge"}


def clean_exits(log):
    """ros2 launch itself can return zero after a child crashed or needed SIGKILL."""
    started = re.findall(r"^\[INFO\] \[([\w-]+)\]: process started with pid \[(\d+)\]", log, re.M)
    stopped = re.findall(r"^\[INFO\] \[([\w-]+)\]: process has finished cleanly \[pid (\d+)\]", log, re.M)
    names = sorted(name.rsplit("-", 1)[0] for name, _ in started)
    require(names == sorted(PROCESSES) and sorted(started) == sorted(stopped),
            "unclean_child_shutdown")
    return names


def within_deadline(now, deadline, reason):
    if now >= deadline:
        raise TimeoutError(reason)


def ready(now, sim, clock_at, robots):
    """Both slotcar samples must advance independently of the fleet adapter."""
    if not sim or not 0 <= now - clock_at <= 2 * SECOND or set(robots) != ROBOTS:
        return False
    return all(0 <= now - row["received"] <= 2 * SECOND
               and -SECOND // 4 <= sim - row["stamp"] <= 2 * SECOND
               and row["level"] == "L1" and all(math.isfinite(x) for x in row["pose"])
               for row in robots.values())


class Trial:
    def __init__(self, kind, request_id):
        self.kind = kind
        self.request_id = request_id
        self.booking = None
        self.dispatched = False
        self.robot = None
        self.completed = False
        self.first_pose = None
        self.last_stamp = 0
        self.fleet_match = False
        self.owned_since = None
        self.times = {}
        self.distance = 0.0

    def apply(self, event):
        data = event["data"]
        sim = event["sim_ns"]
        if event["type"] == "request" and data["request_id"] == self.request_id:
            require(data["requester"] == event["run_id"], "wrong_requester")
            self.times["request"] = sim
        elif event["type"] == "response" and data["request_id"] == self.request_id:
            if data["type"] == 1:  # TYPE_ACKNOWLEDGE
                return
            require(data["type"] == 2 and data["payload"]["success"] is True, "dispatch_rejected")
            state = data["payload"]["state"]
            require(state["category"] == self.kind and state["detail"] == SCENARIOS[self.kind]
                    and state["booking"]["requester"] == event["run_id"], "wrong_response")
            booking = state["booking"]["id"]
            self.times.setdefault("accepted", sim)
            require(isinstance(booking, str) and booking and self.booking in (None, booking),
                    "conflicting_booking")
            self.booking = booking
        elif self.booking and event["type"] == "dispatch" and data["task_id"] == self.booking:
            require(data["status"] not in (4, 5), "dispatch_failed")
            if data["status"] == 3:
                assignment = data["assignment"]
                require(assignment["is_assigned"] and assignment["fleet_name"] == FLEET,
                        "fleet_mismatch")
                self.dispatched = True
                self.times.setdefault("dispatched", sim)
        elif self.booking and event["type"] == "task" and data["booking"]["id"] == self.booking:
            status = data["status"]
            require(status not in ("failed", "canceled", "killed", "error", "skipped"), status)
            if status not in ("underway", "completed"):
                return
            require(data["booking"]["requester"] == event["run_id"], "wrong_task_owner")
            who = data["assigned_to"]
            require(who["group"] == FLEET and who["name"] in ROBOTS, "unexpected_assignee")
            if status == "underway":
                require(not self.completed, "execution_after_terminal")
                require(self.robot in (None, who["name"]), "robot_changed")
                self.robot = who["name"]
                self.times.setdefault("executing", sim)
            else:
                require(self.robot == who["name"], "completion_without_execution")
                self.completed = True
                self.times.setdefault("completed", sim)
        elif event["type"] == "fleet" and self.robot and not self.completed:
            owners = [r["name"] for r in data["robots"] if r["task_id"] == self.booking]
            reports = [r["task_id"] for r in data["robots"] if r["name"] == self.robot]
            require(data["name"] == FLEET and (not owners or owners == [self.robot])
                    and len(reports) == 1 and reports[0] in ("", self.booking),
                    "fleet_owner_mismatch")
            if owners:
                self.fleet_match = True
                if self.owned_since is None:
                    self.owned_since = sim
            else:
                self.owned_since = None
                # The adapter may clear its task before the final WebSocket update.
                # Never count displacement across a gap in task ownership.
                self.first_pose = None
        elif (event["type"] == "robot" and self.owned_since is not None and self.robot == data["name"]
              and not self.completed):
            require(data["stamp"] > self.last_stamp and data["level"] == "L1"
                    and -SECOND // 4 <= sim - data["stamp"] <= 2 * SECOND
                    and all(math.isfinite(x) for x in data["pose"]), "invalid_pose")
            self.last_stamp = data["stamp"]
            # Transport freshness alone cannot place a sample inside this ownership interval.
            if not self.owned_since <= self.last_stamp <= sim:
                return
            pos = data["pose"][:2]
            if self.first_pose is None:
                self.first_pose = pos
            self.distance = max(self.distance, math.dist(pos, self.first_pose))

    @property
    def done(self):
        return self.dispatched and self.completed and self.fleet_match and self.distance >= 1.0

    def result(self):
        return dict(kind=self.kind, request_id=self.request_id, booking_id=self.booking,
                    dispatched=self.dispatched, robot=self.robot, completed=self.completed,
                    fleet_match=self.fleet_match, observed_sim_ns=self.times,
                    max_displacement_m=round(self.distance, 3), verified=self.done)


def replay(path):
    trials = []
    last_sim = last_rx = 0
    preflight = False
    finished = False
    run_id = None
    with (nullcontext(path) if hasattr(path, "read") else Path(path).open()) as stream:
        for seq, line in enumerate(stream, 1):
            e = json.loads(line)
            require(not finished, "event_after_shutdown")
            if seq == 1:
                run_id = e["run_id"]
            require(run_id and e["run_id"] == run_id and e["seq"] == seq, "different_run_or_gap")
            require(e["sim_ns"] >= last_sim, "clock_reversed")
            require(e["received_ns"] >= last_rx, "receiver_time_reversed")
            last_sim, last_rx = e["sim_ns"], e["received_ns"]
            if e["type"] == "shutdown":
                require(e["data"]["exit_code"] == 0, "launch_failed")
                require(e["data"].get("clean_exits") == sorted(PROCESSES), "unclean_child_shutdown")
                finished = True
            if e["type"] == "preflight":
                checks = e["data"]
                require(all(checks.get(key) is True for key in (
                    "clock", "building", "doors", "schedule", "fleet", "poses",
                    "websocket", "dispatcher")), "failed_preflight")
                preflight = True
            if e["type"] == "request":
                data = e["data"]
                require(len(trials) < len(SCENARIOS) and all(t.done for t in trials), "overlap")
                require(preflight, "missing_preflight")
                preflight = False
                kind = list(SCENARIOS)[len(trials)]
                require(data["category"] == kind and data["description"] == SCENARIOS[kind],
                        "unexpected_request")
                require(data["request_id"] not in [t.request_id for t in trials], "duplicate_request")
                trials.append(Trial(kind, data["request_id"]))
            for trial in trials:
                trial.apply(e)
    require(finished and len(trials) == 2 and all(t.done for t in trials), "incomplete_run")
    require(len({t.booking for t in trials}) == 2, "duplicate_booking")
    return [t.result() for t in trials]


if __name__ == "__main__":
    import sys

    print(json.dumps(replay(sys.argv[1]), indent=2))

"""Run one headless Office child, communicating only over inherited pipes."""
import asyncio
import json
import os
import time
from uuid import uuid4

import yaml

from tools.fleet_sim.evidence import Trial, clean_exits, require
from .fleet import GRAPH, digest, project


def launch_args(output, run, image):
    return ["docker", "run", "--rm", "-i", "--init", "--pull", "never", "--network", "none",
            "--read-only", "--tmpfs", "/tmp:rw,exec", "--user", f"{os.getuid()}:{os.getgid()}",
            "--cap-drop", "ALL", "--security-opt", "no-new-privileges",
            "--mount", f"type=bind,src={output},dst=/output", "-e", "OFFICE_RUN=" + run,
            image, "bash", "-ec", "source install/setup.bash && "
            "export GZ_SIM_RESOURCE_PATH=/opt/office/models:$GZ_SIM_RESOURCE_PATH && "
            "exec python3 -u office.py --supervised"]


class OfficeWorker:
    def __init__(self, ledger, image):
        self.db = ledger
        self.image = image
        self.run_id = ledger.run.hex
        self.output = ledger.root / "simulation"
        self.rows = []
        self.graph = self.map_hash = self.trial = self.shutdown = None
        self.sent = self.cancel_sent = False
        self.cancel_ack = None
        self.terminal = None
        self.updated = 0
        self.count = self.last_sim = 0

    def permit(self, mission, pipe):
        graph = (self.output / "graph.yaml").read_bytes()
        manifest = (self.output / "assets.sha256").read_bytes()
        meta = json.loads((self.output / "run.json").read_text())
        self.map_hash = digest(graph)
        require(meta["simulation"] is True and meta["run_id"] == self.run_id
                and meta["assets_sha256"] == digest(manifest)
                and f"{self.map_hash}  {GRAPH}" in manifest.decode().splitlines(), "map_hash")
        self.graph = yaml.safe_load(graph)
        require(self.rows[-1]["type"] == "preflight" and all(self.rows[-1]["data"].values()), "not_ready")
        project(self.rows, self.graph, [])
        row = self.db.claim(mission, self.map_hash)
        kind = row["scenario_id"].removeprefix("office_")
        self.trial = Trial(kind, row["request_id"])
        with self.db.locked() as (_, current):
            require(current == row, "dispatch_revoked")
            pipe.write((json.dumps(dict(kind=kind, request_id=row["request_id"], run=self.run_id)) + "\n").encode())

    def consume(self, event):
        self.count += 1
        require(event["run_id"] == self.run_id and event["seq"] == self.count and self.shutdown is None
                and event["sim_ns"] >= self.last_sim, "stream_mismatch")
        self.last_sim = event["sim_ns"]
        self.updated = time.monotonic()
        kind = event["type"]
        if kind in ("task", "dispatch") and (not self.trial or not self.trial.booking):
            # Do not retroactively associate an unverified pre-booking event with this run.
            return
        self.apply(event)
        if kind not in ("fleet", "endpoints"):
            self.rows.append(event)

    def apply(self, event):
        kind, data = event["type"], event["data"]
        t = self.trial
        if t is None:
            require(kind not in ("request", "published", "task", "response"), "early_request")
            return
        if kind == "request":
            require(data["request_id"] == t.request_id and "request" not in t.times, "unexpected_request")
        if kind == "published":
            require(not self.sent and "request" in t.times and data["request_id"] == t.request_id,
                    "unexpected_publish")
            self.sent = True
        if kind == "shutdown":
            self.shutdown = data
        if kind == "cancel_sent":
            require(not self.cancel_sent and data["id"] == getattr(self, "cancel_id", None)
                    and data["booking"] == t.booking and data["run"] == self.run_id, "wrong_cancel")
            self.cancel_sent = True
        if kind == "response" and data["request_id"] == getattr(self, "cancel_id", None):
            if data["type"] == 2:
                success = data["payload"].get("success") is True
                require(self.cancel_sent and self.cancel_ack in (None, success), "cancel_conflict")
                self.cancel_ack = success
            return
        if kind == "task" and t.booking and data["booking"]["id"] == t.booking:
            require(data["booking"].get("requester") == self.run_id, "wrong_task_owner")
            if t.robot:
                require(data.get("assigned_to") == dict(group="tinyRobot", name=t.robot), "wrong_robot")
            if self.terminal:
                require(data["status"] == self.terminal, "conflicting_terminal")
            if data["status"] in ("canceled", "failed"):
                require(t.robot and not t.completed, "conflicting_terminal")
                self.terminal = data["status"]
                return
        if (kind == "response" and data["request_id"] == t.request_id and data["type"] == 2
                and data["payload"].get("success") is False and not t.booking):
            self.terminal = "rejected"
            return
        if self.terminal:
            if kind == "dispatch" and data["status"] == 3:
                t.apply(event)
            if kind == "response" and data["request_id"] == t.request_id and data["type"] == 2:
                require(self.terminal != "rejected", "conflicting_response")
                t.apply(event)
            return
        t.apply(event)

    def update(self, pipe):
        t = self.trial
        if not t or not self.sent:
            return
        # Commit the cancellation right before writing its one command too.
        cancel = None
        with self.db.locked() as (db, m):
            require(m["request_id"] == t.request_id, "different_mission")
            if m["state"] == "dispatching" and t.booking:
                m = self.db.transition(db, m, "accepted", "booking_received", booking_id=t.booking)
            if m["state"] == "accepted" and t.dispatched and t.robot and t.fleet_match:
                m = self.db.transition(db, m, "executing", "assignment_verified", robot=t.robot)
            if m["state"] == "cancel_pending" and not m["cancel_id"]:
                require(t.dispatched and t.robot and t.fleet_match and not t.completed, "cancel_boundary")
                self.cancel_id = "cancel_task_" + str(uuid4())
                self.db.transition(db, m, "cancel_pending", "cancel_consumed", booking_id=t.booking,
                                   robot=t.robot, cancel_id=self.cancel_id)
                cancel = dict(id=self.cancel_id, booking=t.booking, run=self.run_id)
        if cancel:
            pipe.write((json.dumps(cancel) + "\n").encode())

    def finish(self, reason, success=False):
        with self.db.locked() as (db, m):
            if m["state"] not in ("queued", "dispatching", "accepted", "executing", "cancel_pending"):
                return
            state = "held" if m["state"] == "queued" else "unresolved"
            if reason == "rmf_" + str(self.terminal) and self.sent and self.terminal in ("rejected", "failed"):
                state = self.terminal
            if reason == "rmf_canceled" and self.cancel_sent and self.cancel_ack and m["cancel_id"]:
                state = "cancelled"
            if success and m["state"] == "executing" and not self.terminal:
                state = "succeeded"
            self.db.transition(db, m, state, reason, evidence=dict(
                published=True if self.sent else (None if m["request_id"] else False), terminal=self.terminal, cancel_ack=self.cancel_ack,
                observed=self.trial.result() if self.trial else None))

    async def run(self, mission):
        process = None
        stopping = False
        reason, success = "office_unavailable", False
        try:
            self.output.mkdir(mode=0o700)
            with (self.output / "stderr.log").open("xb") as errors:
                process = await asyncio.create_subprocess_exec(
                    *launch_args(self.output, self.run_id, self.image), stdin=asyncio.subprocess.PIPE,
                    stdout=asyncio.subprocess.PIPE, stderr=errors, limit=512*1024)
            sync = 0
            reason = "bridge_interrupted"
            async with asyncio.timeout(780):
                while line := await asyncio.wait_for(process.stdout.readline(), 65):
                    if line.startswith(b"EV "):
                        self.consume(json.loads(line[3:]))
                    elif line.strip() == ("READY " + self.run_id).encode():
                        self.permit(mission, process.stdin)
                    if self.sent and time.monotonic() >= sync:
                        self.update(process.stdin)
                        sync = time.monotonic() + 0.4
                code = await process.wait()
            self.update(process.stdin)
            if code == 0 and self.sent and self.shutdown:
                exits = clean_exits((self.output / "launch.log").read_text())
                require(self.shutdown == dict(exit_code=0, clean_exits=exits), "child_shutdown")
                result = json.loads((self.output / "result.json").read_text())
                require(result == dict(run_id=self.run_id, tasks=[self.trial.result()], shutdown=self.shutdown),
                        "result_mismatch")
                if self.terminal == "canceled":
                    reason = "rmf_canceled"
                elif self.trial.done:
                    reason, success = "verified_completion", True
            elif self.terminal in ("rejected", "failed"):
                clean_exits((self.output / "launch.log").read_text())
                reason = "rmf_" + self.terminal
            else:
                reason = "office_incomplete"
        except asyncio.CancelledError:
            stopping = True
            reason = "api_stopping"
            raise
        except Exception as exc:
            reason = "bridge_" + type(exc).__name__
        finally:
            try:
                if process and process.returncode is None:
                    process.terminate()
                    try:
                        await asyncio.wait_for(process.communicate(), 12)
                    except TimeoutError:
                        process.kill()
                        await asyncio.wait_for(process.communicate(), 5)
            finally:
                if not stopping:
                    self.finish(reason, success)

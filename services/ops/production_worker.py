"""Supervise a single operation. The child receives no DB credentials or network."""
import argparse
import asyncio
from contextlib import asynccontextmanager
import hashlib
import json
import os
from pathlib import Path
import re
from selectors import DefaultSelector, EVENT_READ
import subprocess
from threading import Event
import time

from fastapi import HTTPException
import psycopg
import uvicorn

from tools.arm_cell.cycle import Cycle
from .production import ProductionDB, production_app
from .dispatch import require

ROOT = Path(__file__).resolve().parents[2]
PHASES = ("prepare", "inspect", "return")


def verify(output, ticket):
    """Recompute all transitions from both arms before releasing the fixture."""
    report = json.loads((output / "report.json").read_bytes())
    model = ROOT / "ros2_ws/src/motionbrain_description/urdf/motionbrain.urdf"
    require(report["schema"] == "motionbrain.operation.v1" and report["simulation"] is True
            and report["job"] == ticket["job"].hex and report["generation"] == ticket["generation"]
            and report["arm"] == ticket["arm"] and report["mode"] == "assigned"
            and report["model"] == hashlib.sha256(model.read_bytes()).hexdigest()
            and report["reason"] is None and report["dropped"] == 0, "invalid_operation")
    rows = [json.loads(line) for line in (output / "frames.jsonl").read_bytes().splitlines()]
    require(rows and rows == report["frames"], "record_mismatch")
    cycle = Cycle(ticket["arm"])
    transitions = {}
    for row in rows:
        before = cycle.phase
        expected = cycle.step(row["at"], row["samples"])
        require((row["phase"], row["owner"], row["commands"]) == (cycle.phase, cycle.owner, expected),
                "transition_mismatch")
        if before != cycle.phase:
            transitions[cycle.phase] = row["at"]
    require(list(transitions) == [*PHASES, "complete"], "incomplete")
    return dict(job=str(ticket["job"]), generation=ticket["generation"], arm=ticket["arm"],
                verified=True, commands=3, duration_ms=rows[-1]["at"] - rows[0]["at"],
                transitions=transitions)


class Worker:
    def __init__(self, ledger):
        self.db = ledger
        self.stop = Event()
        self.job = None

    def idle(self, job):
        if self.job is not None:
            return False
        try:
            names = subprocess.check_output(["docker", "ps", "-a", "--filter",
                "name=^/mb-cell-" + job.hex + "$", "--format", "{{.Names}}"], timeout=2)
            return not names.strip()
        except (OSError, subprocess.SubprocessError):
            return False

    def permit(self, ticket, phase, nonce, pipe):
        with self.db.guard(ticket) as (db, row):
            require(row["status"] == "running" and not self.stop.is_set(), "stopped")
            grants = db.execute("""SELECT reason FROM production_events WHERE job_id=%s
                AND status='running' ORDER BY cursor""", (ticket["job"],)).fetchall()
            require([e["reason"] for e in grants] == ["dispatch_consumed",
                    *(p + "_granted" for p in PHASES[:PHASES.index(phase)])], "phase_mismatch")
            self.db.event(db, row, "running", phase + "_granted")
        # Persist the grant before writing. Serialize the final check with cancellation.
        with self.db.guard(ticket) as (_, row):
            require(row["status"] == "running" and not self.stop.is_set(), "stopped")
            require(pipe.write(nonce + b"\n") == 33, "pipe_closed")

    def run_child(self, ticket):
        job = ticket["job"].hex
        out = self.db.root / ("operation-" + job)
        args = ["bash", "tools/arm_cell/run.sh", "assigned", job, ticket["arm"],
                str(ticket["generation"]), str(out)]
        with (self.db.root / (job + ".log")).open("xb") as logs, DefaultSelector() as poll:
            with self.db.guard(ticket) as (_, row):
                require(row["status"] == "running" and not self.stop.is_set(), "stopped")
            child = subprocess.Popen(args, cwd=ROOT, stdout=subprocess.PIPE, stderr=logs,
                                     stdin=subprocess.PIPE, bufsize=0)
            deadline = time.monotonic() + 75
            grants = 0
            try:
                poll.register(child.stdout, EVENT_READ)
                os.set_blocking(child.stdout.fileno(), False)
                pending = b""
                while True:
                    require(not self.stop.is_set() and time.monotonic() < deadline, "deadline")
                    if not poll.select(.2):
                        with self.db.guard(ticket) as (_, row):
                            require(row["status"] == "running", "cancelled")
                        continue
                    chunk = os.read(child.stdout.fileno(), 4096)
                    if not chunk:
                        require(not pending, "partial_line")
                        break
                    pending += chunk
                    while b"\n" in pending:
                        line, pending = pending.split(b"\n", 1)
                        if line.startswith(b"PERMIT"):
                            _, phase, nonce = line.split()
                            require(grants < len(PHASES) and phase.decode() == PHASES[grants]
                                    and re.fullmatch(b"[0-9a-f]{32}", nonce), "unexpected_permit")
                            self.permit(ticket, phase.decode(), nonce, child.stdin)
                            grants += 1
                        else:
                            logs.write(line + b"\n")
                    require(len(pending) < 4096, "oversized_line")
                if child.wait(timeout=5) != 0 or grants != 3:
                    return None
                return verify(out, ticket)
            finally:
                child.stdin.close()
                child.stdout.close()
                if child.poll() is None:
                    child.terminate()
                    try:
                        child.wait(timeout=6)
                    except subprocess.TimeoutExpired:
                        child.kill()
                        child.wait(timeout=3)

    def execute(self, ticket):
        self.job = ticket["job"]
        result, reason = None, "process_failed"
        try:
            try:
                result = self.run_child(ticket)
            except psycopg.Error:
                reason = "storage_interrupted"
            except (HTTPException, KeyError, IndexError, TypeError, ValueError):
                reason = "invalid_report"
            except (OSError, subprocess.SubprocessError):
                pass
            self.db.finish(ticket, result, reason)
        finally:
            self.job = None

    def reconcile(self):
        # Only the sole supervisor, between children, can reconcile an ambiguous commit.
        # Committed completions, later assignments and previous unresolved decisions stand.
        with self.db.locked() as (db, _):
            row = self.db.active(db)
            if row and row["status"] in ("running", "cancelling"):
                self.db.event(db, row, "unresolved", "storage_interrupted")

    def supervise(self):
        uncertain = False
        while not self.stop.is_set():
            try:
                if uncertain:
                    self.reconcile()
                    uncertain = False
                ticket = self.db.take()
                if ticket:
                    self.execute(ticket)
            except psycopg.Error:
                uncertain = True
            except HTTPException as exc:
                if exc.detail == "retired":
                    return
                uncertain = True
            self.stop.wait(.2)


def create_app(ledger):
    worker = Worker(ledger)
    app = production_app(ledger, worker.idle)

    @asynccontextmanager
    async def lifespan(_):
        task = asyncio.create_task(asyncio.to_thread(worker.supervise))
        try:
            yield
        finally:
            worker.stop.set()
            await task

    app.router.lifespan_context = lifespan
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--uds", required=True, type=Path)
    args = parser.parse_args()
    parent = args.uds.parent.stat()
    require(parent.st_uid == os.getuid() and not parent.st_mode & 0o077
            and not args.uds.exists() and not args.uds.is_symlink(), "private_socket_required")
    with ProductionDB(args.directory).open() as ledger:
        uvicorn.run(create_app(ledger), uds=str(args.uds), access_log=False, proxy_headers=False)

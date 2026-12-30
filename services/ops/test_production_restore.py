"""Restore simulated workcell snapshots into unused PostgreSQL volumes only."""
from io import BytesIO
import json
import os
from pathlib import Path
import tempfile
import unittest
from uuid import uuid4

from fastapi import HTTPException
from fastapi.testclient import TestClient

from .production import ProductionDB, Register, Start, production_app
from .production_worker import PHASES, Worker
from .recovery import backup, compose, restore


def evidence(board):
    events = board["events"]
    return {
        "unresolved": [o["code"] for o in board["orders"] if o["status"] == "unresolved"],
        "occupied": [s["job_id"] for s in board["steps"] if s["job_id"] and not s["released_at"]],
        "consumed": [e["job_id"] for e in events if e["reason"] == "dispatch_consumed"],
        "grants": [(e["job_id"], e["reason"]) for e in events if e["reason"].endswith("_granted")],
        "verified": [(e["job_id"], e["detail"]["commands"]) for e in events if e["reason"] == "step_verified"],
    }


def cleanup_replica(replica, root, project, env):
    # restore() creates this directory only after verifying the project is unused.
    if (root / replica.marker).is_file():
        replica(root).compose("down", "-v")
    elif root.is_dir():
        compose(project, "down", "-v", env=env)


class RestoreProduction(unittest.TestCase):
    def test_each_dispatch_boundary(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        directory = Path(temp.name)
        source = ProductionDB(directory / "source")
        self.addCleanup(source.compose, "down", "-v")
        actor = ("operator", "operator")
        key = uuid4()
        archives = []

        with source.open() as db:
            base = dict(run=db.run, epoch=db.instance, code="PAIR")
            db.command(actor, uuid4(), Register(action="register", recipe="paired", priority=0, **base))
            db.command(actor, uuid4(), Start(action="start", cursor=1, **base))
            first = db.take()
            worker = Worker(db)
            if os.getenv("CELL_GAZEBO_TEST") == "1":
                worker.execute(first)
            else:
                # Simulate the child and its verified return in CI.
                for phase in PHASES:
                    worker.permit(first, phase, b"a" * 32, BytesIO())
                db.finish(first, dict(job=str(first["job"]), arm=first["arm"],
                                      generation=first["generation"], verified=True, commands=3,
                                      duration_ms=2300))
            self.assertEqual(db.snapshot()["offer"]["arm"], "arm_b")
            start = Start(action="start", cursor=db.snapshot()["cursor"], **base)
            receipt = db.command(actor, key, start)
            for state in ("assigned", "running", "unresolved"):
                if state == "running":
                    second = db.take()
                    worker.permit(second, "prepare", b"b" * 32, BytesIO())
                if state == "unresolved":
                    db.finish(second, reason="execution_interrupted")
                board = db.snapshot()
                self.assertEqual(board["orders"][0]["status"], state)
                archive = directory / (state + ".dump")
                digest = backup(source.project + db.run.hex, archive,
                                dict(os.environ, OPS_SECRETS=str(source.root), COMPOSE_PROFILES=""))
                archives.append((state, archive, digest, board))

        # The source has stopped. Reuse its logical run ID but never its project or credentials.
        for state, archive, digest, before in archives:
            with self.subTest(state=state):
                class Replica(ProductionDB):
                    project = "mb-cell-restore-" + uuid4().hex + "-"

                root = (directory / state).resolve()
                project = Replica.project + source.run.hex
                env = dict(os.environ, OPS_SECRETS=str(root), COMPOSE_PROFILES="")
                self.assertFalse(root.exists())
                self.addCleanup(cleanup_replica, Replica, root, project, env)
                restore(archive, digest, env, project)
                (root / Replica.marker).write_text(json.dumps(dict(run=source.run.hex, path=str(root))))
                replica = Replica(root)
                with replica.open() as db:
                    after = db.snapshot()
                    self.assertNotEqual(before["epoch"], after["epoch"])
                    self.assertEqual(after["events"][:before["cursor"]], before["events"])
                    self.assertEqual(after["cursor"], before["cursor"] + int(state != "unresolved"))
                    self.assertEqual(after["events"][-1]["reason"],
                                     "execution_interrupted" if state == "unresolved" else "api_restarted")
                    previous = evidence(before)
                    self.assertEqual(previous["unresolved"], ["PAIR"] if state == "unresolved" else [])
                    self.assertEqual(previous["occupied"], [second["job"]])
                    self.assertEqual(previous["verified"], [(first["job"], 3)])
                    self.assertEqual(len(previous["consumed"]), 1 if state == "assigned" else 2)
                    self.assertEqual(len(previous["grants"]), 3 if state == "assigned" else 4)
                    self.assertEqual(evidence(after), {**previous, "unresolved": ["PAIR"]})
                    self.assertEqual(db.command(actor, key, start), receipt)
                    with self.assertRaises(HTTPException):
                        db.command(actor, uuid4(), start)
                    with self.assertRaises(HTTPException):
                        db.command(actor, uuid4(), Start(action="start", cursor=after["cursor"],
                                                        run=db.run, epoch=db.instance, code="PAIR"))
                    self.assertIsNone(db.take())
                    self.assertEqual(db.snapshot(), after)
                    api = TestClient(production_app(db))
                    for path, expected in ((source.root, 401), (root, 200)):
                        token = json.loads((path / "actors.json").read_text())["viewer"]["token"]
                        response = api.get("/v1/production", headers={"Authorization": "Bearer " + token})
                        self.assertEqual(response.status_code, expected)

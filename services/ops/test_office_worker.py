"""Opt-in isolation checks with Docker Office, using disposable PostgreSQL databases."""
import asyncio
import json
import os
from pathlib import Path
import tempfile
import unittest
from uuid import UUID, uuid4
from types import SimpleNamespace
from unittest.mock import patch

import psycopg
from fastapi import HTTPException
from fastapi.testclient import TestClient

from tools.fleet_sim.evidence import Trial
from .office_api import create_dispatch, live_frame
from .test_fleet import fixture

from .dispatch import Change, Register
from .office_db import OfficeDB
from .office_worker import OfficeWorker


class Stream(unittest.TestCase):
    def setUp(self):
        self.ledger = SimpleNamespace(run=uuid4(), instance=uuid4(), root=Path("."))
        self.worker = OfficeWorker(self.ledger, "")
        self.worker.trial = Trial("delivery", "request")
        self.worker.trial.booking = "booking"
        self.worker.trial.robot = "tinyRobot1"
        self.worker.cancel_id = "cancel"

    def event(self, kind, **data):
        self.worker.consume(dict(type=kind, data=data, seq=self.worker.count + 1,
                                 run_id=self.worker.run_id, sim_ns=1))

    def task(self, status, robot="tinyRobot1"):
        self.event("task", booking=dict(id="booking", requester=self.worker.run_id),
                   assigned_to=dict(group="tinyRobot", name=robot), status=status)

    def test_terminal_conflict_and_wrong_owner_never_project(self):
        self.worker.trial.booking = None
        self.task("completed", "tinyRobot2")
        self.worker.trial.booking = "booking"
        with self.assertRaisesRegex(ValueError, "wrong_robot"):
            self.task("completed", "tinyRobot2")
        with self.assertRaisesRegex(ValueError, "wrong_task_owner"):
            self.event("task", booking=dict(id="booking", requester="other"), status="completed")
        self.task("canceled")
        with self.assertRaisesRegex(ValueError, "conflicting_terminal"):
            self.task("completed")
        self.assertEqual([row["data"]["status"] for row in self.worker.rows], ["canceled"])

    def test_confirmation_requires_prior_booking_and_valid_assignment(self):
        trial = self.worker.trial
        invalid = dict(is_assigned=False, fleet_name="other")
        trial.booking = None
        self.event("dispatch", status=3, task_id="booking", assignment=invalid)
        trial.booking = "booking"
        with self.assertRaisesRegex(ValueError, "fleet_mismatch"):
            self.event("dispatch", status=3, task_id="booking", assignment=invalid)
        self.assertFalse(self.worker.rows)
        self.event("dispatch", status=3, task_id="booking", assignment=dict(is_assigned=True, fleet_name="tinyRobot"))
        self.assertTrue(trial.dispatched)
        self.assertEqual(len(self.worker.rows), 1)

    def test_conflicting_ack(self):
        self.event("cancel_sent", id="cancel", booking="booking", run=self.worker.run_id)
        self.event("response", request_id="cancel", type=2, payload=dict(success=True))
        with self.assertRaisesRegex(ValueError, "cancel_conflict"):
            self.event("response", request_id="cancel", type=2, payload=dict(success=False))

    def test_stream_gap(self):
        with self.assertRaisesRegex(ValueError, "stream_mismatch"):
            self.worker.consume(dict(run_id=self.worker.run_id, seq=2))
        self.assertFalse(self.worker.rows)

    def test_invalid_pose_does_not_hide_ledger(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.worker.rows = fixture(root)
            self.worker.graph = json.loads((root / "graph.yaml").read_text())
            self.worker.rows.insert(1, dict(type="robot", data=dict(name="tinyRobot1",
                                           level="L2", stamp=1), sim_ns=1, seq=1))
        self.ledger.report = lambda: dict(run_id=str(self.ledger.run), events=[], mission=dict(state="unresolved"))
        with patch("services.ops.office_api.OfficeWorker", return_value=self.worker):
            api = TestClient(create_dispatch(self.ledger, ""))
            data = api.get("/v1/fleet/snapshot").json()
        self.assertEqual(data["mission"]["state"], "unresolved")
        self.assertIsNone(data["frame"])
        self.assertTrue(data["observation_error"])


@unittest.skipUnless(os.environ.get("FLEET_TEST_IMAGE"), "requires a built Office image")
class Bridge(unittest.TestCase):
    def world(self):
        root = Path(tempfile.mkdtemp(prefix="worker-", dir=".local"))
        db = OfficeDB(root / "world")
        self.world_db = db
        self.addCleanup(db.compose, "down", "-v")
        ledger = self.enterContext(db.open())
        worker = OfficeWorker(ledger, os.environ["FLEET_TEST_IMAGE"])
        key = uuid4()
        body = Register(run_id=ledger.run, scenario_id="office_delivery")
        issue = lambda: ledger.command(("operator", "operator"), key, "register", body)
        return worker, issue, UUID(issue()["mission_id"])

    def test_response_loss_no_second_publish(self):
        self.lost("response")

    def test_publish_marker_missing_is_unknown(self):
        self.lost("published")

    def lost(self, kind):
        worker, issue, mission = self.world()
        consume = worker.consume

        def drop(event):
            if event["type"] == kind and (worker.sent or kind == "published"):
                raise ConnectionError("simulated response loss")
            consume(event)

        worker.consume = drop
        asyncio.run(worker.run(mission))
        report = worker.db.report()
        self.assertEqual(report["mission"]["state"], "unresolved")
        self.assertIs(report["events"][-1]["evidence"]["published"], True if kind == "response" else None)
        self.assertEqual(report["events"][-1]["reason"], "bridge_ConnectionError")
        self.assertEqual(issue()["mission_id"], str(mission))
        with self.assertRaises(HTTPException):
            worker.db.claim(mission, worker.map_hash)
        raw = (worker.output / "events.jsonl").read_text().splitlines()
        self.assertEqual(sum(json.loads(r)["type"] == "published" for r in raw), 1)

    def test_db_loss_after_publish(self):
        worker, issue, mission = self.world()
        consume = worker.consume

        def stop_db(event):
            consume(event)
            if event["type"] == "published":
                self.world_db.compose("stop", "db")

        worker.consume = stop_db
        with self.assertRaises(psycopg.Error):
            asyncio.run(worker.run(mission))
        self.assertTrue(worker.sent)
        # Reopen the original volume as after an API restart, even if its host port changed.
        self.world_db.compose("up", "-d", "--wait", "db")
        worker.db.port = int(self.world_db.compose("port", "db", "5432").rsplit(":", 1)[1])
        worker.db.start()
        self.assertEqual(worker.db.report()["mission"]["state"], "unresolved")
        self.assertEqual(issue()["mission_id"], str(mission))
        with self.assertRaises(HTTPException):
            worker.db.claim(mission, worker.map_hash)
        raw = (worker.output / "events.jsonl").read_text().splitlines()
        self.assertEqual(sum(json.loads(r)["type"] == "published" for r in raw), 1)

    def test_cancel_executing(self):
        worker, issue, mission = self.world()

        async def cancel():
            task = asyncio.create_task(worker.run(mission))
            while not task.done():
                await asyncio.sleep(.25)
                m = worker.db.report()["mission"]
                if m["state"] == "executing":
                    worker.db.command(("operator", "operator"), uuid4(), "cancel",
                                      Change(version=m["version"]), mission)
                    break
            await task

        asyncio.run(cancel())
        report = worker.db.report()
        self.assertEqual(report["mission"]["state"], "cancelled", [e["reason"] for e in report["events"]])
        frame = live_frame(worker, worker.db.instance.hex)
        self.assertIn("canceled", [e["type"] for e in frame["recording"]["events"]])
        self.assertEqual(sum(r["type"] == "cancel_sent" for r in worker.rows), 1)
        self.assertEqual(sum(r["type"] == "published" for r in worker.rows), 1)

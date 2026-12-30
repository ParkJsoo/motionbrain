"""Gazebo integration is opt-in. The tests own their disposable DB volume."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from uuid import uuid4

from fastapi import HTTPException

from .production import Change, ProductionDB, Register, Start
from .production_worker import Worker, verify


@unittest.skipUnless(os.getenv("CELL_GAZEBO_TEST") == "1", "requires local visual tools image")
class Factory(unittest.TestCase):
    def setUp(self):
        root = Path(tempfile.mkdtemp(dir=".local", prefix="production-test-")) / "world"
        self.world = ProductionDB(root)
        self.addCleanup(self.world.compose, "down", "-v")
        self.db = self.enterContext(self.world.open())
        self.worker = Worker(self.db)
        self.base = dict(run=self.db.run, epoch=self.db.instance, code="PAIR")
        self.issue(Register(action="register", recipe="paired", priority=1, **self.base))

    def issue(self, body):
        return self.db.command(("operator", "operator"), uuid4(), body)

    def take(self):
        self.issue(Start(action="start", cursor=self.db.snapshot()["cursor"], **self.base))
        return self.db.take()

    def test_paired(self):
        for arm, status in [("arm_a","queued"), ("arm_b","completed")]:
            ticket = self.take()
            self.assertEqual(ticket["arm"], arm)
            self.worker.execute(ticket)
            report = self.db.snapshot()
            self.assertEqual(report["orders"][0]["status"], status, [e["reason"] for e in report["events"]])
            self.assertEqual(report["events"][-1]["detail"]["commands"], 3)
            out = self.db.root / ("operation-" + ticket["job"].hex)
            data = json.loads((out / "report.json").read_text())
            self.assertEqual({a for f in data["frames"] for a in f["commands"]}, {arm})
            with self.assertRaises(HTTPException):
                verify(out, {**ticket, "generation": ticket["generation"]+1})
            with self.assertRaises(HTTPException):
                self.worker.run_child({**ticket, "job": uuid4()})

    def test_cancel_after_first_grant(self):
        ticket = self.take()
        original = self.worker.permit

        def cancel(*args):
            original(*args)
            self.issue(Change(action="cancel", version=4, **self.base))

        self.worker.permit = cancel
        self.worker.execute(ticket)
        report = self.db.snapshot()
        self.assertEqual(report["events"][-1]["reason"], "cancel_after_dispatch")
        self.assertEqual(report["orders"][0]["status"], "unresolved")
        self.assertIsNone(report["steps"][0]["released_at"])
        self.assertEqual([e["reason"] for e in report["events"] if e["reason"].endswith("_granted")],
                         ["prepare_granted"])
        self.assertIsNone(self.db.take())

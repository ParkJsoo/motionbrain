"""Disposable PostgreSQL workcell. Never connect to a shared operations instance."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Timer
import time
import unittest
from unittest.mock import patch

import psycopg
from uuid import uuid4

from fastapi import HTTPException
from fastapi.testclient import TestClient

from .production_worker import Worker
from .production import Production, ProductionDB, production_app


def evidence(ticket):
    return dict(**{**ticket, "job": str(ticket["job"])}, verified=True, commands=3, duration_ms=2300)


class Orders(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        cls.world = ProductionDB(Path(temp.name) / "cell")
        cls.addClassCleanup(cls.world.compose, "down", "-v")
        cls.db = cls.enterClassContext(cls.world.open())
        cls.users = json.loads((cls.world.root / "actors.json").read_text())

    def setUp(self):
        self.bind(self.db)
        self.addCleanup(self.clear)

    def bind(self, db):
        self.ledger = db
        self.api = TestClient(production_app(db, lambda _: True))
        self.base = dict(run=str(db.run), epoch=str(db.instance))

    def headers(self, role, key=None):
        return {"Authorization": "Bearer " + self.users[role]["token"], "Idempotency-Key": str(key or uuid4())}

    def post(self, action="register", code="A", role="operator", key=None, **data):
        if action == "register":
            data = {"recipe": "standard", "priority": 0, **data}
        if action == "start":
            data.setdefault("cursor", self.ledger.snapshot()["cursor"])
        return self.api.post("/v1/production", headers=self.headers(role, key),
                             json={**self.base, "code": code, "action": action, **data})

    def ok(self, *args, **kwargs):
        result = self.post(*args, **kwargs)
        self.assertEqual(result.status_code, 200, result.text)
        return result.json()

    def clear(self):
        for order in self.ledger.snapshot()["orders"]:
            if order["status"] in ("queued", "assigned"):
                self.ok("cancel", order["code"], version=order["version"])
            if order["status"] == "unresolved":
                self.ok("abort", order["code"], role="admin", version=order["version"])

    def test_partial_child_line_does_not_block_shutdown(self):
        self.ok(code="PARTIAL")
        self.ok("start", "PARTIAL")
        ticket = self.ledger.take()
        worker = Worker(self.ledger)
        spawn = subprocess.Popen

        def partial(_args, **options):
            return spawn([sys.executable, "-c", "import os,time; os.write(1,b'PER'); time.sleep(4)"], **options)

        timer = Timer(.4, worker.stop.set)
        start = time.monotonic()
        timer.start()
        with patch("subprocess.Popen", partial):
            worker.execute(ticket)
        timer.cancel()
        self.assertLess(time.monotonic() - start, 3)
        self.assertIsNone(self.ledger.take())
        self.assertTrue(any(o["code"] == "PARTIAL" and o["status"] == "unresolved"
                            for o in self.ledger.snapshot()["orders"]))

    def test_authority(self):
        self.assertEqual(self.api.get("/v1/production").status_code, 401)
        self.assertEqual(self.api.get("/v1/production", headers=self.headers("viewer")).status_code, 200)
        self.assertEqual(self.post(role="viewer").status_code, 403)
        self.assertEqual(self.post(role="gateway").status_code, 401)
        for bad in [dict(arm="arm_a"), dict(priority=True), dict(recipe="other"), dict(code="../")]:
            self.assertEqual(self.post(**bad).status_code, 422)
        self.assertEqual(self.post(epoch=str(uuid4())).status_code, 409)

    def test_unverified_result_cannot_release_or_advance(self):
        for i, result in enumerate([False, {"verified": False}, None, {"verified": True}]):
            code = f"BAD-{i}"
            self.ok(code=code, recipe="paired")
            self.ok("start", code)
            ticket = self.ledger.take()
            receipt = self.ledger.finish(ticket, result, reason="step_verified")
            self.assertEqual(receipt["status"], "unresolved")
            active = next(o for o in self.ledger.snapshot()["orders"] if o["code"] == code)
            self.assertEqual((active["step"], active["job_id"]), (1, ticket["job"]))
            self.assertIsNone(self.ledger.take())
            self.ok("abort", code, version=receipt["version"], role="admin")

    def test_scheduler_and_predecessor(self):
        self.ok(code="FIRST")
        self.ok(code="PAIR", recipe="paired", priority=1)
        self.ok(code="SECOND")
        self.assertEqual(self.post("start", "FIRST").status_code, 409)
        for step, arm in enumerate(("arm_a","arm_b"), 1):
            offer = self.ledger.snapshot()["offer"]
            self.assertEqual((offer["code"],offer["step"],offer["arm"]), ("PAIR",step,arm))
            self.ok("start", "PAIR")
            ticket = self.ledger.take()
            with self.assertRaises(HTTPException):
                self.ledger.finish({**ticket, "generation": ticket["generation"] + 1}, {})
            self.ledger.finish(ticket, evidence(ticket))
            with self.assertRaises(HTTPException):
                self.ledger.finish(ticket, {})
        self.assertEqual(self.ledger.snapshot()["offer"]["code"], "FIRST")
        jobs = [s for s in self.ledger.snapshot()["steps"] if s["code"] == "PAIR"]
        self.assertEqual([s["state"] for s in jobs], ["succeeded"]*2)
        self.assertNotEqual(jobs[0]["job_id"], jobs[1]["job_id"])

    def test_duplicate_registration_and_dispatch_race(self):
        for i in range(3):
            code, key = f"RACE-{i}", uuid4()
            with ThreadPoolExecutor(5) as pool:
                receipts = list(pool.map(lambda _: self.ok(code=code, key=key), range(5)))
                self.assertEqual(receipts, [receipts[0]] * 5)
                self.assertEqual(self.post(code=code).status_code, 409)
                self.assertEqual(self.post(code=code, key=key, priority=1).status_code, 409)
                cursor = receipts[0]["cursor"]
                replies = list(pool.map(lambda _: self.post("start", code, cursor=cursor), range(5)))
                self.assertEqual(sorted(r.status_code for r in replies), [200,409,409,409,409])
                tickets = list(pool.map(lambda _: self.ledger.take(), range(5)))
                self.assertEqual(sum(t is not None for t in tickets), 1)
                ticket = next(t for t in tickets if t)
                self.ledger.finish(ticket, evidence(ticket))
                self.assertEqual(self.ok(code=code, key=key), receipts[0])

    def test_cancel_and_finish_race(self):
        for i in range(3):
            code = f"CANCEL-{i}"
            self.ok(code=code)
            self.ok("start", code)
            ticket = self.ledger.take()
            with ThreadPoolExecutor(2) as pool:
                cancel = pool.submit(self.post, "cancel", code, version=3)
                finish = pool.submit(self.ledger.finish, ticket, evidence(ticket))
            status = finish.result()["status"]
            self.assertIn((cancel.result().status_code,status), [(409,"completed"),(200,"unresolved")])
            if status == "unresolved":
                self.ok("abort", code, role="admin", version=5)

    def test_before_after_dispatch_restart(self):
        for i in range(6):
            code = f"LOST-{i}"
            self.ok(code=code)
            self.ok("start", code)
            old = self.ledger
            ticket = old.take() if i % 2 else None
            db = Production(old.root, old.port, old.run)
            db.start()
            self.bind(db)
            with self.assertRaises(HTTPException):
                old.take()
            if ticket:
                with self.assertRaises(HTTPException):
                    old.finish(ticket, {})
            self.assertIsNone(db.take())
            self.assertEqual(self.post("start", code).status_code, 409)
            last = db.snapshot()["events"][-1]
            self.assertEqual(last["status"], "unresolved")
            self.assertEqual(self.post("abort", code, version=last["version"]).status_code, 403)
            self.ok("abort", code, role="admin", version=last["version"])
        self.db.start()
        self.bind(self.db)

    def test_cancel_before_and_after(self):
        self.ok(code="PRE")
        self.ok("start", "PRE")
        self.ok("cancel", "PRE", version=2)
        self.assertIsNone(self.ledger.take())
        self.ok(code="POST")
        self.ok("start", "POST")
        ticket = self.ledger.take()
        self.ok("cancel", "POST", version=3)
        receipt = self.ledger.finish(ticket, evidence(ticket))
        self.assertEqual(receipt["status"], "unresolved")
        self.assertEqual(self.post("start", "POST").status_code, 409)
        self.assertEqual(self.post("abort", "POST", version=3, role="admin").status_code, 409)

    def test_lost_commit_replies_do_not_reissue_or_retire_supervisor(self):
        for name, expected in [("take", "unresolved"), ("finish", "completed")]:
            for i in range(3):
                code = f"ACK-{name.upper()}-{i}"
                self.ok(code=code)
                self.ok("start", code)
                worker = Worker(self.ledger)
                original = getattr(self.ledger, name)

                def lost(*args):
                    original(*args)
                    raise psycopg.OperationalError("lost commit response")

                with patch.object(self.ledger, name, side_effect=lost), \
                        patch.object(worker, "run_child", side_effect=evidence) as child, \
                        patch.object(worker.stop, "wait", side_effect=[False, True]) as wait:
                    # Stop after the second pass (reconciliation followed by a normal poll).
                    with patch.object(worker.stop, "is_set", side_effect=lambda: wait.call_count >= 2):
                        worker.supervise()
                    self.assertEqual(wait.call_count, 2)
                    self.assertEqual(child.call_count, int(name == "finish"))
                order = next(o for o in self.ledger.snapshot()["orders"] if o["code"] == code)
                self.assertEqual(order["status"], expected)
                if expected == "unresolved":
                    self.ok("abort", code, role="admin", version=order["version"])

    def test_database_outage(self):
        for i in range(3):
            code = f"DB-{i}"
            self.ok(code=code)
            self.ok("start", code)
            ticket = self.ledger.take()
            self.world.compose("stop", "db")
            try:
                self.assertEqual(self.post(code="OFFLINE").status_code, 503)
            finally:
                self.world.compose("up", "-d", "--wait", "db")
                self.ledger.port = int(self.world.compose("port", "db", "5432").rsplit(":", 1)[1])
            self.ledger.start()
            self.assertIsNone(self.ledger.take())
            with self.assertRaises(HTTPException):
                self.ledger.finish(ticket, {})
            self.ok("abort", code, role="admin", version=4)

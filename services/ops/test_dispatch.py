"""Integration tests against a fresh, disposable PostgreSQL project."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import tempfile
import shutil
import unittest
from uuid import uuid4

from fastapi import HTTPException
from fastapi.testclient import TestClient

from .dispatch import Ledger, app_for
from .office_db import OfficeDB


class Dispatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.world = OfficeDB(Path(tmp.name) / "office")
        cls.addClassCleanup(cls.world.compose, "down", "-v")
        cls.db = cls.enterClassContext(cls.world.open())
        cls.users = json.loads((cls.db.root / "actors.json").read_text())

    def setUp(self):
        self.ledger = Ledger(self.db.root, self.db.port, uuid4())
        self.ledger.start()
        self.api = TestClient(app_for(self.ledger))
        self.url = "/v1/fleet/missions"
        self.body = dict(run_id=str(self.ledger.run), scenario_id="office_delivery")

    def post(self, role="operator", key=None, body=None, suffix=""):
        return self.api.post(self.url + suffix, json=self.body if body is None else body, headers={
            "Authorization": "Bearer " + self.users[role]["token"], "Idempotency-Key": str(key or uuid4())})

    def test_copied_world_cannot_start(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp) / "copy"
            shutil.copytree(self.db.root, target)
            with self.assertRaisesRegex(ValueError, "copied"):
                OfficeDB(target)

    def test_ambiguous_credentials(self):
        path = self.db.root / "actors.json"
        saved = path.read_bytes()
        try:
            accounts = json.loads(saved)
            accounts["admin"]["token"] = accounts["viewer"]["token"]
            path.write_text(json.dumps(accounts))
            self.assertEqual(self.post("viewer").status_code, 503)
            self.assertIsNone(self.ledger.report()["mission"])
        finally:
            path.write_bytes(saved)

    def test_roles_and_schema(self):
        self.assertEqual(self.post("viewer").status_code, 403)
        self.assertEqual(self.post("gateway").status_code, 401)
        self.assertEqual(self.post(body={**self.body, "topic": "other"}).status_code, 422)
        self.assertEqual(self.post(body={**self.body, "run_id": str(uuid4())}).status_code, 409)
        self.assertIsNone(self.ledger.report()["mission"])

    def test_race_lost_receipt_and_conflict(self):
        key = uuid4()
        with ThreadPoolExecutor(6) as pool:
            replies = list(pool.map(lambda _: self.post(key=key), range(6)))
        self.assertTrue(all(r.status_code == 200 and r.json() == replies[0].json() for r in replies))
        self.assertEqual(self.post("admin", key).status_code, 409)
        self.assertEqual(self.post(key=key, body={**self.body, "scenario_id": "office_patrol"}).status_code, 409)
        self.assertEqual(self.post().status_code, 409)
        mission = self.ledger.report()["mission"]["mission_id"]

        def claim(_):
            try:
                return self.ledger.claim(mission, "a"*64)["request_id"]
            except HTTPException:
                return None

        with ThreadPoolExecutor(6) as pool:
            issued = list(pool.map(claim, range(6)))
        self.assertEqual(sum(bool(i) for i in issued), 1)
        self.assertEqual(self.post(key=key).json(), replies[0].json())
        replacement = Ledger(self.db.root, self.db.port, self.ledger.run)
        replacement.start()
        self.assertIsNone(claim(None))
        with self.assertRaises(HTTPException):
            replacement.claim(mission, "a"*64)
        report = replacement.report()
        self.assertEqual([v["state"] for v in report["events"]], ["queued", "dispatching", "unresolved"])
        self.api = TestClient(app_for(replacement))
        url = f"/{mission}/resolve"
        body = {"version": 3, "reason": "outcome_unknown"}
        self.assertEqual(self.post(suffix=url, body=body).status_code, 403)
        self.assertEqual(self.post("admin", suffix=url, body=body).json()["state"], "aborted")

    def test_cancel_before_send(self):
        self.post()
        mission = self.ledger.report()["mission"]["mission_id"]
        url = f"/{mission}/cancel"
        self.assertEqual(self.post(suffix=url, body={"version": 2}).status_code, 409)
        key = uuid4()
        for _ in range(2):
            self.assertEqual(self.post(key=key, suffix=url, body={"version": 1}).json()["state"], "cancelled")
        with self.assertRaises(HTTPException):
            self.ledger.claim(mission, "a"*64)

    def test_claim_needs_map_hash(self):
        self.post()
        mission = self.ledger.report()["mission"]["mission_id"]
        for digest in (None, "", "a"*63, "z"*64):
            with self.assertRaises(HTTPException):
                self.ledger.claim(mission, digest)
        row = self.ledger.report()["mission"]
        self.assertEqual((row["state"], row["version"], row["request_id"]), ("queued", 1, None))
        self.assertEqual(self.ledger.claim(mission, "a"*64)["state"], "dispatching")

    def test_cancel_after_claim_is_pending(self):
        self.post()
        mission = self.ledger.report()["mission"]["mission_id"]
        self.ledger.claim(mission, "a"*64)
        row = self.post(suffix=f"/{mission}/cancel", body={"version": 2}).json()
        self.assertEqual(row["state"], "cancel_pending")
        self.assertEqual(self.post().status_code, 409)

    def test_storage_unavailable(self):
        self.world.compose("stop", "db")
        try:
            self.assertEqual(self.post().status_code, 503)
        finally:
            self.world.compose("up", "-d", "--wait", "db")
            self.db.port = self.ledger.port = int(self.world.compose("port", "db", "5432").rsplit(":", 1)[1])
        self.assertIsNone(self.ledger.report()["mission"])

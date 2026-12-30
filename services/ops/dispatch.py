"""One isolated Office mission. Only the in-process bridge can consume a send right."""
from contextlib import contextmanager
import hmac
import json
import re
from pathlib import Path
from typing import Literal
from uuid import UUID, uuid4

from fastapi import FastAPI, HTTPException, Request
from fastapi.responses import JSONResponse
from fastapi.exceptions import RequestValidationError
import psycopg
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb
from pydantic import BaseModel, ConfigDict, PositiveInt


class Register(BaseModel):
    model_config = ConfigDict(extra="forbid")
    run_id: UUID
    scenario_id: Literal["office_delivery", "office_patrol"]


class Change(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    version: PositiveInt


class Resolve(Change):
    reason: Literal["shutdown_verified", "outcome_unknown"]


def require(ok, detail="conflict", status=409):
    if not ok:
        raise HTTPException(status, detail)


class LocalLedger:
    def __init__(self, root: Path, port: int, run: UUID):
        self.root, self.port, self.run = root, port, run
        self.instance, self.bridge = uuid4(), uuid4()

    @contextmanager
    def connect(self):
        with psycopg.connect(host="127.0.0.1", port=self.port, dbname="motionbrain",
                             user="ops_writer", password=(self.root / "app_password").read_text().strip(),
                             row_factory=dict_row, connect_timeout=2,
                             options="-c search_path=ops -c statement_timeout=2000 -c lock_timeout=1500") as db:
            yield db


class Ledger(LocalLedger):
    def start(self):
        with self.connect() as db:
            db.execute("""INSERT INTO fleet_runs(run_id,instance,bridge) VALUES (%s,%s,%s)
                          ON CONFLICT(run_id) DO UPDATE SET instance=excluded.instance,bridge=excluded.bridge""",
                       (self.run, self.instance, self.bridge))
            old = self.current(db)
            if old and old["state"] in ("queued", "dispatching", "accepted", "executing", "cancel_pending"):
                self.transition(db, old, "held" if old["state"] == "queued" else "unresolved",
                                "api_restarted")

    def current(self, db):
        return db.execute("SELECT * FROM missions WHERE run_id=%s", (self.run,)).fetchone()

    @contextmanager
    def locked(self):
        with self.connect() as db:
            run = db.execute("SELECT * FROM fleet_runs WHERE run_id=%s FOR UPDATE", (self.run,)).fetchone()
            require(run and run["instance"] == self.instance and run["bridge"] == self.bridge, "retired")
            yield db, self.current(db)

    @staticmethod
    def event(db, m, actor, reason, evidence):
        db.execute("""INSERT INTO fleet_events(mission_id,version,actor,state,reason,evidence)
                      VALUES (%s,%s,%s,%s,%s,%s)""",
                   (m["mission_id"], m["version"], actor, m["state"], reason, Jsonb(evidence)))

    def transition(self, db, m, state, reason, actor="bridge", evidence=None, **fields):
        row = db.execute("""UPDATE missions SET state=%s,version=version+1,
                            request_id=coalesce(request_id,%s), booking_id=coalesce(booking_id,%s),
                            robot=coalesce(robot,%s), cancel_id=coalesce(cancel_id,%s)
                            WHERE mission_id=%s AND version=%s RETURNING *""",
                         (state, fields.get("request_id"), fields.get("booking_id"),
                          fields.get("robot"), fields.get("cancel_id"), m["mission_id"], m["version"])).fetchone()
        require(row)
        self.event(db, row, actor, reason, {**fields, **(evidence or {})})
        return row

    def command(self, user, key, action, body, mission=None):
        actor, role = user
        require(role == "admin" or (role == "operator" and action != "resolve"), "forbidden", 403)
        values = body.model_dump(mode="json")
        if mission:
            values["mission_id"] = str(mission)
        with self.locked() as (db, m):
            existing = db.execute("SELECT * FROM fleet_requests WHERE request_key=%s", (key,)).fetchone()
            if existing:
                require((existing["actor"], existing["action"], existing["body"]) ==
                        (actor, action, values), "key_conflict")
                return existing["receipt"]
            if action == "register":
                require(body.run_id == self.run and m is None, "run_closed")
                row = db.execute("""INSERT INTO missions(mission_id,run_id,scenario_id,state)
                                    VALUES (%s,%s,%s,'queued') RETURNING *""",
                                 (uuid4(), self.run, body.scenario_id)).fetchone()
                self.event(db, row, actor, "registered", values)
            else:
                require(m and m["mission_id"] == mission and m["version"] == body.version, "stale_version")
                if action == "cancel":
                    require(m["state"] in ("queued", "dispatching", "accepted", "executing"))
                    target = "cancelled" if m["state"] == "queued" else "cancel_pending"
                    row = self.transition(db, m, target, "cancel_requested", actor)
                else:
                    require(action == "resolve" and m["state"] in ("unresolved", "held"))
                    row = self.transition(db, m, "aborted", body.reason, actor)
            receipt = dict(mission_id=str(row["mission_id"]), version=row["version"], state=row["state"])
            db.execute("""INSERT INTO fleet_requests(request_key,actor,action,body,receipt,mission_id)
                          VALUES (%s,%s,%s,%s,%s,%s)""",
                       (key, actor, action, Jsonb(values), Jsonb(receipt), row["mission_id"]))
            return receipt

    def claim(self, mission, map_hash):
        require(isinstance(map_hash, str) and re.fullmatch("[a-f0-9]{64}", map_hash), "invalid_map")
        # A successful return crosses the transaction's commit boundary.
        with self.locked() as (db, m):
            require(m and m["mission_id"] == mission and m["state"] == "queued" and not m["request_id"])
            db.execute("UPDATE fleet_runs SET map_hash=%s WHERE run_id=%s", (map_hash, self.run))
            request_id = m["scenario_id"].removeprefix("office_") + "_" + str(uuid4())
            return self.transition(db, m, "dispatching", "send_consumed", request_id=request_id,
                                   evidence={"bridge": str(self.bridge), "map_hash": map_hash})

    def report(self):
        with self.locked() as (db, m):
            events = [] if not m else db.execute("""SELECT version,state,reason,recorded_at,actor,evidence
                FROM fleet_events WHERE mission_id=%s ORDER BY version""", (m["mission_id"],)).fetchall()
            return dict(run_id=str(self.run), mission=m, events=events)


def local_app(ledger: LocalLedger):
    app = FastAPI(openapi_url=None, docs_url=None, redoc_url=None)

    @app.middleware("http")
    async def bounded(request, call_next):
        if request.method == "POST":
            sizes = request.headers.getlist("content-length")
            if (len(sizes) != 1 or not sizes[0].isascii() or not sizes[0].isdigit()
                    or len(sizes[0]) > 5 or int(sizes[0]) > 16384 or "transfer-encoding" in request.headers):
                return JSONResponse({"detail": "invalid_length"}, 413)
        response = await call_next(request)
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.exception_handler(psycopg.Error)
    async def unavailable(request, exc):
        return JSONResponse({"detail": "storage_unavailable"}, 503)

    @app.exception_handler(RequestValidationError)
    async def invalid(request, exc):
        return JSONResponse({"detail": "invalid_request"}, 422)

    def identity(req):
        auth = req.headers.getlist("authorization")
        require(len(auth) == 1 and auth[0].isascii(), "unauthorized", 401)
        try:
            accounts = json.loads((ledger.root / "actors.json").read_text())
            tokens = {}
            for name, account in accounts.items():
                role, token = account["role"], account["token"]
                require(name == role and role in ("viewer", "operator", "admin", "gateway")
                        and isinstance(token, str) and re.fullmatch("[0-9a-f]{64}", token)
                        and token not in tokens, "invalid_accounts", 503)
                tokens[token] = (name, role)
        except (OSError, TypeError, KeyError, ValueError, AttributeError):
            raise HTTPException(503, "invalid_accounts") from None
        for token, user in tokens.items():
            if user[1] != "gateway" and hmac.compare_digest(auth[0], "Bearer " + token):
                return user
        raise HTTPException(401, "unauthorized")

    def request_key(req):
        keys = req.headers.getlist("idempotency-key")
        require(len(keys) == 1, "invalid_key", 400)
        try:
            key = UUID(keys[0])
        except ValueError:
            raise HTTPException(400, "invalid_key") from None
        return key

    @app.get("/v1/me")
    def me(request: Request):
        actor, role = identity(request)
        return dict(actor=actor, role=role)

    return app, identity, request_key


def app_for(ledger: Ledger):
    app, identity, request_key = local_app(ledger)

    def write(req, action, body, mission=None):
        return ledger.command(identity(req), request_key(req), action, body, mission)

    @app.get("/v1/fleet/missions")
    def missions(request: Request):
        identity(request)
        return ledger.report()

    @app.post("/v1/fleet/missions")
    def register(request: Request, body: Register):
        return write(request, "register", body)

    @app.post("/v1/fleet/missions/{mission}/cancel")
    def cancel(request: Request, mission: UUID, body: Change):
        return write(request, "cancel", body, mission)

    @app.post("/v1/fleet/missions/{mission}/resolve")
    def resolve(request: Request, mission: UUID, body: Resolve):
        return write(request, "resolve", body, mission)

    return app

"""One simulated inspection resource, ordered operations and durable dispatch rights."""
from contextlib import contextmanager
from typing import Annotated, Literal
from uuid import UUID, uuid4

from fastapi import Request
from psycopg.types.json import Jsonb
from pydantic import BaseModel, ConfigDict, Field, StrictInt

from .dispatch import LocalLedger, local_app, require
from .office_db import LocalDB


class Command(BaseModel):
    model_config = ConfigDict(extra="forbid")
    run: UUID
    epoch: UUID
    code: str = Field(pattern=r"^[A-Z0-9][A-Z0-9-]{0,23}$")


class Register(Command):
    action: Literal["register"]
    recipe: Literal["standard", "paired"]
    priority: StrictInt = Field(ge=0, le=1)


class Start(Command):
    action: Literal["start"]
    cursor: StrictInt = Field(ge=0)


class Change(Command):
    action: Literal["cancel", "abort"]
    version: StrictInt = Field(gt=0)


Body = Annotated[Register | Start | Change, Field(discriminator="action")]
RECIPES = {"standard": (None,), "paired": ("arm_a", "arm_b")}
ACTIVE = ("assigned", "running", "cancelling", "unresolved")
VIEW = """SELECT o.*, s.required_arm, s.arm, s.job_id, s.generation, s.consumed_at
          FROM production_orders o JOIN production_steps s USING(code,step)"""
QUEUE = " ORDER BY priority DESC,position"


class Production(LocalLedger):
    def start(self):
        with self.connect() as db:
            db.execute("""INSERT INTO cell_site(run_id,epoch) VALUES (%s,%s)
                ON CONFLICT(run_id) DO UPDATE SET epoch=excluded.epoch""", (self.run, self.instance))
            order = self.active(db)
            if order and order["status"] != "unresolved":
                self.event(db, order, "unresolved", "api_restarted")

    @contextmanager
    def locked(self):
        with self.connect() as db:
            site = db.execute("SELECT * FROM cell_site FOR UPDATE").fetchone()
            require(site and site["run_id"] == self.run and site["epoch"] == self.instance, "retired")
            yield db, site["cursor"]

    @staticmethod
    def active(db):
        return db.execute(VIEW + " WHERE status = ANY(%s)", (list(ACTIVE),)).fetchone()

    @staticmethod
    def offer(db):
        order = db.execute(VIEW + " WHERE status='queued'" + QUEUE + " LIMIT 1").fetchone()
        if not order:
            return None
        # Eligible devices tie-break by least assignments, then stable arm ID.
        arm = order["required_arm"]
        if not arm:
            arm = db.execute("""SELECT d.id FROM devices d LEFT JOIN jobs j ON j.device_id=d.id
                WHERE d.id IN ('arm_a','arm_b') AND d.source='simulation'
                GROUP BY d.id ORDER BY count(j.id),d.id LIMIT 1""").fetchone()["id"]
        return dict(code=order["code"], arm=arm, step=order["step"],
                    rule="fixture" if order["required_arm"] else "least_assigned")

    @staticmethod
    def event(db, row, status, reason, actor="supervisor", detail=None):
        code, step, job = row["code"], row["step"], row["job_id"]
        advance = status == "queued" and row["status"] == "running"
        order = db.execute("""UPDATE production_orders SET status=%s,version=version+1,step=step+%s
            WHERE code=%s AND version=%s RETURNING version""",
            (status, int(advance), code, row["version"])).fetchone()
        require(order)
        cursor = db.execute("UPDATE cell_site SET cursor=cursor+1 RETURNING cursor").fetchone()["cursor"]
        evidence = Jsonb(detail or {})
        db.execute("""INSERT INTO production_events(cursor,code,version,step,job_id,actor,status,reason,detail)
            VALUES (%s,%s,%s,%s,%s,%s,%s,%s,%s)""",
            (cursor, code, order["version"], step, job, actor, status, reason, evidence))
        if job:
            final = status not in ACTIVE
            state = {"assigned": "assigned", "running": "running", "cancelling": "running",
                     "unresolved": "unresolved", "cancelled": "not_started", "aborted": "aborted",
                     "completed": "succeeded", "queued": "succeeded"}[status]
            if final:
                db.execute("UPDATE production_steps SET released_at=clock_timestamp() WHERE job_id=%s", (job,))
            version = db.execute("""UPDATE jobs SET state=%s,version=version+1,updated_at=clock_timestamp()
                WHERE id=%s RETURNING version""", (state, job)).fetchone()["version"]
            if reason == "dispatch_consumed":
                db.execute("UPDATE attempts SET started_at=clock_timestamp() WHERE job_id=%s", (job,))
            if final:
                db.execute("""UPDATE attempts SET ended_at=clock_timestamp(),outcome=%s,reason=%s
                            WHERE job_id=%s""", (state, reason, job))
            db.execute("""INSERT INTO events(actor,actor_role,kind,device_id,job_id,attempt,version,state,payload)
                VALUES (%s,%s,%s,%s,%s,1,%s,%s,%s)""",
                (actor, actor, reason, row["arm"], job, version, state, evidence))
        return dict(code=code, version=order["version"], status=status, cursor=cursor)

    def apply(self, db, cursor, actor, body, idle):
        if body.action == "register":
            require(db.execute("SELECT count(*) AS n FROM production_orders").fetchone()["n"] < 50, "batch_full")
            require(db.execute("""INSERT INTO production_orders(code,recipe,priority)
                VALUES (%s,%s,%s) ON CONFLICT DO NOTHING RETURNING code""",
                (body.code, body.recipe, body.priority)).fetchone(), "duplicate_order")
            for i, arm in enumerate(RECIPES[body.recipe], 1):
                db.execute("INSERT INTO production_steps(code,step,required_arm) VALUES (%s,%s,%s)",
                           (body.code, i, arm))
            row = db.execute(VIEW + " WHERE code=%s", (body.code,)).fetchone()
            return self.event(db, row, "queued", "registered", actor)

        row = db.execute(VIEW + " WHERE code=%s", (body.code,)).fetchone()
        require(row, "unknown_order")
        if body.action == "start":
            require(cursor == body.cursor and not self.active(db), "stale_or_occupied")
            offer = self.offer(db)
            require(offer and offer["code"] == body.code and not row["job_id"], "not_next")
            job = uuid4()
            db.execute("""INSERT INTO jobs(id,title,device_id,state,attempt) VALUES (%s,%s,%s,'assigned',1)""",
                       (job, f"{body.code} / {row['step']}", offer["arm"]))
            db.execute("INSERT INTO attempts(job_id,number,assigned_by) VALUES (%s,1,%s)", (job, actor))
            db.execute("UPDATE production_steps SET job_id=%s,arm=%s WHERE generation=%s",
                       (job, offer["arm"], row["generation"]))
            row.update(job_id=job, arm=offer["arm"])
            return self.event(db, row, "assigned", offer["rule"], actor)
        require(row["version"] == body.version, "stale_version")
        if body.action == "cancel":
            require(row["status"] in ("queued", "assigned", "running"), "not_cancellable")
            target = "cancelling" if row["status"] == "running" else "cancelled"
            return self.event(db, row, target, "cancel_requested", actor)
        require(row["status"] == "unresolved" and idle(row["job_id"]), "still_occupied")
        return self.event(db, row, "aborted", "operator_closed_unknown", actor)

    def command(self, user, key, body, idle=lambda job: False):
        actor, role = user
        require(role == "admin" or (role == "operator" and body.action != "abort"), "forbidden", 403)
        values = body.model_dump(mode="json")
        with self.locked() as (db, cursor):
            old = db.execute("SELECT * FROM production_requests WHERE key=%s", (key,)).fetchone()
            if old:
                require((old["actor"], old["body"]) == (actor, values), "key_conflict")
                return old["receipt"]
            require(body.run == self.run and body.epoch == self.instance, "generation_changed")
            receipt = self.apply(db, cursor, actor, body, idle)
            db.execute("INSERT INTO production_requests VALUES (%s,%s,%s,%s)",
                       (key, actor, Jsonb(values), Jsonb(receipt)))
            return receipt

    def take(self):
        # Return only after committing consumption. Polling cannot take a running step.
        with self.locked() as (db, _):
            row = self.active(db)
            if not row or row["status"] != "assigned":
                return None
            require(db.execute("""UPDATE production_steps SET consumed_at=clock_timestamp()
                WHERE job_id=%s AND consumed_at IS NULL AND released_at IS NULL RETURNING arm""",
                (row["job_id"],)).fetchone(), "already_consumed")
            self.event(db, row, "running", "dispatch_consumed")
            return dict(job=row["job_id"], arm=row["arm"], generation=row["generation"])

    @contextmanager
    def guard(self, ticket):
        with self.locked() as (db, _):
            row = self.active(db)
            require(row and (row["job_id"], row["generation"], row["arm"]) ==
                    (ticket["job"], ticket["generation"], ticket["arm"]), "lease_changed")
            yield db, row

    def finish(self, ticket, result=None, reason="execution_interrupted"):
        with self.guard(ticket) as (db, row):
            require(row["status"] in ("running","cancelling"), "already_finished")
            if row["status"] == "cancelling":
                return self.event(db, row, "unresolved", "cancel_after_dispatch")
            if result is None:
                failures = {"execution_interrupted", "storage_interrupted", "invalid_report", "process_failed"}
                return self.event(db, row, "unresolved", reason if reason in failures else "execution_interrupted")
            if not (isinstance(result, dict) and result.get("verified") is True
                    and result.get("job") == str(ticket["job"]) and result.get("arm") == ticket["arm"]
                    and type(result.get("generation")) is int and result["generation"] == ticket["generation"]
                    and result.get("commands") == 3 and type(result.get("duration_ms")) is int
                    and 480 <= result["duration_ms"] < 20000):
                return self.event(db, row, "unresolved", "invalid_report")
            more = row["step"] < len(RECIPES[row["recipe"]])
            return self.event(db, row, "queued" if more else "completed",
                              "step_verified" if more else "return_verified", detail=result)

    def snapshot(self):
        with self.locked() as (db, cursor):
            return dict(run=self.run, epoch=self.instance, cursor=cursor, offer=self.offer(db),
                        orders=db.execute(VIEW + QUEUE).fetchall(),
                        steps=db.execute("""SELECT s.*, j.state FROM production_steps s
                            LEFT JOIN jobs j ON s.job_id=j.id ORDER BY code,step""").fetchall(),
                        events=db.execute("SELECT * FROM production_events ORDER BY cursor").fetchall())


class ProductionDB(LocalDB):
    marker = "production"
    project = "mb-production-"
    overlay = "production-compose.yaml"
    ledger_type = Production
    exists_query = "SELECT 1 FROM cell_site WHERE run_id=%s"


def production_app(ledger, idle=lambda job: False):
    app, identity, request_key = local_app(ledger)

    @app.get("/v1/production")
    def read(request: Request):
        identity(request)
        return ledger.snapshot()

    @app.post("/v1/production")
    def post(request: Request, body: Body):
        return ledger.command(identity(request), request_key(request), body, idle)

    return app

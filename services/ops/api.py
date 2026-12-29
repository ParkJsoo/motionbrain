"""Single-worker FastAPI for local operations history, without device access."""
from contextlib import asynccontextmanager, contextmanager
import hmac
import json
from pathlib import Path
import re
from typing import Annotated
from uuid import UUID, uuid4

from fastapi import Depends, FastAPI, Header, HTTPException, Query, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response
import psycopg
from psycopg.rows import dict_row
from psycopg.types.json import Jsonb

from . import analysis, history, store
from .contracts import Device, Event, Identifier, Job, SimulationRequest

SECRETS = Path('/run/secrets')
Limit = Annotated[int, Query(ge=1, le=200)]
After = Annotated[int, Query(ge=0, le=9223372036854775807)]


def credentials():
    users = json.loads((SECRETS / 'actors').read_text())
    identities = {}
    for actor, account in users.items():
        token, role = account['token'], account['role']
        if (not re.fullmatch('[A-Za-z0-9_-]{1,64}', actor) or actor == 'system'
                or role not in ('admin', 'operator', 'viewer', 'gateway') or token in identities
                or not re.fullmatch('[0-9a-f]{64}', token)):
            raise ValueError('invalid operator configuration')
        identities[token] = (actor, role)
    if not any(role == 'admin' for _, role in identities.values()):
        raise ValueError('missing administrator')
    gateways = [key for key, (_, role) in identities.items() if role == 'gateway']
    if len(gateways) > 1:
        raise ValueError('multiple simulation gateways')
    for key in gateways:
        del identities[key]
    return identities, next(iter(gateways), None)


@contextmanager
def database():
    try:
        with psycopg.connect(host='db', dbname='motionbrain', user='ops_writer',
                             password=(SECRETS / 'app_password').read_text().strip(),
                             row_factory=dict_row, connect_timeout=3,
                             options='-c search_path=ops -c statement_timeout=5000 -c lock_timeout=3000') as db:
            yield db
    except psycopg.errors.UniqueViolation as exc:
        detail = 'device_busy' if exc.diag.constraint_name == 'one_owner' else 'already_recorded'
        raise HTTPException(409, detail) from None
    except (psycopg.Error, OSError):
        raise HTTPException(503, 'storage_unavailable') from None


@asynccontextmanager
async def lifespan(app):
    app.state.users, app.state.gateway = credentials()
    app.state.instance = uuid4()
    with database() as db:
        store.require_storage(db, bool(app.state.gateway))
        store.takeover(db, app.state.instance)
    yield


app = FastAPI(title='MotionBrain Operations', version='1.0.0', lifespan=lifespan,
              docs_url=None, redoc_url=None)


@app.exception_handler(RequestValidationError)
async def invalid(request, exc):
    return JSONResponse({'detail': 'invalid_request'}, status_code=422)


@app.middleware('http')
async def bounded(request: Request, call_next):
    if request.method == 'POST':
        length = request.headers.get('content-length', '')
        if not re.fullmatch('[0-9]{1,8}', length) or 'transfer-encoding' in request.headers:
            return JSONResponse({'detail': 'length_required'}, 411)
        if int(length) > 16384:
            return JSONResponse({'detail': 'payload_too_large'}, 413)
    response = await call_next(request)
    response.headers['Cache-Control'] = 'no-store'
    return response


def identity(request: Request):
    headers = request.headers.getlist('authorization')
    if len(headers) == 1 and headers[0].isascii():
        for token, actor in request.app.state.users.items():
            if hmac.compare_digest(headers[0], 'Bearer ' + token):
                return actor
    raise HTTPException(401, 'unauthorized', headers={'WWW-Authenticate': 'Bearer'})


Actor = Annotated[tuple[str, str], Depends(identity)]


def request_key(request: Request, key: Annotated[UUID, Header(alias='Idempotency-Key')]):
    store.require(len(request.headers.getlist('idempotency-key')) == 1, 'ambiguous_key', 400)
    return key


Key = Annotated[UUID, Depends(request_key)]


def write(actor, key, body, job_id=None):
    admin_only = isinstance(body, Device) or getattr(body, 'kind', None) == 'recover'
    store.require(actor[1] == 'admin' or (actor[1] == 'operator' and not admin_only), 'forbidden', 403)
    with database() as db:
        return store.mutate(db, app.state.instance, actor, key, body, job_id, bool(app.state.gateway))


@contextmanager
def snapshot():
    # The fence and the data must come from the same snapshot, even across takeover.
    with database() as db:
        db.execute('SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY')
        store.current(db, app.state.instance)
        yield db


@app.get('/healthz')
def health():
    return {'alive': True}


@app.get('/readyz')
def ready(response: Response):
    # Keep the connection's real write mode. snapshot() forces read-only.
    with database() as db:
        db.execute('SET TRANSACTION ISOLATION LEVEL REPEATABLE READ')
        store.current(db, app.state.instance)
        features = store.features(db, bool(app.state.gateway))
    ready = features['operations'] and (not app.state.gateway or features['authenticatedSimulation'])
    if not ready:
        response.status_code = 503
    return {'ready': ready, 'hardwareAccess': False, 'features': features}


@app.get('/metrics', include_in_schema=False)
def metrics(request: Request):
    path = SECRETS / 'metrics_token'
    if not path.is_file():
        raise HTTPException(404)
    token = path.read_text().strip()
    auth = request.headers.getlist('authorization')
    if (not re.fullmatch('[a-f0-9]{64}', token) or len(auth) != 1 or not auth[0].isascii()
            or not hmac.compare_digest(auth[0], 'Bearer ' + token)):
        raise HTTPException(401)
    values = {'storage_ready': 0}
    try:
        with database() as db:
            db.execute('SET TRANSACTION ISOLATION LEVEL REPEATABLE READ')
            store.current(db, app.state.instance)
            features = store.features(db, bool(app.state.gateway))
            counts = db.execute(f"""
                SELECT count(*) FILTER (WHERE state='queued') AS queued,
                       count(*) FILTER (WHERE state='running') AS running,
                       count(*) FILTER (WHERE state='held') AS held,
                       (SELECT count(*) FROM incidents WHERE closed IS NULL) AS incidents,
                       (SELECT count(*) FROM jobs j JOIN commands c ON c.job_id=j.id
                        JOIN events e ON e.id=c.evidence AND e.attempt=j.attempt
                        LEFT JOIN events o ON o.id=c.output_event
                        WHERE j.state IN ('running','unresolved') AND {store.PENDING_COMMAND}
                       ) AS pending_commands
                FROM jobs""").fetchone()
        values.update(counts, storage_ready=int(features['authenticatedSimulation']))
    except HTTPException as exc:
        if exc.status_code != 503:
            raise
    # Missing observations remain absent during outages. Never emit IDs or payloads.
    return Response(''.join(f'# TYPE mb_ops_{k} gauge\nmb_ops_{k} {v}\n' for k, v in values.items()),
                    media_type='text/plain; version=0.0.4')


@app.get('/v1/me')
def me(actor: Actor):
    with snapshot():
        return dict(actor=actor[0], role=actor[1])


@app.post('/v1/devices')
def register(actor: Actor, key: Key, body: Device):
    return write(actor, key, body)


@app.get('/v1/devices')
def devices(actor: Actor, limit: Limit = 100, after: Identifier | None = None):
    with snapshot() as db:
        return db.execute("""SELECT d.*, j.id AS active_job, j.state
            FROM devices d LEFT JOIN jobs j ON d.id=j.device_id AND
            j.state IN ('assigned','checking','held','running','unresolved')
            WHERE d.id>%s ORDER BY d.id LIMIT %s""", (after or '', limit)).fetchall()


@app.post('/v1/jobs')
def enqueue(actor: Actor, key: Key, body: Job):
    return write(actor, key, body)


@app.get('/v1/jobs')
def jobs(actor: Actor, limit: Limit = 100, offset: Annotated[int, Query(ge=0, le=1000000)] = 0,
         device_id: Identifier | None = None):
    with snapshot() as db:
        return db.execute("""SELECT * FROM jobs WHERE (%s::text IS NULL OR device_id=%s)
            ORDER BY updated_at DESC,id LIMIT %s OFFSET %s""",
                          (device_id, device_id, limit, offset)).fetchall()


@app.get('/v1/jobs/{job_id}')
def job(actor: Actor, job_id: UUID):
    with snapshot() as db:
        row = db.execute('''SELECT j.*,d.source FROM jobs j JOIN devices d ON j.device_id=d.id
                            WHERE j.id=%s''', (job_id,)).fetchone()
        store.require(row, 'job_missing', 404)
        row['attempts'] = db.execute('SELECT * FROM attempts WHERE job_id=%s ORDER BY number',
                                     (job_id,)).fetchall()
        return row


@app.post('/v1/jobs/{job_id}/events')
def update(job_id: UUID, actor: Actor, key: Key, body: Event):
    return write(actor, key, body, job_id)


@app.get('/v1/events')
def events(actor: Actor, after: After = 0, limit: Limit = 100, job_id: UUID | None = None):
    with snapshot() as db:
        return db.execute(f"""SELECT {store.EVENT_FIELDS} FROM events
            WHERE id>%s AND (%s::uuid IS NULL OR job_id=%s) ORDER BY id LIMIT %s""",
                          (after, job_id, job_id, limit)).fetchall()


@app.get('/v1/incidents')
def incidents(actor: Actor, after: After = 0, limit: Limit = 100, open_only: bool = True):
    with snapshot() as db:
        return db.execute("""SELECT i.*,e.device_id,e.attempt,e.kind,e.payload->>'reason' AS reason,
            e.recorded_at FROM incidents i JOIN events e ON e.id=i.opened
            WHERE i.opened>%s AND (NOT %s OR i.closed IS NULL) ORDER BY i.opened LIMIT %s""",
                          (after, open_only, limit)).fetchall()


@app.get('/v1/monitor')
def monitor(actor: Actor, since: Annotated[str | None, Query(max_length=64)] = None):
    """Whole dashboard or 204. The cursor and every panel share one fenced snapshot."""
    with snapshot() as db:
        last = db.execute('SELECT coalesce(max(id),0) AS id FROM events').fetchone()['id']
        cursor = f'{app.state.instance}:{last}'
        if cursor == since:
            return Response(status_code=204)
        totals = db.execute("""
            SELECT count(*) AS jobs,
                   count(*) FILTER (WHERE state='running') AS running,
                   count(*) FILTER (WHERE state='queued') AS queued,
                   (SELECT count(*) FROM devices) AS devices,
                   (SELECT count(*) FROM incidents WHERE closed IS NULL) AS incidents
            FROM jobs""").fetchone()
        jobs = db.execute("""
            SELECT j.id,j.title,j.device_id,d.label,d.source,j.state,j.attempt,j.version,j.updated_at,
                   i.opened::text AS incident, e.payload->>'reason' AS reason
            FROM jobs j JOIN devices d ON d.id=j.device_id
            JOIN events latest ON latest.job_id=j.id AND latest.version=j.version
            LEFT JOIN incidents i ON i.job_id=j.id AND i.closed IS NULL
            LEFT JOIN events e ON e.id=i.opened
            ORDER BY (i.opened IS NOT NULL) DESC,
                     (j.state IN ('running','checking','assigned')) DESC, latest.id DESC
            LIMIT 30""").fetchall()
        by_id = {j['id']: j for j in jobs}
        for j in jobs:
            j.update(events=[], manual=None, has_output=False)
        for summary in db.execute(f"""
                SELECT j.id, {analysis.ATTEMPT_EVIDENCE}
                FROM jobs j JOIN events e ON e.job_id=j.id AND e.attempt=j.attempt
                WHERE j.id=ANY(%s) GROUP BY j.id""", (list(by_id),)):
            by_id[summary.pop('id')].update(summary)
        for event in db.execute("""
                SELECT item.* FROM unnest(%s::uuid[]) AS target(jid)
                CROSS JOIN LATERAL (
                    SELECT job_id,id::text AS event_id,version,kind,actor,recorded_at,attempt,state,payload
                    FROM events WHERE job_id=target.jid ORDER BY id DESC LIMIT 12
                ) AS item ORDER BY item.version DESC""", (list(by_id),)):
            if 'stage_id' in event['payload']:
                event['payload']['stage_id'] = str(event['payload']['stage_id'])
                if event['payload'].get('frames'):
                    event['payload']['frames'] = {k: str(v) for k, v in event['payload']['frames'].items()}
            by_id[event.pop('job_id')]['events'].append(event)
        # Independent of the 30-job / 12-event display window. Recovery closes
        # the attempt but never changes the original command evidence.
        warnings = db.execute(f"""
            SELECT j.id AS job_id, j.device_id, c.command_id, e.id::text AS event_id,
                   e.payload->>'phase' AS phase, count(*) OVER () AS total
            FROM jobs j JOIN commands c ON c.job_id=j.id
            JOIN events e ON e.id=c.evidence AND e.attempt=j.attempt
            LEFT JOIN events o ON o.id=c.output_event
            WHERE j.state IN ('running','unresolved') AND {store.PENDING_COMMAND}
            ORDER BY (e.payload->>'phase'='outcome_unknown') DESC, e.id
            LIMIT 30""").fetchall()
        totals['warnings'] = warnings[0]['total'] if warnings else 0
        for warning in warnings:
            del warning['total']
        return dict(cursor=cursor, totals=totals, jobs=jobs, warnings=warnings)


def trusted_gateway(request: Request):
    keys = request.headers.getlist('x-simulation-gateway')
    expected = request.app.state.gateway
    store.require(expected and len(keys) == 1 and keys[0].isascii()
                  and hmac.compare_digest(keys[0], expected), 'gateway_required', 403)


@app.get('/v1/simulation/readyz', dependencies=[Depends(trusted_gateway)])
def relay_ready(actor: Actor, response: Response):
    store.require(actor[1] == 'viewer', 'viewer_required', 403)
    return ready(response)


@app.post('/v1/simulation/decisions')
def decide(request: Request, actor: Actor, key: Key, body: SimulationRequest, response: Response):
    # The transaction must commit even for a denied request. Never replay a grant.
    tracked = 'x-simulation-gateway' in request.headers
    if tracked:
        trusted_gateway(request)
    allowed = actor[1] in ('operator', 'admin')
    with database() as db:
        store.current(db, app.state.instance, write=True)
        if tracked:
            store.require_storage(db, True)
        row = db.execute('''INSERT INTO simulation_decisions
            (request_key,console_id,actor,actor_role,action,allowed)
            VALUES (%s,%s,%s,%s,%s,%s)
            RETURNING id,recorded_at,request_key,console_id,actor,actor_role,action,allowed''',
                         (key, body.console_id, *actor, Jsonb(body.action.model_dump()), allowed)).fetchone()
        if tracked:
            db.execute('INSERT INTO simulation_commands(decision_id) VALUES (%s)', (row['id'],))
    if not allowed:
        response.status_code = 403
    return row


@app.get('/v1/simulation/decisions')
def decisions(actor: Actor, before: After | None = None, limit: Limit = 20):
    with snapshot() as db:
        return db.execute('''SELECT id,recorded_at,request_key,console_id,actor,actor_role,action,allowed
            FROM simulation_decisions WHERE (%s::bigint IS NULL OR id < %s)
            ORDER BY id DESC LIMIT %s''', (before, before, limit)).fetchall()


@app.post('/v1/simulation/commands/{target}/events', dependencies=[Depends(trusted_gateway)])
def execution(target: UUID, body: history.Execution):
    with database() as db:
        store.current(db, app.state.instance, write=True)
        return history.append(db, target, body)


@app.get('/v1/simulation/commands')
def execution_history(actor: Actor, before: After | None = None, limit: Limit = 20, target: UUID | None = None):
    with snapshot() as db:
        return history.commands(db, before, limit, target)


@app.post('/v1/simulation/commands/{target}/reviews')
def incident_review(target: UUID, actor: Actor, key: Key, body: history.Review):
    store.require(actor[1] in ('operator', 'admin'), 'forbidden', 403)
    with database() as db:
        store.current(db, app.state.instance, write=True)
        return history.review(db, actor, key, target, body)


@app.get('/v1/analysis')
def analysis_report(actor: Actor, job_id: UUID | None = None, before: After | None = None):
    with snapshot() as db:
        return analysis.report(db, job_id, before)

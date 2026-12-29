"""Transactional operations log. The runtime row serializes writers and fences old workers."""
import hashlib
import json
from uuid import uuid4

from fastapi import HTTPException
from psycopg.types.json import Jsonb

from .contracts import Command, Device, Evidence, Job, Output, Transition

TRANSITIONS = {
    'assign': (('queued',), 'assigned'),
    'check': (('assigned', 'held'), 'checking'),
    'hold': (('assigned', 'checking'), 'held'),
    'start': (('checking',), 'running'),
    'succeed': (('running',), 'succeeded'),
    'fail': (('running',), 'failed'),
    'abort': (('running',), 'aborted'),
    'skip': (('assigned', 'checking', 'held'), 'not_started'),
    'interrupt': (('running',), 'unresolved'),
    'recover': (('unresolved',), 'aborted'),
    'retry': (('failed', 'aborted', 'not_started'), 'queued'),
}
TERMINAL = ('succeeded', 'failed', 'aborted', 'not_started')
EVENT_FIELDS = 'id,recorded_at,actor,actor_role,kind,device_id,job_id,attempt,version,state,payload'


def require(condition, reason, code=409):
    if not condition:
        raise HTTPException(code, reason)


def append(db, actor, kind, device, payload, job=None, key=None, digest=None):
    job = job or {}
    return db.execute(f"""
        INSERT INTO events(actor,actor_role,kind,device_id,job_id,attempt,version,state,payload,
                           request_key,fingerprint)
        VALUES (%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s) RETURNING {EVENT_FIELDS}
        """, (*actor, kind, device, job.get('id'), job.get('attempt') or None,
              job.get('version'), job.get('state'), Jsonb(payload), key, digest)).fetchone()


def current(db, instance, *, write=False):
    row = db.execute('SELECT instance,schema_version FROM runtime WHERE singleton' +
                     (' FOR UPDATE' if write else '')).fetchone()
    require(row and row['instance'] == instance and row['schema_version'] == 1, 'inactive_worker', 503)


def features(db, gateway):
    # Check each required privilege separately. A comma-separated ACL test
    # would pass if just one of the requested privileges were available.
    rows = db.execute("""
        SELECT c.relname AS name,
               has_table_privilege(c.oid, 'SELECT') AS readable,
               has_table_privilege(c.oid, 'INSERT') AS writable,
               has_table_privilege(c.oid, 'UPDATE') AS editable,
               CASE WHEN c.relname='runtime' THEN has_column_privilege(c.oid,'instance','UPDATE')
                    WHEN c.relname='commands' THEN has_column_privilege(c.oid,'output_event','UPDATE')
               END AS linkable
        FROM pg_class c JOIN pg_namespace n ON n.oid=c.relnamespace
        WHERE n.nspname='ops' AND c.relkind='r'
    """).fetchall()
    tables = {r['name']: r for r in rows if r['readable']}

    def inserts(*names):
        return all(name in tables and tables[name]['writable'] for name in names)

    writable = db.execute("""SELECT NOT pg_is_in_recovery()
                             AND current_setting('transaction_read_only')='off' AS ok""").fetchone()['ok']
    operations = (writable and inserts('devices', 'jobs', 'attempts', 'events', 'incidents', 'commands')
                  and all(tables[k]['editable'] for k in ('jobs', 'attempts', 'incidents'))
                  and tables['commands']['linkable'] and 'runtime' in tables and tables['runtime']['linkable'])
    audit = writable and inserts('simulation_decisions')
    history = audit and inserts('simulation_commands', 'simulation_events', 'simulation_reviews')
    return dict(operations=operations, decisions=audit, history=history,
                authenticatedSimulation=bool(gateway) and operations and history)


def require_storage(db, gateway):
    available = features(db, gateway)
    require(available['operations'] and (not gateway or available['authenticatedSimulation']),
            'required_storage_unavailable', 503)


def takeover(db, instance):
    # No dispatch, replay or automatic retry after a process replacement.
    row = db.execute('UPDATE runtime SET instance=%s WHERE singleton AND schema_version=1 RETURNING *',
                     (instance,)).fetchone()
    require(row, 'schema_mismatch', 503)
    for job in db.execute("SELECT * FROM jobs WHERE state IN ('checking','running')").fetchall():
        kind = 'interrupt' if job['state'] == 'running' else 'hold'
        event = Transition(version=job['version'], kind=kind, reason='service_restart')
        change(db, ('system', 'system'), job, event, None, None)


def mutate(db, instance, actor, key, body, job_id, gateway):
    current(db, instance, write=True)
    payload = body.model_dump(mode='json')
    kind = 'register' if isinstance(body, Device) else 'enqueue' if isinstance(body, Job) else body.kind
    data = json.dumps([actor, kind, str(job_id), payload], sort_keys=True)
    digest = hashlib.sha256(data.encode()).hexdigest()
    previous = db.execute(f'SELECT {EVENT_FIELDS},fingerprint FROM events WHERE request_key=%s',
                          (key,)).fetchone()
    if previous:
        require(previous.pop('fingerprint') == digest, 'idempotency_conflict')
        return previous
    if kind in ('enqueue', 'assign', 'start'):
        require_storage(db, gateway)
    if isinstance(body, Device):
        db.execute('INSERT INTO devices VALUES (%s,%s,%s)', (body.id, body.label, body.source))
        return append(db, actor, kind, body.id, payload, key=key, digest=digest)
    if isinstance(body, Job):
        require(db.execute('SELECT 1 FROM devices WHERE id=%s', (body.device_id,)).fetchone(),
                'device_missing', 404)
        job = db.execute('INSERT INTO jobs(id,title,device_id) VALUES (%s,%s,%s) RETURNING *',
                         (uuid4(), body.title, body.device_id)).fetchone()
        return append(db, actor, kind, body.device_id, payload, job, key, digest)
    job = db.execute('SELECT * FROM jobs WHERE id=%s', (job_id,)).fetchone()
    require(job, 'job_missing', 404)
    require(job['version'] == body.version, 'stale_version')
    return change(db, actor, job, body, key, digest)


# The monitor and the terminal transition must agree on missing output evidence.
PENDING_COMMAND = """
    e.payload->>'phase' <> 'not_sent'
    AND (e.payload->>'phase' <> 'known_terminal'
         OR o.payload->'five_axes_off' IS DISTINCT FROM 'true'::jsonb)
"""


def change(db, actor, job, body, key, digest):
    jid, attempt, state = job['id'], job['attempt'], job['state']
    if isinstance(body, Transition):
        allowed, target = TRANSITIONS[body.kind]
        require(state in allowed, 'invalid_transition')
        if body.kind == 'assign':
            attempt += 1
            db.execute('INSERT INTO attempts(job_id,number,assigned_by) VALUES (%s,%s,%s)',
                       (jid, attempt, actor[0]))
        elif body.kind == 'start':
            db.execute('UPDATE attempts SET started_at=clock_timestamp() WHERE job_id=%s AND number=%s',
                       (jid, attempt))
        elif target in TERMINAL:
            if state == 'running':
                pending = db.execute(f"""
                    SELECT 1 FROM commands c JOIN events e ON e.id=c.evidence
                    LEFT JOIN events o ON o.id=c.output_event
                    WHERE c.job_id=%s AND e.attempt=%s AND {PENDING_COMMAND}
                    """, (jid, attempt)).fetchone()
                require(not pending, 'unresolved_command')
            db.execute("""UPDATE attempts SET ended_at=clock_timestamp(),outcome=%s,reason=%s
                          WHERE job_id=%s AND number=%s""", (target, body.reason, jid, attempt))
    else:
        require(state in ('checking', 'running'), 'inactive_attempt')
        target = state
        if isinstance(body, Evidence):
            stage = db.execute("""SELECT 1 FROM events WHERE id=%s AND job_id=%s AND attempt=%s
                                  AND kind='stage' AND state=%s AND id > (
                                      SELECT max(id) FROM events WHERE job_id=%s AND attempt=%s
                                      AND kind IN ('check','start'))""",
                               (body.stage_id, jid, attempt, state, jid, attempt)).fetchone()
            require(stage, 'wrong_stage')
        if isinstance(body, Command) and body.frames:
            for camera, event_id in body.frames.model_dump().items():
                frame = db.execute('''SELECT 1 FROM events
                    WHERE id=%s AND job_id=%s AND attempt=%s AND kind='observation'
                      AND payload->>'camera'=%s AND payload->>'stage_id'=%s
                      AND CASE WHEN pg_input_is_valid(payload->>'observed_at', 'timestamptz')
                               THEN (payload->>'observed_at')::timestamptz END <= %s''',
                    (event_id, jid, attempt, camera, str(body.stage_id), body.observed_at)).fetchone()
                require(frame, 'frame_mismatch')
        if isinstance(body, (Command, Output)):
            require(state == 'running', 'not_running')
    job = db.execute("""UPDATE jobs SET version=version+1,updated_at=clock_timestamp(),
                        state=%s,attempt=%s WHERE id=%s RETURNING *""", (target, attempt, jid)).fetchone()
    event = append(db, actor, body.kind, job['device_id'], body.model_dump(mode='json'), job, key, digest)
    if isinstance(body, Command):
        db.execute('INSERT INTO commands(command_id,job_id,evidence) VALUES (%s,%s,%s)',
                   (body.command_id, jid, event['id']))
    if isinstance(body, Output):
        updated = db.execute("""UPDATE commands c SET output_event=%s FROM events e
            WHERE c.command_id=%s AND c.job_id=%s AND c.evidence=e.id AND c.output_event IS NULL
              AND e.attempt=%s AND (e.payload->>'stage_id')::bigint=%s
              AND e.payload->>'phase' <> 'not_sent'
              AND CASE WHEN pg_input_is_valid(e.payload->>'observed_at', 'timestamptz')
                       THEN (e.payload->>'observed_at')::timestamptz END <= %s""",
            (event['id'], body.command_id, jid, attempt, body.stage_id, body.observed_at))
        require(updated.rowcount == 1, 'output_mismatch')
    if isinstance(body, Transition):
        if target in ('held', 'unresolved'):
            db.execute('INSERT INTO incidents(opened,job_id) VALUES (%s,%s)', (event['id'], jid))
        elif state in ('held', 'unresolved'):
            db.execute('UPDATE incidents SET closed=%s WHERE job_id=%s AND closed IS NULL',
                       (event['id'], jid))
    return event

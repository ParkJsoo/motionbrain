"""Append-only virtual command evidence and incident handling. No dispatch path."""
from typing import Literal
from uuid import UUID

from pydantic import Field

from .contracts import Input, Text
from .store import require


class Execution(Input):
    position: int = Field(strict=True, ge=1, le=8)
    elapsed_ms: int = Field(strict=True, ge=0, le=9007199254740991)
    phase: Literal['applied', 'rejected', 'pending', 'active', 'gap', 'completed', 'interrupted']
    detail: Text
    cause_key: UUID | None = None


class Review(Input):
    stage: Literal['acknowledged', 'action', 'resolved']
    note: Text


def append(db, key, event):
    row = db.execute('''SELECT d.allowed,d.id,d.action,e.position,e.phase,e.step,e.elapsed_ms
        FROM simulation_commands c JOIN simulation_decisions d ON d.id=c.decision_id
        LEFT JOIN simulation_events e ON e.decision_id=d.id
        WHERE d.request_key=%s ORDER BY e.position DESC LIMIT 1''', (key,)).fetchone()
    require(row and row['allowed'], 'unavailable_command', 404)
    require(not db.execute('SELECT 1 FROM simulation_reviews WHERE decision_id=%s',
                           (row['id'],)).fetchone(), 'already_reviewed')
    require(event.position == (row['position'] or 0) + 1, 'invalid_position')
    require(event.elapsed_ms >= (row['elapsed_ms'] or 0), 'clock_regression')
    kind, step = row['action']['kind'], row['step'] or 0
    motion = kind in ('jog', 'cycle')
    final = step == (3 if kind == 'cycle' else 1)
    valid = {
        None: ('rejected', 'pending' if motion else 'applied'),
        'pending': ('active', 'interrupted'),
        'active': ('completed' if final else 'gap', 'interrupted'),
        'gap': ('active', 'interrupted'),
    }
    require(event.phase in valid.get(row['phase'], ()), 'invalid_execution_transition')
    if event.cause_key is not None:
        require(event.phase == 'interrupted' and event.cause_key != key, 'invalid_cause')
    if event.phase == 'active':
        step += 1
    return db.execute('''INSERT INTO simulation_events
        (decision_id,position,phase,step,elapsed_ms,detail,cause_key)
        VALUES (%s,%s,%s,%s,%s,%s,%s) RETURNING position''',
        (row['id'], event.position, event.phase, step, event.elapsed_ms, event.detail, event.cause_key)).fetchone()


def commands(db, before=None, limit=20, target=None):
    # Read a bounded page first. The age threshold only flags missing evidence.
    return db.execute('''WITH page AS (
        SELECT d.* FROM simulation_commands c JOIN simulation_decisions d ON d.id=c.decision_id
        WHERE (%s::bigint IS NULL OR c.decision_id < %s)
          AND (%s::uuid IS NULL OR d.request_key=%s)
        ORDER BY c.decision_id DESC LIMIT %s)
        SELECT p.*, CASE WHEN NOT p.allowed THEN 'denied'
          WHEN last.phase IN ('applied','completed','interrupted','rejected') THEN last.phase
          WHEN statement_timestamp()-coalesce(last.recorded_at,p.recorded_at) >= interval '10 seconds'
            THEN 'unknown'
          ELSE coalesce(last.phase, 'waiting') END AS outcome,
          ARRAY(SELECT jsonb_build_object('phase',e.phase,'step',e.step,'elapsed_ms',e.elapsed_ms,
                   'detail',e.detail,'recorded_at',e.recorded_at,'cause_key',e.cause_key,
                   'cause_actor',cause.actor)
                FROM simulation_events e
                LEFT JOIN simulation_decisions cause ON cause.request_key=e.cause_key
                   AND cause.allowed AND cause.action->>'kind' IN ('stop','intervene','disarm','release')
                   AND EXISTS (SELECT 1 FROM simulation_events ce
                               WHERE ce.decision_id=cause.id AND ce.phase='applied')
                WHERE e.decision_id=p.id ORDER BY e.position) AS events,
          ARRAY(SELECT jsonb_build_object('stage',r.stage,'actor',r.actor,'note',r.note,
                         'recorded_at',r.recorded_at) FROM simulation_reviews r WHERE r.decision_id=p.id
                ORDER BY CASE stage WHEN 'acknowledged' THEN 1 WHEN 'action' THEN 2 ELSE 3 END) AS reviews
        FROM page p LEFT JOIN LATERAL (SELECT phase, recorded_at FROM simulation_events
          WHERE decision_id=p.id ORDER BY position DESC LIMIT 1) AS last ON true
        ORDER BY p.id DESC''', (before, before, target, target, limit)).fetchall()


def review(db, actor, key, target, body):
    rows = commands(db, target=target)
    require(rows, 'command_missing', 404)
    row = rows[0]
    require(row['outcome'] in ('denied','rejected','interrupted','unknown'), 'not_incident')
    order = ('acknowledged', 'action', 'resolved')
    require(order.index(body.stage) == len(row['reviews']), 'stale_review')
    return db.execute('''INSERT INTO simulation_reviews(decision_id,stage,actor,note,request_key)
        VALUES (%s,%s,%s,%s,%s) RETURNING stage''',
        (row['id'], body.stage, actor[0], body.note, key)).fetchone()

import type { SQLInputValue } from 'node:sqlite'
import type { JournalMessage, StoredEvent } from '../domain/ports.ts'
import { reviewDecision, incidentRevision } from '../domain/review.ts'
import { otherFailure, statusReadFailure } from '../../contracts/incident.ts'
import { parentPort, workerData } from 'node:worker_threads'
import { DatabaseSync } from 'node:sqlite'

// Own SQLite on a separate thread. Neither a slow disk nor a report may delay a stop.

if (!parentPort) throw new Error('관제 기록 워커가 필요합니다.')
const port = parentPort

const db = new DatabaseSync(workerData)
db.exec(`
  PRAGMA busy_timeout = 1500;
  PRAGMA journal_mode = WAL;
  PRAGMA synchronous = FULL;
  CREATE TABLE IF NOT EXISTS events(
    id INTEGER PRIMARY KEY, at INTEGER NOT NULL, actor TEXT NOT NULL, session TEXT,
    kind TEXT NOT NULL, action TEXT NOT NULL, detail TEXT NOT NULL,
    request TEXT, duration INTEGER, context TEXT, incident INTEGER
  );
  CREATE INDEX IF NOT EXISTS by_kind ON events(kind,id);
  CREATE INDEX IF NOT EXISTS by_request ON events(request) WHERE request IS NOT NULL;
  CREATE INDEX IF NOT EXISTS by_incident ON events(incident,id) WHERE incident IS NOT NULL;
  CREATE INDEX IF NOT EXISTS by_time ON events(at);
  CREATE TABLE IF NOT EXISTS incidents(
    event INTEGER PRIMARY KEY REFERENCES events(id), state TEXT NOT NULL DEFAULT 'open'
  );
  CREATE INDEX IF NOT EXISTS by_state ON incidents(state,event);
`)
// Keep old rows readable, including any written by a rolled-back gateway.
// Only the legacy storage adapter knows the former display label.
transaction(() => {
  if (
    !db
      .prepare('PRAGMA table_info(incidents)')
      .all()
      .some((column) => column.name === 'code')
  ) {
    db.exec('ALTER TABLE incidents ADD COLUMN code TEXT')
  }
})
const incidentCode = `CASE WHEN i.event IS NOT NULL THEN
  coalesce(i.code, CASE WHEN e.action='상태 조회' THEN '${statusReadFailure}' ELSE '${otherFailure}' END) END`
const insert =
  db.prepare(`INSERT INTO events(at,actor,session,kind,action,detail,request,duration,context,incident)
  VALUES (?,?,?,?,?,?,?,?,?,?)`)
const select = `SELECT e.*, i.state, ${incidentCode} AS code, a.actor AS reviewer
  FROM events e LEFT JOIN incidents i ON i.event=e.id
  LEFT JOIN events a ON a.id=(SELECT max(id) FROM events WHERE incident=i.event AND kind='review') `
function append({
  at,
  actor,
  session,
  kind,
  action,
  detail,
  request,
  duration,
  context,
  incident,
  code,
}: StoredEvent) {
  const id = insert.run(
    at,
    actor,
    session ?? null,
    kind,
    action,
    detail,
    request ?? null,
    duration ?? null,
    context ? JSON.stringify(context) : null,
    incident ?? null,
  ).lastInsertRowid
  if (kind === 'fault')
    db.prepare('INSERT INTO incidents(event,code) VALUES (?,?)').run(id, code ?? otherFailure)
  return id
}

function transaction<T>(fn: () => T) {
  db.exec('BEGIN IMMEDIATE')
  try {
    const result = fn()
    db.exec('COMMIT')
    return result
  } catch (error) {
    db.exec('ROLLBACK')
    throw error
  }
}

function rows(sql: string, ...params: SQLInputValue[]) {
  return db
    .prepare(select + sql)
    .all(...params)
    .map((row) => {
      const context = row.context === null ? null : JSON.parse(String(row.context))
      return {
        ...row,
        at: Number(row.at),
        id: Number(row.id),
        request: row.request,
        incident: row.incident,
        context,
      }
    })
}

function summary() {
  const since = Date.now() - 86400000
  const stats = db
    .prepare(`SELECT count(*) FILTER(WHERE kind='sent') AS sent,
    count(*) FILTER(WHERE kind='accepted') AS accepted, count(*) FILTER(WHERE kind='fault') AS faults,
    round(avg(duration) FILTER(WHERE kind='accepted')) AS latency FROM events WHERE at>=?`)
    .get(since)
  const count = db.prepare("SELECT count(*) AS active FROM incidents WHERE state!='resolved'").get()
  if (!count) throw new Error('장애 집계 실패')
  const { active } = count
  return {
    ...stats,
    active,
    issues: rows("WHERE i.state!='resolved' ORDER BY e.id DESC LIMIT 4"),
    recent: rows('ORDER BY e.id DESC LIMIT 8'),
  }
}

function query({ filter, text, before, since, until }: Extract<JournalMessage, { type: 'query' }>) {
  const conditions = ['e.id < ?', 'e.at >= ?', 'e.at <= ?']
  const params: SQLInputValue[] = [before || Number.MAX_SAFE_INTEGER, since, until || Number.MAX_SAFE_INTEGER]
  if (filter === 'active') conditions.push("i.state != 'resolved'")
  else if (['open', 'ack', 'resolved'].includes(filter)) {
    conditions.push('i.state=?')
    params.push(filter)
  } else if (filter === 'commands')
    conditions.push("e.kind IN ('intent','sent','accepted','verified') OR e.request IS NOT NULL")
  else if (filter !== 'all') {
    conditions.push('e.kind=?')
    params.push(filter)
  }
  if (text) {
    conditions.push(
      "instr(lower(e.actor || ' ' || coalesce(a.actor,'') || ' ' || e.action || ' ' || e.detail), lower(?)) > 0",
    )
    params.push(text)
  }
  const items = rows('WHERE (' + conditions.join(') AND (') + ') ORDER BY e.id DESC LIMIT 41', ...params)
  return { items: items.slice(0, 40), more: items.length > 40 }
}

function inspect(id: number) {
  const [event] = rows('WHERE e.id=?', id)
  if (!event) return null
  const start = event.at - 300000,
    end = event.at + 300000
  const prior = rows('WHERE e.id<? AND e.at>=? AND e.at<=? ORDER BY e.id DESC LIMIT 10', id, start, end)
  const after = rows('WHERE e.id>? AND e.at>=? AND e.at<=? ORDER BY e.id LIMIT 10', id, start, end)
  const related = rows(
    'WHERE e.request=? OR e.incident=? OR e.id=? ORDER BY e.id',
    event.request,
    event.id,
    event.incident,
  )
  return { event, related, nearby: [...prior.reverse(), event, ...after] }
}

function execute(message: JournalMessage) {
  switch (message.type) {
    case 'append':
      return transaction(() => append(message.event))
    case 'summary':
      return summary()
    case 'query':
      return query(message)
    case 'inspect':
      return inspect(message.id)
    case 'review':
      return transaction(() => {
        const { id, state, actor, note } = message
        const event = db
          .prepare(`SELECT i.state, ${incidentCode} AS code, e.at,
        (SELECT max(id) FROM events WHERE incident=i.event AND kind='review') AS last
        FROM incidents i JOIN events e ON i.event=e.id WHERE i.event=?`)
          .get(id)
        const decision = reviewDecision(incidentRevision.optional().parse(event), message)
        if (decision !== 'apply') return { [decision]: true }
        db.prepare('UPDATE incidents SET state=? WHERE event=?').run(state, id)
        append({
          at: Date.now(),
          kind: 'review',
          actor,
          incident: id,
          action: '장애 #' + id + (state === 'ack' ? ' 진행 기록' : ' 처리 완료'),
          detail: note,
        })
        return { conflict: false }
      })
  }
}

port.on('message', ({ key, message }) => {
  if (message.type === 'close') {
    db.close()
    port.close()
    return
  }
  try {
    port.postMessage({ key, result: execute(message) })
  } catch {
    port.postMessage({ key, error: true })
  }
})
port.postMessage({ ready: true })

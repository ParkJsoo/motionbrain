import { DatabaseSync } from 'node:sqlite'
import { parentPort, workerData } from 'node:worker_threads'
import { createHash } from 'node:crypto'
import { closeSync, mkdirSync, openSync, statfsSync } from 'node:fs'
import { mkdir, readFile, rename, rm, writeFile } from 'node:fs/promises'
import { join } from 'node:path'
import { alignOutputs, hasVideoCoverage } from '../domain/recordings.ts'
import type { RecordWrite } from '../domain/recordings.ts'
import type { ArchiveRead } from './recordingArchive.ts'
import type {
  AppliedOutput,
  Attempt,
  ClockSample,
  CommandEvent,
  FrameIndex,
  OutputCursor,
  Recording,
} from '../../contracts/recordings.ts'

if (!parentPort) throw Error('시연 기록 워커가 필요합니다.')
const port = parentPort
const root: string = workerData
const dataset = join(root, 'dataset')
const inbox = join(dataset, 'inbox')
mkdirSync(inbox, { recursive: true, mode: 0o700 })
const path = join(root, 'recordings.sqlite')
closeSync(openSync(path, 'a', 0o600))
const db = new DatabaseSync(path)
const motionAttempt = `kind='command'
  AND json_extract(payload,'$.kind')='sent'
  AND json_extract(payload,'$.command.fields.lease')='start'`
db.exec(`
  PRAGMA auto_vacuum=INCREMENTAL;
  PRAGMA journal_mode=WAL;
  PRAGMA synchronous=FULL;
  PRAGMA foreign_keys=ON;
  CREATE TABLE IF NOT EXISTS recordings(
    id TEXT PRIMARY KEY, actor TEXT NOT NULL, first INTEGER NOT NULL, armAt INTEGER NOT NULL,
    last INTEGER, status TEXT NOT NULL, issues TEXT NOT NULL, bytes INTEGER NOT NULL DEFAULT 0
  );
  CREATE TABLE IF NOT EXISTS frames(
    id TEXT NOT NULL REFERENCES recordings(id) ON DELETE CASCADE,
    view TEXT NOT NULL, sequence INTEGER NOT NULL, at INTEGER NOT NULL,
    ingressMs INTEGER NOT NULL, receivedAt INTEGER NOT NULL, jpeg BLOB NOT NULL,
    PRIMARY KEY(id,view,sequence)
  );
  CREATE INDEX IF NOT EXISTS frame_time ON frames(id,at,view);
  CREATE TABLE IF NOT EXISTS trace(
    id TEXT NOT NULL REFERENCES recordings(id) ON DELETE CASCADE,
    kind TEXT NOT NULL, payload TEXT NOT NULL
  );
  CREATE INDEX IF NOT EXISTS trace_kind ON trace(id,kind);
  CREATE TABLE IF NOT EXISTS attempts(
    recording TEXT NOT NULL REFERENCES recordings(id) ON DELETE CASCADE,
    id TEXT PRIMARY KEY, first INTEGER NOT NULL, last INTEGER NOT NULL,
    outcome TEXT NOT NULL, note TEXT NOT NULL
  );
  CREATE TABLE IF NOT EXISTS candidates(
    recording TEXT PRIMARY KEY REFERENCES recordings(id) ON DELETE CASCADE,
    state TEXT NOT NULL CHECK (state IN ('pending','saved','failed'))
  );
  BEGIN;
  INSERT OR IGNORE INTO candidates
    SELECT id, CASE WHEN EXISTS (SELECT 1 FROM frames WHERE frames.id=recordings.id)
      THEN 'pending' ELSE 'failed' END
    FROM recordings WHERE status='recording'
      AND EXISTS (SELECT 1 FROM trace WHERE trace.id=recordings.id AND ${motionAttempt});
  UPDATE recordings SET status='partial', last=max(armAt,
    coalesce((SELECT max(at) FROM frames WHERE frames.id=recordings.id),armAt),
    coalesce((SELECT max(CAST(json_extract(payload,'$.at') AS INTEGER)) FROM trace
      WHERE trace.id=recordings.id AND kind='command'),armAt)),
    issues='["서버 종료로 기록 미완료"]' WHERE status='recording';
  COMMIT;
`)
const byteLimit = 8 * 1024 ** 3
const minimumFree = 1024 ** 3
const day = 86_400_000
let saving = false
let savingId = ''
let closing = false
let lastTrim = 0
let scheduled = false
function freeBytes() {
  const fs = statfsSync(root)
  return fs.bavail * fs.bsize
}
function trim() {
  db.prepare(`DELETE FROM recordings WHERE status!='recording' AND id!=? AND last<?
      AND NOT EXISTS (SELECT 1 FROM candidates WHERE recording=recordings.id AND state='pending')`).run(
    savingId,
    Date.now() - 14 * day,
  )
  let bytes = Number(db.prepare('SELECT coalesce(sum(bytes),0) AS bytes FROM recordings').get()?.bytes)
  if (bytes <= byteLimit) return
  const remove = db.prepare('DELETE FROM recordings WHERE id=?')
  for (const row of db
    .prepare(`SELECT id,bytes FROM recordings WHERE status!='recording' AND id!=?
      AND NOT EXISTS (SELECT 1 FROM candidates WHERE recording=recordings.id AND state='pending') ORDER BY last`)
    .all(savingId)) {
    if (bytes <= byteLimit) break
    remove.run(String(row.id))
    bytes -= Number(row.bytes)
  }
}
function maintain() {
  trim()
  db.exec('PRAGMA incremental_vacuum(2048);')
}
maintain()
lastTrim = Date.now()
const frameColumns = 'view, sequence, at, ingressMs, receivedAt'
const jpeg = db.prepare('SELECT jpeg FROM frames WHERE id=? AND view=? AND sequence=?')
const putFrame = db.prepare('INSERT INTO frames VALUES(?,?,?,?,?,?,?)')
const putTrace = db.prepare('INSERT INTO trace VALUES(?,?,?)')

function summary(id: string): Recording | null {
  const row = db
    .prepare(
      'SELECT id, actor, first AS "from", armAt, last AS "to", status, issues FROM recordings WHERE id=?',
    )
    .get(id)
  if (!row) return null
  return {
    ...(row as unknown as Omit<Recording, 'issues' | 'attempts'>),
    issues: JSON.parse(String(row.issues)),
    candidate: (db.prepare('SELECT state FROM candidates WHERE recording=?').get(id)?.state ??
      null) as Recording['candidate'],
    attempts: db
      .prepare(
        'SELECT id,first AS "from",last AS "to",outcome,note FROM attempts WHERE recording=? ORDER BY first',
      )
      .all(id) as Recording['attempts'],
  }
}

function detail(id: string) {
  const recording = summary(id)
  if (!recording || recording.status === 'recording') return null
  const frames = db
    .prepare('SELECT ' + frameColumns + ' FROM frames WHERE id=? ORDER BY at,view,sequence')
    .all(id) as FrameIndex[]
  const traces = <T>(kind: string) =>
    db
      .prepare('SELECT payload FROM trace WHERE id=? AND kind=? ORDER BY rowid')
      .all(id, kind)
      .map(({ payload }) => JSON.parse(String(payload)) as T)
  const clocks = traces<ClockSample>('clock')
  const cursors = traces<OutputCursor>('cursor')
  const edges = alignOutputs(traces<AppliedOutput[]>('outputs').flat(), clocks)
  const outputs = cursors.some((cursor) => cursor.stage === 'baseline')
    ? edges
    : edges.filter((edge) => edge.to !== null && edge.to >= recording.armAt)
  return { recording, frames, commands: traces<CommandEvent>('command'), outputs, clocks, cursors }
}

const blocked = new Set<string>()
const failedWrites = new Set<string>()
function write(message: RecordWrite) {
  if (message.type === 'start') {
    const row = message.recording
    if (Date.now() - lastTrim >= 60_000) {
      maintain()
      lastTrim = Date.now()
    }
    if (freeBytes() < minimumFree) blocked.add(row.id)
    db.prepare('INSERT INTO recordings(id,actor,first,armAt,status,issues) VALUES(?,?,?,?,?,?)').run(
      row.id,
      row.actor,
      row.from,
      row.armAt,
      'recording',
      '[]',
    )
    return blocked.has(row.id) ? 'low-space' : undefined
  }
  const { id } = message
  switch (message.type) {
    case 'frame': {
      if (blocked.has(id)) break
      const frame = message.frame
      putFrame.run(id, frame.view, frame.sequence, frame.at, frame.ingressMs, frame.receivedAt, frame.jpeg)
      db.prepare('UPDATE recordings SET bytes=bytes+? WHERE id=?').run(frame.jpeg.byteLength, id)
      break
    }
    case 'cursor':
      putTrace.run(id, message.type, JSON.stringify(message.cursor))
      break
    case 'clock':
      putTrace.run(id, message.type, JSON.stringify(message.clock))
      break
    case 'command':
      putTrace.run(id, message.type, JSON.stringify(message.command))
      break
    case 'outputs':
      putTrace.run(id, message.type, JSON.stringify(message.entries))
      break
    case 'end': {
      const issues = new Set(message.issues)
      const row = summary(id)
      if (!row || row.status !== 'recording') return
      if (blocked.delete(id)) issues.add('디스크 여유 공간 부족')
      if (failedWrites.delete(id)) issues.add('시연 기록 쓰기 오류')
      const frames = db
        .prepare('SELECT ' + frameColumns + ' FROM frames WHERE id=? ORDER BY at,view,sequence')
        .all(id) as FrameIndex[]
      if (!hasVideoCoverage(frames, row.from, message.to)) issues.add('두 카메라 영상 시간 또는 순번 누락')
      const entries = db
        .prepare("SELECT payload FROM trace WHERE id=? AND kind='outputs' ORDER BY rowid")
        .all(id)
        .flatMap(({ payload }) => JSON.parse(String(payload)) as AppliedOutput[])
      const clocks = db
        .prepare("SELECT payload FROM trace WHERE id=? AND kind='clock' ORDER BY rowid")
        .all(id)
        .map(({ payload }) => JSON.parse(String(payload)) as ClockSample)
      const cursors = db
        .prepare("SELECT payload FROM trace WHERE id=? AND kind='cursor' ORDER BY rowid")
        .all(id)
        .map(({ payload }) => JSON.parse(String(payload)) as OutputCursor)
      const first = cursors.find((cursor) => cursor.stage === 'baseline')
      const last = cursors.find((cursor) => cursor.stage === 'terminal')
      if (
        !first ||
        !last ||
        first.bootId !== last.bootId ||
        last.sentAt < message.to ||
        last.sequence - first.sequence !== entries.length ||
        entries.some((entry, index) => entry.sequence !== first.sequence + index + 1)
      )
        issues.add('수동 조작 구간의 출력 순번 연속성 미확인')
      if (entries.some((entry) => entry.actionOrdinal !== 0)) issues.add('수동 외 출력 기록 혼입')
      if (alignOutputs(entries, clocks).some((entry) => entry.from === null))
        issues.add('제어기 출력 시각 정렬 불가')
      if (!verifyOff(entries)) issues.add('출력 원장에서 마지막 5축 OFF 미확인')
      const triedMotion = db.prepare(`SELECT 1 FROM trace WHERE id=? AND ${motionAttempt} LIMIT 1`).get(id)
      db.exec('BEGIN')
      try {
        db.prepare('UPDATE recordings SET last=?,status=?,issues=? WHERE id=?').run(
          message.to,
          issues.size ? 'partial' : 'complete',
          JSON.stringify([...issues]),
          id,
        )
        if (triedMotion && message.to > row.from) {
          db.prepare('INSERT INTO candidates VALUES(?,?)').run(id, frames.length ? 'pending' : 'failed')
        }
        db.exec('COMMIT')
      } catch (error) {
        db.exec('ROLLBACK')
        throw error
      }
      scheduleCandidate()
      break
    }
  }
}

function verifyOff(entries: AppliedOutput[]) {
  // ARM admission already confirmed that every axis was OFF.
  const pwm = [0, 0, 0, 0, 0]
  for (const entry of entries) pwm[entry.motor - 1] = entry.pwm
  return pwm.every((value) => value === 0)
}

async function save(id: string, attempt: Attempt, actor: string, automatic = false) {
  if (saving) return null
  const source = detail(id)
  if (
    !source ||
    source.recording.to === null ||
    attempt.from >= attempt.to ||
    attempt.from < source.recording.from ||
    attempt.to > source.recording.to
  )
    return null
  const frames = source.frames.filter((row) => row.at >= attempt.from && row.at <= attempt.to)
  const key = automatic
    ? id
    : createHash('sha256')
        .update(JSON.stringify([id, attempt, actor]))
        .digest('hex')
        .slice(0, 32)
  const folder = automatic ? inbox : dataset
  const destination = join(folder, key)
  const staging = join(folder, '.' + key + '.pending')
  const register = () => {
    if (automatic) db.prepare("UPDATE candidates SET state='saved' WHERE recording=?").run(id)
    else
      db.prepare('INSERT OR IGNORE INTO attempts VALUES(?,?,?,?,?,?)').run(
        id,
        key,
        attempt.from,
        attempt.to,
        attempt.outcome,
        attempt.note,
      )
  }
  saving = true
  savingId = id
  let stagingReady = false
  try {
    const saved = await readFile(join(destination, 'manifest.json'), 'utf8').catch(() => null)
    if (saved) {
      register()
      return key
    }
    if (!frames.length || freeBytes() < minimumFree) return null
    // Interrupted exports never appear as published attempts.
    await rm(staging, { force: true, recursive: true })
    await mkdir(staging, { mode: 0o700 })
    stagingReady = true
    const paths = []
    for (const frame of frames) {
      const contents = jpeg.get(id, frame.view, frame.sequence)?.jpeg as Uint8Array | undefined
      if (!contents) throw Error('frame missing')
      const file = frame.view + '-' + frame.sequence + '.jpg'
      await writeFile(join(staging, file), contents, { flag: 'wx', mode: 0o600 })
      paths.push({ ...frame, file, sha256: createHash('sha256').update(contents).digest('hex') })
    }
    const outputStarts: (number | null)[] = [0, 0, 0, 0, 0]
    const trusted = source.recording.status === 'complete'
    for (const edge of source.outputs) {
      if (edge.to !== null && edge.to < attempt.from) outputStarts[edge.motor - 1] = edge.pwm
      else if (edge.from === null || edge.from <= attempt.from) outputStarts[edge.motor - 1] = null
    }
    const cutDuringOutput = outputStarts.some((pwm) => pwm !== null && pwm !== 0)
      ? true
      : outputStarts.includes(null)
        ? null
        : false
    const coverage = hasVideoCoverage(frames, attempt.from, attempt.to)
    const relevant = source.commands.filter((row) => row.at >= attempt.from && row.at <= attempt.to)
    const requests = new Set(relevant.map((row) => row.request).filter(Boolean))
    const joints = ['gripper', 'wrist', 'elbow', 'shoulder', 'base']
    if (trusted) {
      for (const [index, pwm] of outputStarts.entries()) {
        if (pwm === 0) continue
        const prior = source.commands.findLast(
          (row) =>
            row.at < attempt.from && row.command?.fields?.joint === joints[index] && row.command.fields.lease,
        )
        if (prior?.request) requests.add(prior.request)
      }
    }
    const commands = source.commands.filter(
      (row) => (row.at >= attempt.from && row.at <= attempt.to) || (row.request && requests.has(row.request)),
    )
    const outputs = source.outputs.filter(
      (edge) =>
        edge.from === null || edge.to === null || (edge.from <= attempt.to && edge.to >= attempt.from),
    )
    const manifest = {
      schema: 'motionbrain.manual_attempt.v1',
      id: key,
      source: id,
      collection: automatic ? 'automatic_candidate' : 'selected_attempt',
      actor,
      ...attempt,
      recordingStatus: source.recording.status,
      issues: source.recording.issues,
      videoCoverage: coverage,
      outputStarts: trusted ? outputStarts : null,
      cutDuringOutput: trusted ? cutDuringOutput : null,
      clock: 'gateway_unix_ms',
      controllerClock: source.clocks.filter(
        (row) => row.receivedAt >= attempt.from - 10_000 && row.sentAt <= attempt.to + 10_000,
      ),
      outputCursors: source.cursors,
      cameraClocks: { external: 'host_preview_source_estimate', gripper: 'request_to_receive_bounds' },
      frames: paths,
      commands,
      outputs,
    }
    await writeFile(join(staging, 'manifest.json'), JSON.stringify(manifest, null, 2) + '\n', {
      flag: 'wx',
      mode: 0o600,
    })
    await rename(staging, destination)
    stagingReady = false
    register()
    return key
  } finally {
    if (stagingReady) await rm(staging, { force: true, recursive: true }).catch(() => {})
    saving = false
    savingId = ''
  }
}

function scheduleCandidate() {
  if (closing || saving || scheduled) return
  scheduled = true
  setImmediate(() => {
    scheduled = false
    if (closing || saving) return
    void exportCandidate()
      .then((processed) => {
        if (closing) close()
        else if (processed) scheduleCandidate()
      })
      .catch(() => {
        // Leave a pending job available for recovery on the next worker startup.
        if (closing) close()
      })
  })
}

async function exportCandidate() {
  const row = db
    .prepare(`SELECT r.id,r.actor,r.first,r.last FROM candidates c
    JOIN recordings r ON r.id=c.recording WHERE c.state='pending' ORDER BY r.armAt LIMIT 1`)
    .get()
  if (!row) return false
  const id = String(row.id)
  const result = await save(
    id,
    { from: Number(row.first), to: Number(row.last), outcome: 'unknown', note: '' },
    String(row.actor),
    true,
  ).catch(() => null)
  if (!result) db.prepare("UPDATE candidates SET state='failed' WHERE recording=?").run(id)
  return true
}

function close() {
  closing = true
  if (saving) return
  db.close()
  port.close()
}

port.on(
  'message',
  async ({ key, message }: { key: number; message: RecordWrite | ArchiveRead | { type: 'close' } }) => {
    if (message.type === 'close') return close()
    try {
      let result: unknown
      switch (message.type) {
        case 'list':
          result = db
            .prepare('SELECT id FROM recordings ORDER BY armAt DESC LIMIT 100')
            .all()
            .map(({ id }) => summary(String(id)))
          break
        case 'detail': {
          const value = detail(message.id)
          result = value ? JSON.stringify(value) : null
          break
        }
        case 'jpeg':
          result = jpeg.get(message.id, message.view, message.sequence)?.jpeg ?? null
          break
        case 'save':
          result = await save(message.id, message.attempt, message.actor)
          break
        default:
          result = write(message)
      }
      port.postMessage({ key, result })
    } catch {
      switch (message.type) {
        case 'clock':
        case 'command':
        case 'cursor':
        case 'outputs':
        case 'frame':
          failedWrites.add(message.id)
          break
      }
      port.postMessage({ key, error: true })
    } finally {
      if (message.type === 'save') {
        if (closing && !saving) close()
        else scheduleCandidate()
      }
    }
  },
)

scheduleCandidate()

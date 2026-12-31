import { z } from 'zod'
import { test } from 'node:test'
import assert from 'node:assert/strict'
import { DatabaseSync } from 'node:sqlite'
import { mkdtemp, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { journal } from '../server/infrastructure/journal.ts'
import { statusReadFailure, isCurrentObservation } from '../contracts/incident.ts'

test('관측 기한은 미래와 경곗값을 제외한다', () => {
  assert.equal(isCurrentObservation(5000, 5001), false)
  assert.equal(isCurrentObservation(5000, 2801), true)
  assert.equal(isCurrentObservation(5000, 2800), false)
})

test('구형 장애와 표시 문구를 변경한 신규 장애에 같은 종결 규칙을 적용한다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-review-'))
  t.after(() => rm(dir, { recursive: true, force: true }))
  const path = join(dir, 'history.sqlite')
  const legacy = new DatabaseSync(path)
  legacy.exec(`
    CREATE TABLE events(id INTEGER PRIMARY KEY, at INTEGER, actor TEXT, session TEXT,
      kind TEXT, action TEXT, detail TEXT, request TEXT, duration INTEGER, context TEXT, incident INTEGER);
    CREATE TABLE incidents(event INTEGER PRIMARY KEY REFERENCES events(id), state TEXT DEFAULT 'open');
    INSERT INTO events(id,at,kind,action) VALUES(1,100,'fault','상태 조회');
    INSERT INTO incidents(event) VALUES(1);
  `)
  legacy.close()
  const store = journal(path)
  t.after(() => store.close())
  const recent = await store.run({
    type: 'append',
    event: {
      at: 100,
      actor: 'system',
      kind: 'fault',
      action: '제어기 상태 조회',
      code: statusReadFailure,
      detail: '지연',
    },
  })
  assert.ok(typeof recent === 'number')
  for (const id of [1, recent]) {
    const { event } = z
      .object({ event: z.object({ code: z.string() }) })
      .parse(await store.run({ type: 'inspect', id }))
    assert.equal(event.code, statusReadFailure)
    const resolve = (observedAt: number | null) =>
      store.run({
        type: 'review',
        id,
        actor: 'local',
        state: 'resolved',
        note: '확인',
        previous: 0,
        observedAt,
      })
    assert.deepEqual(await resolve(null), { blocked: true })
    assert.deepEqual(await resolve(100), { blocked: true })
    assert.deepEqual(await resolve(101), { conflict: false })
  }
})

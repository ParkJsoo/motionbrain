import { once } from 'node:events'
import { setTimeout as delay } from 'node:timers/promises'
import { Worker } from 'node:worker_threads'
import type { RecordWrite } from '../server/domain/recordings.ts'
import assert from 'node:assert/strict'
import { randomUUID } from 'node:crypto'
import { mkdtemp, readFile, rm, writeFile } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { test } from 'node:test'
import { alignOutputs } from '../server/domain/recordings.ts'
import { recordingArchive } from '../server/infrastructure/recordingArchive.ts'
import type { AppliedOutput, ClockSample } from '../contracts/recordings.ts'

const bootId = 'a'.repeat(32)

test('출력 부팅 시각의 32비트 순환을 정렬하고 충돌하는 시각 근거는 보류한다', () => {
  const entry: AppliedOutput = {
    sequence: 12,
    atMs: 4,
    actionOrdinal: 0,
    motor: 2,
    pwm: 30,
    reason: 'driver_write',
  }
  const clock: ClockSample = { bootId, atMs: 0xfffffffc, sentAt: 1000, receivedAt: 1004 }
  const second: ClockSample = { bootId, atMs: 8, sentAt: 1012, receivedAt: 1015 }
  assert.deepEqual(alignOutputs([entry], [clock, second]), [{ ...entry, from: 1005, to: 1014 }])
  assert.deepEqual(alignOutputs([entry], [clock, { ...second, sentAt: 1112, receivedAt: 1115 }]), [
    { ...entry, from: null, to: null },
  ])
})

test('시연 저장 워커 초기화 실패 시 여러 대기 작업을 안전하게 거부한다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-archive-fail-'))
  t.after(() => rm(dir, { recursive: true, force: true }))
  const file = join(dir, 'file')
  await writeFile(file, 'worker cannot create a dataset directory here')
  const archive = recordingArchive(file)
  t.after(() => archive.close())
  const id = randomUUID()
  const now = Date.now()
  archive.write({
    type: 'start',
    recording: {
      id,
      from: now,
      armAt: now,
      to: null,
      actor: 'test',
      status: 'recording',
      issues: [],
      candidate: null,
      attempts: [],
    },
  })
  archive.write({ type: 'end', id, to: now, issues: [] })
  await assert.rejects(archive.list(), /저장소/)
  assert.ok(archive.fault(id))
})

test('종료 전 서버가 정지해도 축 조작 시도와 보존된 프레임을 후보로 복구한다', async (t) => {
  const directory = await mkdtemp(join(tmpdir(), 'ops-candidate-resume-'))
  t.after(() => rm(directory, { recursive: true, force: true }))
  const worker = new Worker(new URL('../server/infrastructure/recordingWorker.ts', import.meta.url), {
    workerData: directory,
  })
  t.after(() => worker.terminate())
  async function write(message: RecordWrite) {
    const result = once(worker, 'message')
    worker.postMessage({ key: 1, message })
    const [reply] = await result
    assert.equal(reply.error, undefined)
  }
  const id = randomUUID()
  const from = Date.now() - 2000
  await write({
    type: 'start',
    recording: {
      id,
      from,
      actor: 'fixture',
      armAt: from + 100,
      to: null,
      status: 'recording',
      issues: [],
      candidate: null,
      attempts: [],
    },
  })
  for (const view of ['external', 'gripper'] as const) {
    await write({
      type: 'frame',
      id,
      frame: {
        view,
        sequence: 0,
        at: from,
        ingressMs: 20,
        receivedAt: from + 25,
        jpeg: Uint8Array.of(255, 216, 255, 217),
      },
    })
  }
  await write({
    type: 'command',
    id,
    command: {
      at: from + 400,
      kind: 'sent',
      action: 'M1 닫기',
      detail: '전송 요청',
      command: { path: '/joint', fields: { joint: 'gripper', action: 'close', lease: 'start' } },
    },
  })
  const stopped = once(worker, 'exit')
  worker.postMessage({ message: { type: 'close' } })
  assert.deepEqual(await stopped, [0])
  const archive = recordingArchive(directory)
  t.after(() => archive.close())
  let saved = false
  for (let i = 0; i < 50; i++) {
    const [row] = await archive.list()
    assert.equal(row.status, 'partial')
    if (row.candidate === 'saved') {
      saved = true
      break
    }
    await delay(20)
  }
  assert.ok(saved)
  const manifest = JSON.parse(
    await readFile(join(directory, 'dataset', 'inbox', id, 'manifest.json'), 'utf8'),
  )
  assert.equal(manifest.outcome, 'unknown')
  assert.equal(manifest.recordingStatus, 'partial')
  assert.equal(manifest.frames.length, 2)
  assert.equal(manifest.to, from + 400)
  assert.equal(manifest.commands[0].command.fields.lease, 'start')
  assert.ok(manifest.issues.includes('서버 종료로 기록 미완료'))
})

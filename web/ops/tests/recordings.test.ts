import assert from 'node:assert/strict'
import { randomUUID } from 'node:crypto'
import { mkdtemp, rm, writeFile } from 'node:fs/promises'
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
      attempts: [],
    },
  })
  archive.write({ type: 'end', id, to: now, issues: [] })
  await assert.rejects(archive.list(), /저장소/)
  assert.ok(archive.fault(id))
})

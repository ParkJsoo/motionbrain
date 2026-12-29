import assert from 'node:assert/strict'
import { createHash } from 'node:crypto'
import { test } from 'node:test'
import { matchedPair, reportSchema } from '../src/analysis.ts'

test('같은 쌍의 양쪽 ID와 JPEG 바이트가 명시된 두 관측과 일치해야 한다', async () => {
  const image = value => 'data:image/jpeg;base64,' + Buffer.from(value).toString('base64')
  const hash = value => createHash('sha256').update(value).digest('hex')
  const side = { frameId: 'side', image: image('a') }
  const near = { frameId: 'near', image: image('b') }
  const pair = { side, near }
  const row = { explicit: true, side: { frame_id: 'side', image_sha256: hash('a') },
    near: { frame_id: 'near', image_sha256: hash('b') } }
  assert.equal(await matchedPair(row, [pair]), pair)
  assert.equal(await matchedPair({ ...row, explicit: false }, [pair]), undefined)
  assert.equal(await matchedPair(row, [{ side, near: { ...near, frameId: 'other' } },
    { side: { ...side, frameId: 'different' }, near }]), undefined)
  for (const key of ['side','near']) {
    assert.equal(await matchedPair(row, [{ ...pair, [key]: { ...pair[key], image: image('c') } }]), undefined)
  }
})

test('시도 결과의 합과 분모 불일치, 이력 중복 집계를 거부한다', () => {
  const total = { source: 'recording', device: null, label: null, model: null,
    attempts: 1, succeeded: 0, failed: 0, aborted: 0, not_started: 0, held: 0,
    unresolved: 1, ongoing: 0, had_hold: 1, had_unknown: 1, interventions: 0, intervention_unreported: 1, success_without_output: 0, observations: 4, commands: 1 }
  const valid = changes => reportSchema.safeParse({ job_id: null, as_of: new Date().toISOString(),
    stops: [], rows: [], more: false, queued: 2, statistics: [{ ...total, ...changes }] }).success
  assert.ok(valid({}))
  assert.ok(valid({ device: 'arm', label: '팔'.repeat(319) + '🤖' }))
  assert.ok(!valid({ device: 'arm', label: '팔'.repeat(320) + '🤖' }))
  assert.ok(!valid({ failed: 1 }))
  assert.ok(!valid({ interventions: 1 }))
  assert.ok(!valid({ success_without_output: 1 }))
  assert.ok(!valid({ had_unknown: 2 }))
})

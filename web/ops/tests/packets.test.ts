import assert from 'node:assert/strict'
import { test } from 'node:test'
import { operationsPacket } from '../contracts/operations.ts'

const reading = { state: 'IDLE', off: true, pwm: [0, 0, 0, 0, 0], angle: null }
const health = {
  sample: { at: 1, elapsed: 2, reading },
  issue: '',
  operator: null,
  phase: null,
  cameras: { external: null, gripper: null },
  videoFault: '',
}

test('과거 기록의 라이트 결측만 허용하며 현재 관측의 형식은 엄격히 검사한다', () => {
  const item = {
    id: 1,
    at: 2,
    actor: 'system',
    kind: 'session',
    session: null,
    action: '연결',
    detail: '',
    request: null,
    duration: null,
    context: health,
    code: null,
    reviewer: null,
    incident: null,
    state: null,
  }
  const page = operationsPacket.parse({ type: 'query', result: { items: [item], more: false } })
  assert.equal(page.type, 'query')
  assert.equal(page.result.items[0].context?.sample?.reading.light, null)
  const live = { type: 'metrics', health, now: 2, observerKey: null }
  assert.equal(operationsPacket.safeParse(live).success, false)
  Object.assign(reading, { light: null })
  assert.equal(operationsPacket.safeParse(live).success, true)
  reading.pwm.pop()
  assert.equal(operationsPacket.safeParse(live).success, false)
})

test('충돌과 관측 미확인을 섞거나 알 수 없는 응답을 보내면 거부한다', () => {
  assert.equal(
    operationsPacket.safeParse({ type: 'review', result: { conflict: false, blocked: true } }).success,
    false,
  )
  assert.equal(operationsPacket.safeParse({ type: 'review', result: {} }).success, false)
  assert.equal(operationsPacket.safeParse({ type: 'unknown' }).success, false)
})

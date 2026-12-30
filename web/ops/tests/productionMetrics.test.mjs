import assert from 'node:assert/strict'
import { board } from '../src/productionProtocol.ts'
import { test } from 'node:test'
import { productionMetrics } from '../src/productionMetrics.ts'

function pair() {
  const events = []
  const add = (step, job_id, status, reason, detail = {}) => events.push({
    step, job_id, code: 'PAIR', status, reason, detail,
    cursor: events.length + 1, recorded_at: new Date(events.length * 1000).toISOString(),
  })
  add(1, null, 'queued', 'registered')
  add(1, 'a', 'assigned', 'fixture')
  add(1, 'a', 'running', 'dispatch_consumed')
  add(1, 'a', 'queued', 'step_verified', {
    duration_ms: 2400, transitions: { prepare: 1200, inspect: 1600, return: 2200, complete: 3000 },
  })
  add(2, 'b', 'assigned', 'fixture')
  add(2, 'b', 'running', 'dispatch_consumed')
  add(2, 'b', 'cancelling', 'cancel_requested')
  add(2, 'b', 'unresolved', 'cancel_after_dispatch')
  add(2, 'b', 'aborted', 'operator_closed_unknown')
  const steps = ['a','b'].map((id, i) => ({ code: 'PAIR', step: i + 1, job_id: id, arm: 'arm_' + id,
    released_at: events[i ? 8 : 3].recorded_at, state: i ? 'aborted' : 'succeeded' }))
  return { events, steps, orders: [{ status: 'aborted' }] }
}

test('중단 점유는 반납까지 포함하고 완료된 공정만 주기에 넣는다', () => {
  const m = productionMetrics(pair())
  assert.deepEqual(m.fixture, { assigned: 2, released: 2, verified: 1, cycle: 1800, wait: 1000, lease: 3000, missing: 0 })
  assert.equal(m.arm_b.cycle, null)
  assert.equal(m.arm_b.wait, 1000)
  assert.equal(m.arm_b.lease, 4000)
  assert.equal(m.blocks[0].first.cursor, 7)
  assert.equal(m.blocks[0].event.cursor, 8)
  assert.equal(m.rate, 0)
  assert.equal(m.closed, 1)
})

test('미결 점유는 평균에서 제외하고 원장 시각 역전이나 모의 근거 결측을 숨기지 않는다', () => {
  const b = pair()
  b.events.pop()
  b.events.splice(6, 1)
  b.steps[1].released_at = null
  b.steps[1].state = b.orders[0].status = 'unresolved'
  const m = productionMetrics(b)
  assert.equal(m.blocks[0].first.cursor, 8)
  assert.equal(m.arm_b.lease, null)
  assert.equal(m.arm_b.missing, 0)
  assert.equal(m.closed, 0)
  b.events[3].detail.transitions.return = 9999
  b.events[2].recorded_at = b.events[0].recorded_at
  const bad = productionMetrics(b)
  assert.equal(bad.rate, null)
  assert.equal(bad.fixture.cycle, null)
  assert.equal(bad.fixture.wait, null)
  assert.equal(bad.fixture.missing, 4)
})

test('처리량은 공정 수 대신 완료 주문 수와 실제 원장 구간을 사용한다', () => {
  const b = pair()
  b.events.splice(6)
  b.events.push({ ...b.events[3], job_id: 'b', step: 2, cursor: 7, status: 'completed',
    reason: 'return_verified', detail: {}, recorded_at: new Date(60000).toISOString() })
  b.orders[0].status = 'completed'
  b.steps[1].state = 'succeeded'
  b.steps[1].released_at = b.events.at(-1).recorded_at
  const m = productionMetrics(b)
  assert.equal(m.rate, 60)
  assert.equal(m.fixture.verified, 2)
  assert.equal(m.fixture.missing, 1)
  assert.equal(productionMetrics({ events: [], orders: [], steps: [] }).rate, null)
})

test('반납 시각으로 점유를 계산하며 종결 후 누락과 역전을 센다', () => {
  const b = pair()
  b.steps[0].released_at = new Date(3100).toISOString()
  assert.equal(productionMetrics(b).arm_a.lease, 2100)
  for (const stamp of [null, 'invalid', new Date(2999).toISOString()]) {
    b.steps[0].released_at = stamp
    const m = productionMetrics(b)
    assert.equal(m.arm_a.missing, 1)
    assert.equal(m.arm_a.lease, null)
  }
})

test('불완전한 과거 전이는 주기만 결측으로 두고 구독은 유지한다', () => {
  const event = pair().events[3]
  delete event.detail.transitions.inspect
  const parsed = board.shape.events.element.parse({ ...event, job_id: null, version: 4, actor: 'supervisor' })
  assert.equal(parsed.detail.transitions, undefined)
  assert.equal(parsed.detail.duration_ms, 2400)
})

import type { TestContext } from 'node:test'
import type { Fixture } from './manualFixture.ts'
import type { Report, Packet, Detail } from '../contracts/operations.ts'
import { test } from 'node:test'
import assert from 'node:assert/strict'
import { once } from 'node:events'
import { mkdtemp, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { report, operationsPacket } from '../contracts/operations.ts'
import { journal } from '../server/infrastructure/journal.ts'
import { setup, token } from './manualFixture.ts'

const all = { type: 'query', filter: 'all', text: '', before: 0, since: 0, until: 0 } as const

async function subscribe(t: TestContext, data: Fixture) {
  const ws = data.connect('/operations')
  t.after(() => ws.terminate())
  const queue: Packet[] = []
  let notify: (() => void) | undefined
  ws.on('message', (raw) => {
    queue.push(operationsPacket.parse(JSON.parse(raw.toString())))
    notify?.()
  })
  await once(ws, 'open')
  async function receive(
    request: unknown,
    accept: (packet: Packet) => unknown = (packet) => packet.type !== 'monitor' && packet.type !== 'metrics',
  ) {
    if (request) ws.send(JSON.stringify(request))
    while (!queue.some(accept))
      await new Promise<void>((resolve) => {
        notify = resolve
      })
    return queue.splice(queue.findIndex(accept), 1)[0]
  }
  async function exchange(
    request: Extract<Report, { type: 'query' }>,
  ): Promise<Extract<Packet, { type: 'query' }>>
  async function exchange(
    request: Extract<Report, { type: 'inspect' }>,
  ): Promise<{ type: 'inspect'; result: Detail }>
  async function exchange(request: Extract<Report, { type: 'review' }>): Promise<{
    type: 'review'
    result: { blocked: true; conflict?: never } | { conflict: boolean; blocked?: never }
  }>
  async function exchange(
    request: null,
    accept: (packet: Packet) => unknown,
  ): Promise<Extract<Packet, { type: 'monitor' }>>
  async function exchange(request: Report | null, accept?: (packet: Packet) => unknown) {
    const packet = await receive(request, accept)
    assert.equal(packet.type, request?.type ?? 'monitor')
    if (packet.type === 'inspect') assert.ok(packet.result)
    return packet
  }
  const first = await receive(
    { type: 'login', token },
    (packet) => packet.type === 'monitor' && packet.storage && (packet.health.sample || packet.health.issue),
  )
  assert.equal(first.type, 'monitor')
  return { ws, first, exchange, receive }
}

test('조회자는 상태와 장애만 보고 조작권과 처리 권한을 얻지 못한다', { timeout: 8000 }, async (t) => {
  const data = await setup(t)
  data.role = 'viewer'
  data.bootId = 'c'.repeat(32)
  const { ws, first, exchange, receive } = await subscribe(t, data)
  assert.equal(first.role, 'viewer')
  assert.equal(first.health.operator, null)
  assert.match(first.health.issue, /부팅/)
  const { result } = await exchange({ ...all, filter: 'active' })
  assert.equal(result.items.length, 1)
  assert.equal(
    (await receive({ type: 'review', previous: 0, id: result.items[0].id, state: 'ack', note: '점검' })).type,
    'error',
  )
  const closed = once(ws, 'close')
  ws.send(JSON.stringify({ type: 'arm' }))
  await closed
  assert.deepEqual(data.calls, [])
})

test('장애에 여러 진행 기록을 추가하고 중복 및 오래된 수정은 거부한다', { timeout: 8000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-'))
  t.after(() => rm(dir, { recursive: true, force: true }))
  const path = join(dir, 'events.sqlite')
  const db = journal(path)
  const at = Date.now()
  for (let n = 0; n < 42; n++)
    await db.run({
      type: 'append',
      event: { at, kind: 'session', actor: 'operator', action: '연결', detail: String(n) },
    })
  const id = await db.run({
    type: 'append',
    event: { at, kind: 'fault', actor: 'operator', action: '카메라', detail: '외부 지연' },
  })
  assert.ok(typeof id === 'number')
  db.close()
  const data = await setup(t, { path })
  const { first, exchange } = await subscribe(t, data)
  assert.equal(first.health.sample?.reading.off, true)
  const page = (await exchange(all)).result
  assert.equal(page.more, true)
  assert.equal(
    (await exchange({ ...all, before: page.items[page.items.length - 1].id })).result.items.length,
    3,
  )
  assert.equal((await exchange({ ...all, text: '외부', since: at, until: at })).result.items[0].id, id)
  const review = (state: 'ack' | 'resolved', previous = 0) =>
    exchange({ type: 'review', id, state, previous, note: '배선 확인' }).then((r) => r.result.conflict)
  const latest = async () => (await exchange({ type: 'inspect', id })).result.related.at(-1)?.id
  assert.equal(
    report.safeParse({ type: 'review', id, previous: 0, state: 'resolved', note: '  ' }).success,
    false,
  )
  const pending = (await exchange({ ...all, filter: 'open' })).result.items
  assert.equal(pending[0].reviewer, null)
  assert.equal(await review('ack'), false)
  assert.equal(await review('ack'), true)
  const firstNote = await latest()
  assert.equal(await review('ack', firstNote), false)
  assert.equal(await review('resolved', firstNote), true)
  const updated = (await exchange({ ...all, filter: 'ack', text: 'local' })).result.items
  assert.equal(updated[0].reviewer, 'local')
  assert.equal((await exchange({ ...all, filter: 'open' })).result.items.length, 0)
  assert.equal(await review('resolved', await latest()), false)
  assert.equal(await review('resolved', await latest()), true)
  const detail = (await exchange({ type: 'inspect', id })).result
  assert.equal(detail.event.state, 'resolved')
  assert.deepEqual(
    detail.related.map((r) => r.actor),
    ['local', 'local', 'local'],
  )
  assert.equal((await exchange({ ...all, filter: 'active' })).result.items.length, 0)
  assert.deepEqual(data.calls, [])
})

test(
  '실제 전송 경로의 요청과 응답을 연결하고 장치 토큰이나 영상 키를 기록하지 않는다',
  { timeout: 8000 },
  async (t) => {
    const data = await setup(t)
    const { exchange } = await subscribe(t, data)
    const ws = data.connect('/manual')
    t.after(() => ws.terminate())
    await once(ws, 'open')
    ws.send(JSON.stringify({ type: 'login', token }))
    const [initial] = await once(ws, 'message')
    const { mediaKey } = JSON.parse(initial)
    ws.send(JSON.stringify({ type: 'stop' }))
    for (;;) {
      const [frame] = await once(ws, 'message')
      if (JSON.parse(frame).phase === 'idle') break
    }
    const rows = (await exchange({ ...all, filter: 'commands' })).result.items
    assert.deepEqual(
      rows.map((r) => r.kind),
      ['verified', 'accepted', 'sent'],
    )
    assert.ok(rows.every((row) => row.request === rows[0].request))
    for (const { id } of rows) {
      const { related } = (await exchange({ type: 'inspect', id })).result
      assert.deepEqual(
        related.map((row) => row.kind),
        ['sent', 'accepted', 'verified'],
      )
    }
    assert.ok(rows[1].request && Number.isInteger(rows[1].duration))
    assert.ok(rows.every((r) => r.actor === 'local' && r.session === rows[0].session))
    assert.equal(rows[0].context?.sample?.reading.off, true)
    for (const secret of [mediaKey, token, 'fixture-device-key'])
      assert.ok(!JSON.stringify(rows).includes(secret))
    assert.deepEqual(
      data.calls.map((p) => p.cmd),
      ['stop'],
    )
  },
)

test('상태 조회 실패가 계속되면 장애를 종결할 수 없다', { timeout: 8000 }, async (t) => {
  const data = await setup(t)
  data.bootId = 'f'.repeat(32)
  const { exchange } = await subscribe(t, data)
  const { id } = (await exchange({ ...all, filter: 'active' })).result.items[0]
  const review = () => exchange({ type: 'review', id, state: 'resolved', previous: 0, note: '부팅 확인' })
  assert.equal((await review()).result.blocked, true)
  assert.equal((await exchange({ type: 'inspect', id })).result.event.state, 'open')
  data.bootId = 'b'.repeat(32)
  await exchange(null, (packet) => packet.type === 'monitor' && packet.health.sample)
  assert.equal((await review()).result.conflict, false)
  const { result } = await exchange({ type: 'inspect', id })
  assert.equal(result.event.state, 'resolved')
  assert.equal(result.related.length, 1)
})

test(
  '연속된 조회 시간 초과는 한 장애로 기록하고 정상 수신 뒤 재발을 구분한다',
  { timeout: 10000 },
  async (t) => {
    const data = await setup(t)
    data.stall = '/actions'
    const { exchange } = await subscribe(t, data)
    await exchange(null, (p) => p.type === 'monitor' && p.health.issue && data.reads.length >= 3)
    assert.equal((await exchange({ ...all, filter: 'fault' })).result.items.length, 1)
    data.stall = null
    await exchange(null, (p) => p.type === 'monitor' && p.health.sample)
    data.stall = '/status'
    await exchange(null, (p) => p.type === 'monitor' && p.health.issue.includes('/status'))
    assert.equal((await exchange({ ...all, filter: 'fault' })).result.items.length, 2)
  },
)

test(
  '현황 전용 조회는 550ms를 수용하고 한 주기가 1초를 넘으면 이전 관측을 지운다',
  { timeout: 7500 },
  async (t) => {
    const data = await setup(t)
    data.readDelay = { '/status': 550 }
    const { first, exchange } = await subscribe(t, data)
    assert.ok(first.health.sample?.reading.off)
    assert.ok(first.health.sample.elapsed >= 550)
    data.readDelay = { '/actions': 390, '/status': 390, '/manual_leases': 390 }
    const result = await exchange(null, (p) => p.type === 'monitor' && p.health.issue)
    assert.match(result.health.issue, /운영 현황 전체 1000ms/)
    assert.equal(result.health.sample, null)
    assert.deepEqual(data.calls, [])
  },
)

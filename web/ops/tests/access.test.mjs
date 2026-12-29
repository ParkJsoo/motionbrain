import assert from 'node:assert/strict'
import { randomBytes, randomUUID } from 'node:crypto'
import { once } from 'node:events'
import { createServer } from 'node:http'
import { test } from 'node:test'
import { WebSocket } from 'ws'
import { authenticate } from '../access.mjs'
import { decision } from '../src/simProtocol.ts'
import { gateway } from '../gateway.mjs'

const login = () => ({ type: 'login', token: randomBytes(32).toString('hex') })

async function setup(t) {
  const control = { role: 'operator', fail: false, key: login().token, events: [] }
  const server = createServer(async (req, res) => {
    const role = control.role
    res.setHeader('Content-Type', 'application/json')
    if (req.url === '/v1/me') return res.end(JSON.stringify({ actor: 'demo', role }))
    if (req.method === 'GET') return res.end('[]')
    if (req.headers['x-simulation-gateway'] !== control.key) return res.writeHead(403).end()
    if (control.fail && req.url.endsWith('/decisions')) return res.writeHead(503).end()
    let data = ''
    for await (const part of req) data += part
    if (req.url.endsWith('/events')) {
      const event = JSON.parse(data)
      control.events.push(event)
      return res.end(JSON.stringify({ position: event.position }))
    }
    res.end(JSON.stringify({
      ...JSON.parse(data), actor: 'demo', actor_role: role, id: 1, allowed: true,
      request_key: control.wrongKey ? randomUUID() : req.headers['idempotency-key'],
      recorded_at: new Date().toISOString(),
    }))
  })
  server.listen(0, '127.0.0.1')
  await once(server, 'listening')
  t.after(() => server.close())
  control.port = server.address().port
  return control
}

test('기존 API가 저장한 버전 비트 없는 UUID도 감사 이력에서 읽는다', () => {
  const row = {
    id: 1, recorded_at: '2026-12-29T00:00:00Z', actor: 'demo', actor_role: 'viewer',
    action: { kind: 'arm' }, allowed: false,
    request_key: '00000000-0000-0000-0000-000000000001',
    console_id: '00000000-0000-0000-0000-000000000002',
  }
  assert.deepEqual(decision.parse(row), row)
  assert.equal(decision.safeParse({ ...row, request_key: 'invalid' }).success, false)
})

test('역할 변경과 요청 키가 다른 허용 응답을 거부한다', async t => {
  const api = await setup(t)
  const access = await authenticate('http://127.0.0.1:' + api.port + '/v1', login(), api.key)
  api.wrongKey = true
  await assert.rejects(access.authorize({ kind: 'arm' }, randomUUID()))
  api.role = 'viewer'
  await assert.rejects(access.verify())
})

test('감사 서버 장애 중 새 출력을 거부하고 기존 출력에 대한 다른 콘솔의 STOP은 적용한다',
  { timeout: 8000 }, async t => {
    const api = await setup(t)
    const relay = gateway({ dist: 'tests', audited: true, apiPort: api.port, gatewayKey: api.key })
    t.after(relay.close)
    relay.server.listen(0, '127.0.0.1')
    await once(relay.server, 'listening')
    const host = '127.0.0.1:' + relay.server.address().port
    const open = path => new WebSocket('ws://' + host + path, { origin: 'http://' + host })
    assert.match((await once(open('/simulation'), 'error'))[0].message, /403/)
    async function connect() {
      const ws = open('/authorized')
      const send = data => ws.send(JSON.stringify(data))
      let seq = 0, snapshot, confirm
      ws.on('message', data => {
        const packet = JSON.parse(data)
        if (packet.type === 'receipt') confirm = packet.confirm
        if (packet.type !== 'simulation') return
        snapshot = packet
        if (snapshot.owner === snapshot.client) send({ type: 'pulse', ticket: snapshot.ticket, confirm })
        confirm = undefined
      })
      async function wait(check) {
        while (!snapshot || !check(snapshot)) await once(ws, 'message')
      }
      await once(ws, 'open')
      send(login())
      await wait(() => true)
      return {
        ws, wait, current: () => snapshot,
        command: action => send({ type: 'request', seq: ++seq, action,
          ticket: action.kind === 'stop' ? snapshot.stopTicket : snapshot.ticket }),
      }
    }
    const a = await connect(), b = await connect()
    a.command({ kind: 'claim', mode: 'automatic' })
    await a.wait(s => s.owner === s.client)
    a.command({ kind: 'arm' })
    await a.wait(s => s.armed)
    a.command({ kind: 'cycle' })
    await b.wait(s => s.motion?.phase === 'active')
    api.fail = true
    b.command({ kind: 'stop' })
    await a.wait(s => s.stopped)
    assert.equal(a.current().motion, null)
    assert.equal(a.current().outputs, 1)
    a.ws.close()
    const observer = await connect(), c = await connect()
    await c.wait(s => !s.owner)
    api.fail = false
    c.command({ kind: 'claim', mode: 'automatic' })
    await c.wait(s => s.owner === s.client)
    c.command({ kind: 'arm' })
    await c.wait(s => s.armed)
    api.fail = true
    const close = once(c.ws, 'close')
    c.command({ kind: 'cycle' })
    await close
    await observer.wait(s => !s.owner && s.revision >= 7)
    assert.equal(observer.current().outputs, 1)
    observer.ws.close()
  })

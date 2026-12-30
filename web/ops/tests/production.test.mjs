import assert from 'node:assert/strict'
import { randomUUID } from 'node:crypto'
import { once } from 'node:events'
import { mkdtempSync, rmdirSync } from 'node:fs'
import { createServer } from 'node:http'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { test } from 'node:test'
import { WebSocket } from 'ws'
import { gateway } from '../gateway.mjs'
import { productionChannel } from '../production.mjs'

test('생산 구독은 계정과 원장을 격리하고 응답이 사라진 쓰기를 재시도하지 않는다', { timeout: 10000 }, async t => {
  const dist = mkdtempSync(join(tmpdir(), 'mb-order-'))
  const path = join(dist, 'api')
  const writes = []
  const token = 'b'.repeat(64)
  const site = { run: randomUUID(), epoch: randomUUID() }
  const body = { ...site, action: 'start', cursor: 0, code: 'LOT' }
  const key = randomUUID()
  const snapshot = { ...site, cursor: 0, offer: null, orders: [], steps: [], events: [], private: token }
  let role = 'viewer'
  const api = createServer(async (req, res) => {
    if (req.headers.authorization !== 'Bearer ' + token) return res.writeHead(401).end()
    if (req.url === '/v1/me') return res.end(JSON.stringify({ actor: role, role }))
    if (req.url === '/v1/production' && req.method === 'GET') return res.end(JSON.stringify(snapshot))
    let raw = ''
    for await (const chunk of req) raw += chunk
    writes.push([req.method, req.url, req.headers['idempotency-key'], JSON.parse(raw)])
    res.destroy()
  })
  api.listen(path)
  await once(api, 'listening')
  const production = productionChannel(path)
  assert.throws(() => gateway({ dist, production, simulate: true }))
  assert.throws(() => gateway({ dist, production, fleet: {} }))
  const relay = gateway({ dist, production })
  t.after(async () => {
    relay.close()
    api.closeAllConnections()
    await new Promise(done => api.close(done))
    rmdirSync(dist)
  })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  const url = origin.replace('http:', 'ws:') + '/production'
  const wrong = new WebSocket(url, { origin: 'http://other.example' })
  assert.match((await once(wrong, 'error'))[0].message, /403/)
  async function connect(as) {
    role = as
    const ws = new WebSocket(url, { origin })
    await once(ws, 'open')
    ws.on('message', raw => assert.ok(!raw.toString().includes(token)))
    if (as) {
      const ready = new Promise(resolve => ws.on('message', raw => {
        if (JSON.parse(raw).type === 'snapshot') resolve()
      }))
      ws.send(JSON.stringify({ type: 'login', token }))
      await ready
    }
    return ws
  }
  async function rejected(as, command) {
    const ws = await connect(as)
    const closed = once(ws, 'close')
    ws.send(JSON.stringify({ type: 'command', key, body: command }))
    assert.equal((await closed)[0], 1008)
  }
  await rejected(null, body)
  await rejected('viewer', body)
  await rejected('operator', { ...site, action: 'abort', code: 'LOT', version: 1 })
  await rejected('operator', { ...body, topic: '/other' })
  await rejected('admin', { ...body, epoch: randomUUID() })
  assert.deepEqual(writes, [])
  await rejected('operator', body)
  const restored = await connect('operator')
  const closed = once(restored, 'close')
  snapshot.epoch = randomUUID()
  assert.equal((await closed)[0], 1008)
  assert.deepEqual(writes, [['POST', '/v1/production', key, body]])
})

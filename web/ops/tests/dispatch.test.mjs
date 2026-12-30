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
import { fleetRelay, parseOffice } from '../fleet.mjs'
import { dispatchChannel } from '../dispatch.mjs'

test('배차 채널은 인증·권한·고정 경로를 검사하고 요청을 재전송하지 않는다', { timeout: 8000 }, async t => {
  const dist = mkdtempSync(join(tmpdir(), 'mb-test-'))
  const path = join(dist, 'api')
  const writes = []
  const token = 'a'.repeat(64)
  const mission = randomUUID(), key = randomUUID(), run_id = randomUUID()
  const issue = { type: 'register', key, run_id, scenario_id: 'office_patrol' }
  const cancel = { type: 'cancel', key: randomUUID(), mission, version: 2 }
  const resolve = { ...cancel, key: randomUUID(), type: 'resolve', reason: 'outcome_unknown' }
  let role = 'viewer'
  const api = createServer(async (req, res) => {
    if (req.headers.authorization !== 'Bearer ' + token) return res.writeHead(401).end()
    if (req.method === 'GET' && req.url === '/v1/me') return res.end(JSON.stringify({ actor: role, role }))
    let body = ''
    for await (const chunk of req) body += chunk
    writes.push([req.method, req.url, req.headers['idempotency-key'], JSON.parse(body)])
    if (req.url.endsWith('/cancel')) return res.destroy()
    res.end(JSON.stringify({ mission_id: mission, version: 1, state: 'queued', private: token }))
  })
  api.listen(path)
  await once(api, 'listening')
  const relay = gateway({ dist, fleet: fleetRelay(async () => ({}), dispatchChannel(path)) })
  t.after(async () => {
    relay.close()
    api.closeAllConnections()
    await new Promise(done => api.close(done))
    rmdirSync(dist)
  })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  const url = origin.replace('http:', 'ws:') + '/fleet-control'
  const wrong = new WebSocket(url, { origin: 'http://other.example' })
  assert.match((await once(wrong, 'error'))[0].message, /403/)
  async function send(ws, msg, event = 'message') {
    const response = once(ws, event)
    ws.send(JSON.stringify(msg))
    const [raw] = await response
    if (event === 'close') return assert.equal(raw, 1008)
    assert.ok(!raw.toString().includes(token))
    return JSON.parse(raw)
  }
  async function connect(as) {
    role = as
    const ws = new WebSocket(url, { origin })
    await once(ws, 'open')
    if (as) assert.equal((await send(ws, { type: 'login', token })).user.role, as)
    return ws
  }
  await send(await connect(), issue, 'close')
  await send(await connect('viewer'), issue, 'close')
  const op = await connect('operator')
  for (const extra of [{ topic: '/other' }, { scenario_id: 'custom' }, { key: '' }]) {
    assert.equal((await send(op, { ...issue, ...extra })).type, 'error')
  }
  assert.equal((await send(op, issue)).key, key)
  assert.equal((await send(op, cancel)).type, 'error')
  await send(op, resolve, 'close')
  assert.equal((await send(await connect('admin'), resolve)).key, resolve.key)
  const base = '/v1/fleet/missions'
  assert.deepEqual(writes, [
    ['POST', base, key, { run_id, scenario_id: issue.scenario_id }],
    ['POST', base + '/' + mission + '/cancel', cancel.key, { version: 2 }],
    ['POST', base + '/' + mission + '/resolve', resolve.key, { version: 2, reason: resolve.reason }],
  ])
})

test('잘못된 지도는 원장과 분리하고 잘못된 원장 자체는 거부한다', () => {
  const report = { run_id: randomUUID(), mission: null, fresh: true, frame: {}, events: [], observation_error: false }
  assert.deepEqual(parseOffice(report), { ...report, fresh: false, frame: null, observation_error: true })
  assert.throws(() => parseOffice({ ...report, mission: {} }))
})

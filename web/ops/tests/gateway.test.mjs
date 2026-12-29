import assert from 'node:assert/strict'
import { once } from 'node:events'
import { createServer } from 'node:http'
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs'
import { join } from 'node:path'
import { tmpdir } from 'node:os'
import { test } from 'node:test'
import { setTimeout as wait } from 'node:timers/promises'
import { WebSocket } from 'ws'
import { gateway, viewer } from '../gateway.mjs'
import { boardSchema } from '../src/protocol.ts'

const token = 'a'.repeat(64)
const empty = { cursor: 'a'.repeat(36) + ':0', jobs: [],
  totals: { devices: 0, jobs: 0, running: 0, queued: 0, incidents: 0, warnings: 0 }, warnings: [] }

async function setup(t, handle) {
  const api = createServer(handle)
  api.listen(0, '127.0.0.1')
  await once(api, 'listening')
  const dist = mkdtempSync(join(tmpdir(), 'ops-test-'))
  mkdirSync(join(dist, 'keys'))
  writeFileSync(join(dist, 'actors.json'), JSON.stringify({ admin: { role: 'admin', token } }))
  writeFileSync(join(dist, 'keys', 'app_password'), 'fixture')
  writeFileSync(join(dist, 'keys', 'actors.json'), 'fixture')
  const relay = gateway({ token, apiPort: api.address().port, dist })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  t.after(() => {
    relay.close()
    api.close()
    api.closeAllConnections()
    rmSync(dist, { recursive: true, force: true })
  })
  const host = '127.0.0.1:' + relay.server.address().port
  return { origin: 'http://' + host, url: 'ws://' + host + '/live', dist }
}

test('다른 출처와 쓰기 요청을 거부하고 비밀을 브라우저에 노출하지 않는다', async t => {
  const requests = []
  const { origin, url, dist } = await setup(t, (req, res) => {
    requests.push([req.method, req.url, req.headers.authorization === 'Bearer ' + token])
    res.end(JSON.stringify({ ...empty, token }))
  })
  assert.throws(() => viewer(dist, 'admin'))
  const blocked = new WebSocket(url, { origin: 'https://example.invalid' })
  assert.match((await once(blocked, 'error'))[0].message, /403/)
  assert.equal((await fetch(origin + '/v1/jobs', { method: 'POST' })).status, 403)
  for (const path of ['/actors.json', '/keys/actors.json', '/keys/app_password', '/keys%2Factors.json']) {
    assert.equal((await fetch(origin + path)).status, 404)
  }
  assert.deepEqual(requests, [])
  const ws = new WebSocket(url, { origin })
  assert.deepEqual(JSON.parse((await once(ws, 'message'))[0].toString()), { type: 'snapshot', board: empty })
  ws.send('{"type":"command"}')
  assert.equal((await once(ws, 'close'))[0], 1008)
  assert.ok(requests.every(([method, path, authorized]) => authorized && method === 'GET' && path.startsWith('/v1/monitor')))
})

test('여러 구독자는 단일 조회를 공유하고 장애 후 전체 스냅샷으로 복구한다', {timeout: 6000}, async t => {
  let count = 0
  let mode = 'ok'
  const { origin, url } = await setup(t, (req, res) => {
    count++
    if (mode === 'fail') return res.writeHead(503).end()
    if (req.url.includes('since=')) return res.writeHead(204).end()
    res.end(JSON.stringify(empty))
  })
  const listen = () => {
    const ws = new WebSocket(url, { origin })
    const frames = []
    ws.on('message', raw => frames.push(JSON.parse(raw.toString()).type))
    return { ws, frames }
  }
  const clients = Array.from({ length: 10 }, listen)
  while (!clients.every(c => c.frames.includes('snapshot'))) await wait(10)
  await wait(200)
  assert.ok(count < 10)
  mode = 'fail'
  while (!clients.every(c => c.frames.includes('unavailable'))) await wait(10)
  const late = listen()
  while (!late.frames.length) await wait(10)
  assert.equal(late.frames[0], 'unavailable')
  mode = 'ok'
  while (!late.frames.includes('snapshot')) await wait(10)
  for (const c of clients) {
    assert.equal(c.frames.filter(f => f === 'snapshot').length, 2)
    assert.ok(c.frames.indexOf('unavailable') > c.frames.indexOf('snapshot'))
    assert.ok(c.frames.lastIndexOf('unavailable') < c.frames.lastIndexOf('snapshot'))
    c.ws.close()
  }
  late.ws.close()
  await wait(200)
  const final = count
  await wait(150)
  assert.equal(count, final)
})

test('잘못된 작업 상태나 누락된 목록을 빈 상태로 표시하지 않는다', () => {
  assert.equal(boardSchema.safeParse({ ...empty, totals: { ...empty.totals, jobs: 1 } }).success, false)
  assert.equal(boardSchema.safeParse({ ...empty, jobs: [{ state: 'live' }] }).success, false)
})

test('분석 조회는 같은 출처와 허용된 검색 조건만 전달하고 응답을 검증한다', async t => {
  const requests = []
  const data = { job_id: null, as_of: new Date().toISOString(), queued: 0, more: false, stops: [], rows: [], statistics: [] }
  const { origin } = await setup(t, (req, res) => {
    requests.push([req.method, req.url, req.headers.authorization === 'Bearer ' + token])
    res.end(JSON.stringify({ ...data, token }))
  })
  const headers = { 'Sec-Fetch-Site': 'same-origin', 'X-Ops-Read': 'analysis' }
  const get = (query, h = headers) => fetch(origin + '/analysis?' + query, { headers: h })
  assert.equal((await get('', { ...headers, 'Sec-Fetch-Site': 'cross-site' })).status, 403)
  assert.equal((await get('', { 'Sec-Fetch-Site': 'same-origin' })).status, 403)
  for (const query of ['before=3&before=2', 'before=0', 'job_id=other', 'token=bad']) {
    assert.equal((await get(query)).status, 400)
  }
  const result = await get('before=5')
  assert.equal(result.headers.get('cache-control'), 'no-store')
  assert.deepEqual(await result.json(), data)
  assert.deepEqual(requests, [['GET','/v1/analysis?before=5',true]])
  assert.equal((await get('job_id=da08bdea-d19f-49fe-a731-640aa1b4adf0')).status, 503)
  data.queued = -1
  assert.equal((await get('')).status, 503)
})

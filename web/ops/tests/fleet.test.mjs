import assert from 'node:assert/strict'
import { once } from 'node:events'
import { test } from 'node:test'
import { mkdtempSync, rmdirSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { setTimeout as wait } from 'node:timers/promises'
import { WebSocket } from 'ws'
import { advance, doors, fleetFrame, missionAt, position } from '../src/fleetProtocol.ts'
import { gateway } from '../gateway.mjs'
import { fleetRelay } from '../fleet.mjs'

const sample = (at, seq) => ({ at, stamp: at, seq, pose: [1, 2, 0] })
const data = {
  duration: 10000, dropped: 0, events: [], plans: [],
  poses: { tinyRobot1: [sample(1, 1), sample(3000, 3)], tinyRobot2: [sample(10, 2)] },
  graph: { vertices: [{ name: 'A', point: [0, 1] }], lanes: [],
    doors: Object.fromEntries(doors.map(d => [d, [[1, 1], [1, 2]]])) },
}
const tick = { instance: 'a'.repeat(32), run_id: 'd'.repeat(32), map_hash: 'b'.repeat(64),
  at: 3456, event_cursor: 0, pose_seq: { tinyRobot1: 3, tinyRobot2: 2 } }
const full = { ...tick, recording: data }

test('기체별 원시각으로 만료를 판별하고 관측 공백을 직선으로 잇지 않는다', () => {
  assert.equal(position(data, 'tinyRobot1', 0).last, undefined)
  assert.equal(position(data, 'tinyRobot1', 2999).last.stamp, 1)
  assert.equal(position(data, 'tinyRobot1', 3456).stale, false)
  assert.equal(position(data, 'tinyRobot1', 3456).trails.length, 2)
  assert.equal(position(data, 'tinyRobot2', 3456).stale, true)
  const broken = structuredClone(full)
  broken.recording.poses.tinyRobot1[1].stamp = 1
  assert.equal(fleetFrame.safeParse(broken).success, false)
})

test('세대 변경에는 전체 기록이 필요하고 시간·기체 순번·사건 역행은 버린다', () => {
  const current = advance(undefined, fleetFrame.parse(full))
  for (const late of [{ at: 3000 }, { event_cursor: 1 }, { pose_seq: { tinyRobot1: 2, tinyRobot2: 2 } }]) {
    assert.throws(() => advance(current, { ...tick, ...late }))
  }
  assert.throws(() => advance(current, { ...tick, map_hash: 'e'.repeat(64) }))
  const fresh = { ...tick, instance: '1'.repeat(32), at: 0, pose_seq: { tinyRobot1: 0, tinyRobot2: 0 } }
  assert.throws(() => advance(undefined, { ...full, pose_seq: fresh.pose_seq }), /시계 불일치/)
  assert.throws(() => advance(current, fresh))
  assert.equal(advance(current, { ...fresh, recording: data }).at, 0)
  assert.throws(() => advance(current, { ...tick, at: 11000 }))
})

test('늦은 플릿 확정은 이미 시작된 임무를 배차 단계로 되돌리지 않는다', () => {
  const events = ['requested', 'accepted', 'underway', 'dispatched', 'completed'].map((type, i) =>
    ({ type, at: i, mission: 'delivery', ...(i === 2 || i === 4 ? { robot: 'tinyRobot2' } : {}) }))
  assert.equal(missionAt(events, 'delivery', 1).robot, undefined)
  assert.equal(missionAt(events, 'delivery', 3).status, 'underway')
  assert.equal(missionAt(events, 'delivery', 4).status, 'completed')
})

test('한 조회를 공유하고 연결 회복 때 전체 기록을 다시 보낸다', { timeout: 7000 }, async t => {
  let reads = 0, failure = false
  const dist = mkdtempSync(join(tmpdir(), 'fleet-test-'))
  t.after(() => rmdirSync(dist))
  const relay = gateway({ dist, fleet: fleetRelay(async known => {
    reads++
    if (failure) throw Error('unavailable')
    return known ? tick : full
  }) })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  t.after(() => relay.close())
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  const url = origin.replace('http:', 'ws:')
  for (const [path, from] of [['/fleet', 'http://unknown.test'], ['/live', origin],
    ['/fleet?run=file', origin], ['/simulation', origin], ['/authorized', origin], ['/fleet-control', origin]]) {
    const rejected = new WebSocket(url + path, { origin: from })
    assert.match((await once(rejected, 'error'))[0].message, /403/)
  }
  const clients = Array.from({ length: 5 }, () => {
    const ws = new WebSocket(url + '/fleet', { origin })
    const frames = []
    ws.on('message', raw => frames.push(JSON.parse(raw)))
    return { ws, frames }
  })
  const all = async condition => {
    for (let i = 0; i < 150; i++) {
      if (clients.every(({ frames }) => condition(frames))) return
      await wait(20)
    }
    assert.fail('구독 시간 초과')
  }
  await all(frames => frames.length >= 2)
  assert.ok(reads < clients.length)
  assert.ok(clients.every(c => c.frames[0].recording && !c.frames[1].recording))
  failure = true
  await all(frames => frames.at(-1)?.unavailable)
  failure = false
  await all(frames => frames.filter(f => f.recording).length === 2)
  const { ws } = clients[0]
  ws.send('{"command":"dispatch"}')
  assert.equal((await once(ws, 'close'))[0], 1008)
  for (const c of clients) c.ws.close()
})

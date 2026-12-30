import assert from 'node:assert/strict'
import { once } from 'node:events'
import { test } from 'node:test'
import { randomUUID } from 'node:crypto'
import { setTimeout as delay } from 'node:timers/promises'
import { WebSocket } from 'ws'
import { setup, token } from './manualFixture.mjs'
import { manualView } from '../src/manualProtocol.ts'

async function until(test) {
  for (let i = 0; i < 180; i++) {
    if (test()) return
    await delay(15)
  }
  assert.fail('상태 전환 대기 만료')
}

async function open(t, data) {
  const ws = new WebSocket(data.url, { origin: data.origin })
  t.after(() => ws.terminate())
  const peer = {
    ws, send: packet => ws.send(JSON.stringify(packet)), pulse: true,
    wait: phase => until(() => peer.view?.phase === phase),
    arm: () => peer.send({ type: 'arm', ticket: peer.view.ticket }),
    press(axis = 2, side = 0) {
      peer.held = randomUUID()
      peer.send({ type: 'press', ticket: peer.view.ticket, id: peer.held, axis, side })
    },
  }
  ws.on('message', raw => {
    const view = manualView.parse(JSON.parse(raw))
    peer.view = view
    if (peer.pulse) peer.send({ type: 'pulse', ticket: view.ticket, held: peer.held ?? null, percent: 40 })
  })
  await once(ws, 'open')
  peer.closed = once(ws, 'close')
  peer.send({ type: 'login', token })
  return peer
}

async function armed(t, data) {
  const peer = await open(t, data)
  await peer.wait('idle')
  peer.arm()
  await peer.wait('armed')
  return peer
}

test('다른 출처, 조회자, 이전 펌웨어 및 다른 부팅에서는 명령을 전송하지 않는다', async t => {
  const data = await setup(t)
  const blocked = new WebSocket(data.url, { origin: 'https://example.invalid' })
  assert.match((await once(blocked, 'error'))[0].message, /403/)
  data.role = 'viewer'
  await (await open(t, data)).closed
  assert.deepEqual(data.reads, [])
  data.role = 'admin'
  data.legacy = true
  await (await open(t, data)).closed
  data.legacy = false
  data.bootId = 'e'.repeat(32)
  await (await open(t, data)).closed
  assert.deepEqual(data.calls, [])
})

test('동시 점유 거부와 응답 중단 시 DISARM, 재접속 시 자동 시작 금지', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  await (await open(t, data)).closed
  peer.press()
  await until(() => data.calls.some(p => p.lease === 'renew'))
  peer.pulse = false
  await peer.closed
  await until(() => data.calls.at(-1)?.cmd === 'disarm')
  await delay(100)
  const second = await open(t, data)
  await second.wait('idle')
  assert.equal(data.calls.filter(p => p.lease === 'start').length, 1)
  assert.equal(data.calls.filter(p => p.cmd === 'arm').length, 1)
})

for (const failure of ['start', 'renew', 'badLease', 'stopMismatch']) {
  test('유실·불일치 후 재실행 차단 ' + failure, async t => {
    const data = await setup(t)
    const peer = await armed(t, data)
    data.drop = failure
    data.badLease = failure === 'badLease'
    peer.press()
    if (failure === 'stopMismatch') {
      await peer.wait('running')
      data.stopMismatch = true
      peer.send({ type: 'release' })
    }
    await peer.closed
    assert.equal(data.calls.filter(p => p.lease === 'start').length, 1)
    assert.equal(data.calls.filter(p => p.cmd === 'disarm').length, 1)
    assert.equal(peer.view.phase, 'failed')
    if (failure === 'stopMismatch') assert.equal(peer.view.reading, null)
  })
}

test('시작 조회 중 해제하면 늦게 도착한 관측으로 구동하지 않는다', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  let resume
  data.waitLease = new Promise(resolve => { resume = resolve })
  const before = data.reads.length
  peer.press()
  await until(() => data.reads.length > before)
  peer.send({ type: 'release' })
  await until(() => data.calls.some(p => p.action === 'stop'))
  resume()
  await peer.wait('armed')
  assert.ok(!data.calls.some(p => p.lease))
  peer.send({ type: 'disarm' })
  await peer.wait('idle')
})

test('미확인 누름, 이전 ARM 표식 재사용과 응답 대기 중 STOP', async t => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  const stale = peer.view.ticket
  peer.arm()
  await peer.wait('armed')
  peer.pulse = false
  peer.press()
  await peer.wait('pressing')
  peer.send({ type: 'release' })
  await peer.wait('armed')
  assert.equal(data.calls.filter(p => p.lease).length, 0)
  peer.pulse = true
  data.delayMove = 220
  peer.press()
  await until(() => data.calls.some(p => p.lease))
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  await delay(250)
  assert.equal(data.calls.at(-1).cmd, 'stop')
  assert.equal(peer.view.phase, 'idle')
  peer.send({ type: 'arm', ticket: stale })
  await peer.closed
  assert.equal(data.calls.filter(p => p.cmd === 'arm').length, 1)
})

test('ARM 직전 부팅 변경은 미전송으로 끝나고 다른 세션이 얻은 ARM을 해제하지 않는다', async t => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.bootId = 'a'.repeat(32)
  peer.arm()
  await peer.closed
  assert.deepEqual(data.calls, [])
  data.bootId = 'b'.repeat(32)
  data.competingArm = true
  const second = await open(t, data)
  await second.wait('idle')
  second.arm()
  await second.closed
  assert.equal(second.view.phase, 'failed')
  assert.equal(second.view.reading, null)
  const third = await open(t, data)
  await third.wait('recovery')
  third.send({ type: 'stop' })
  await third.wait('idle')
})

test('DISARM 처리 중 STOP을 즉시 전달하고 늦은 응답은 새 상태에 반영하지 않는다', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.delayDisarm = 250
  peer.send({ type: 'disarm' })
  await until(() => data.calls.some(p => p.cmd === 'disarm'))
  peer.send({ type: 'stop' })
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  await delay(300)
  assert.equal(peer.view.phase, 'idle')
  assert.deepEqual(data.calls.map(p => p.cmd), ['arm', 'disarm', 'stop'])
})

test('DISARM 유실 후 새 로그인에서 STOP으로 종료를 확인한다', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.lostDisarm = true
  peer.send({ type: 'disarm' })
  await peer.closed
  const second = await open(t, data)
  await second.wait('recovery')
  second.send({ type: 'stop' })
  await second.wait('idle')
  assert.equal(second.view.reading.off, true)
})

test('해제 전에 보낸 시작 응답이 유실되면 정지 성공과 명령 미확인을 구분한다', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.delayMove = 450
  peer.press()
  await until(() => data.calls.some(p => p.lease))
  peer.send({ type: 'release' })
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.view.reading.off, true)
  assert.equal(data.calls.filter(p => p.lease).length, 1)
  assert.equal(data.calls.at(-1).cmd, 'disarm')
})

test('갱신 전에 권한이 철회되면 새 출력 없이 소유한 ARM을 해제한다', async t => {
  const data = await setup(t)
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  data.revoked = true
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.view.reading.off, true)
  assert.deepEqual(data.calls.map(p => p.cmd ?? p.lease), ['arm', 'start', 'disarm'])
})

import type { TestContext } from 'node:test'
import type { Fixture } from './manualFixture.ts'
import type { Camera, ManualEntry, Displayed, ManualView } from '../contracts/manual.ts'
import type { WebSocket } from 'ws'
import assert from 'node:assert/strict'
import { DatabaseSync } from 'node:sqlite'
import { mkdtemp, readFile, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { once } from 'node:events'
import { test } from 'node:test'
import { randomUUID } from 'node:crypto'
import { setTimeout as delay } from 'node:timers/promises'
import { setup, token } from './manualFixture.ts'
import type { Recording, RecordingDetail } from '../contracts/recordings.ts'
import { manualView } from '../contracts/manual.ts'

interface Peer {
  entries: ManualEntry[]
  displayed: Displayed
  ws: WebSocket
  send(packet: unknown): void
  pulse: boolean
  wait(phase: ManualView['phase']): Promise<void>
  arm(): void
  press(axis?: number, side?: number): void
  held?: string | null
  view: ManualView
  idleTicket?: string
  rejected?: boolean
  loading?: Promise<unknown> | null
  error?: unknown
  skipFetch?: boolean
  closed?: Promise<unknown>
}

async function until(test: () => unknown) {
  for (let i = 0; i < 180; i++) {
    if (test()) return
    await delay(15)
  }
  assert.fail('상태 전환 대기 만료')
}

async function open(_t: TestContext, data: Fixture, preview = true) {
  const ws = data.connect('/manual')
  let latest: ManualView | undefined
  const peer: Peer = {
    get view() {
      assert.ok(latest)
      return latest
    },
    entries: [],
    displayed: { external: null, gripper: null },
    ws,
    send: (packet) => ws.send(JSON.stringify(packet)),
    pulse: true,
    wait: (phase) =>
      until(() => latest?.phase === phase && (phase !== 'idle' || !preview || peer.view.displayConfirmed)),
    arm: () => peer.send({ type: 'arm', ticket: peer.view.ticket }),
    press(axis = 2, side = 0) {
      peer.held = randomUUID()
      peer.send({ type: 'press', ticket: peer.view.ticket, id: peer.held, axis, side })
    },
  }
  data.peers.push(peer)
  async function readFrame(view: ManualView, camera: Camera) {
    const headers = { 'sec-fetch-site': 'same-origin', 'x-preview-session': view.mediaKey }
    const response = await data.request('/manual/' + camera, { headers })
    if (response.statusCode !== 200) return
    const key = response.headers['x-frame-key']
    assert.ok(typeof key === 'string')
    peer.displayed[camera] = key
  }
  ws.on('message', (raw) => {
    const view = manualView.parse(JSON.parse(raw.toString()))
    peer.entries.unshift(...view.entries)
    if (!latest && preview && view.phase === 'idle') peer.send({ type: 'preview' })
    if (view.phase === 'idle') peer.idleTicket = view.ticket
    if (view.inputRejected) peer.rejected = true
    latest = view
    if (view.cameras === 'started' && !peer.loading && !peer.skipFetch) {
      peer.loading = Promise.all((['external', 'gripper'] as const).map((camera) => readFrame(view, camera)))
        .catch((error) => {
          peer.error = error
        })
        .finally(() => {
          peer.loading = null
        })
    }
    if (peer.pulse)
      peer.send({
        type: 'pulse',
        ticket: view.ticket,
        held: peer.held ?? null,
        percent: 40,
        displayed: peer.displayed,
      })
  })
  await once(ws, 'open')
  peer.closed = once(ws, 'close')
  peer.send({ type: 'login', token })
  return peer
}

async function armed(t: TestContext, data: Fixture) {
  const peer = await open(t, data)
  await peer.wait('idle')
  peer.arm()
  await peer.wait('armed')
  return peer
}

test('관제 주소와 출처가 정확히 일치해야 화면, 영상, 조작과 조회를 허용한다', async (t) => {
  const data = await setup(t)
  const { host, port } = new URL(data.origin)
  const ok = await data.request('/manual', { method: 'HEAD' })
  assert.equal(ok.statusCode, 204)
  assert.ok(ok.headers['content-security-policy']?.includes("connect-src 'self' ws://" + host + ';'))
  for (const other of ['127.0.0.1:' + port, 'other.localhost:' + port, 'motionbrain.localhost:1']) {
    for (const path of ['/', '/manual/external', '/manual/gripper']) {
      assert.equal((await data.request(path, { headers: { host: other } })).statusCode, 403)
    }
    for (const path of ['/manual', '/operations']) {
      for (const [authority, origin] of [
        [other, data.origin],
        [host, 'http://' + other],
        [other, 'http://' + other],
      ]) {
        const blocked = data.connect(path, origin, authority)
        assert.match((await once(blocked, 'error'))[0].message, /403/)
      }
    }
  }
  assert.deepEqual(data.reads, [])
})

test('조회자, 이전 펌웨어 및 다른 부팅에서는 명령을 전송하지 않는다', async (t) => {
  const data = await setup(t)
  data.role = 'viewer'
  await (await open(t, data)).closed
  assert.deepEqual(data.reads, [])
  data.role = 'admin'
  data.legacy = true
  await (await open(t, data)).closed
  data.legacy = false
  data.bootId = 'e'.repeat(32)
  await (await open(t, data)).closed
  assert.deepEqual([...data.calls], [])
})

test('동시 점유 거부와 응답 중단 시 DISARM, 재접속 시 자동 시작 금지', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  await (await open(t, data)).closed
  peer.press()
  await until(() => data.calls.some((p) => p.lease === 'renew'))
  peer.pulse = false
  await peer.closed
  await until(() => data.calls.at(-1)?.cmd === 'disarm')
  await delay(100)
  const second = await open(t, data)
  await second.wait('idle')
  assert.equal(data.calls.filter((p) => p.lease === 'start').length, 1)
  assert.equal(data.calls.filter((p) => p.cmd === 'arm').length, 1)
})

for (const failure of ['start', 'renew', 'badLease', 'stopMismatch']) {
  test('유실·불일치 후 재실행 차단 ' + failure, async (t) => {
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
    assert.equal(data.calls.filter((p) => p.lease === 'start').length, 1)
    assert.equal(data.calls.filter((p) => p.cmd === 'disarm').length, 1)
    assert.equal(peer.view.phase, 'failed')
    if (failure === 'start') assert.equal(peer.entries.filter((r) => r.kind === 'fault').length, 1)
    if (failure === 'stopMismatch') assert.equal(peer.view.reading ?? null, null)
  })
}

test('시작 조회 중 해제하면 늦게 도착한 관측으로 구동하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  let resume!: () => void
  data.waitLease = new Promise((resolve) => {
    resume = resolve
  })
  const before = data.reads.length
  peer.press()
  await until(() => data.reads.length > before)
  peer.send({ type: 'release' })
  await until(() => data.calls.some((p) => p.action === 'stop'))
  resume()
  await peer.wait('armed')
  assert.ok(!data.calls.some((p) => p.lease))
  peer.send({ type: 'disarm' })
  await peer.wait('idle')
})

test('미확인 누름, 이전 ARM 표식 재사용과 응답 대기 중 STOP', async (t) => {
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
  assert.equal(data.calls.filter((p) => p.lease).length, 0)
  peer.pulse = true
  data.delayMove = 220
  peer.press()
  await until(() => data.calls.some((p) => p.lease))
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  await delay(250)
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
  assert.equal(peer.view.phase, 'idle')
  peer.send({ type: 'arm', ticket: stale })
  await peer.closed
  assert.equal(data.calls.filter((p) => p.cmd === 'arm').length, 1)
})

test('ARM 직전 부팅 변경은 미전송으로 끝나고 다른 세션이 얻은 ARM을 해제하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.bootId = 'a'.repeat(32)
  peer.arm()
  await peer.closed
  assert.deepEqual([...data.calls], [])
  data.bootId = 'b'.repeat(32)
  data.competingArm = true
  const second = await open(t, data)
  await second.wait('idle')
  second.arm()
  await second.closed
  assert.equal(second.view.phase, 'failed')
  assert.equal(second.view.reading, null)
  const third = await open(t, data, false)
  await third.wait('recovery')
  third.send({ type: 'stop' })
  await third.wait('idle')
})

test('DISARM 처리 중 STOP을 즉시 전달하고 늦은 응답은 새 상태에 반영하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.delayDisarm = 250
  peer.send({ type: 'disarm' })
  await until(() => data.calls.some((p) => p.cmd === 'disarm'))
  peer.send({ type: 'stop' })
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  await delay(300)
  assert.equal(peer.view.phase, 'idle')
  assert.deepEqual(
    data.calls.map((p) => p.cmd),
    ['arm', 'disarm', 'stop'],
  )
  assert.deepEqual(
    peer.entries.filter((row) => row.kind === 'verified').map((row) => row.action),
    ['STOP 종료 확인'],
  )
})

test('DISARM 유실 후 새 로그인에서 STOP으로 종료를 확인한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.lostDisarm = true
  peer.send({ type: 'disarm' })
  await peer.closed
  const second = await open(t, data, false)
  await second.wait('recovery')
  second.send({ type: 'stop' })
  await second.wait('idle')
  assert.equal(second.view.reading?.off, true)
})

test('해제 전에 보낸 시작 응답이 유실되면 정지 성공과 명령 미확인을 구분한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.delayMove = 450
  peer.press()
  await until(() => data.calls.some((p) => p.lease))
  peer.send({ type: 'release' })
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.view.reading?.off, true)
  assert.equal(data.calls.filter((p) => p.lease).length, 1)
  assert.equal(data.calls.at(-1)?.cmd, 'disarm')
})

test('갱신 전에 권한이 철회되면 새 출력 없이 소유한 ARM을 해제한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  data.revoked = true
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.view.reading?.off, true)
  assert.deepEqual(
    data.calls.map((p) => p.cmd ?? p.lease),
    ['arm', 'start', 'disarm'],
  )
})

test('영상은 현재 조작 연결만 조회하고 양쪽 표시 전에는 ARM을 차단한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data, false)
  await peer.wait('idle')
  peer.arm()
  await until(() => peer.entries.some((row) => row.action === '조작 차단'))
  assert.deepEqual([...data.calls], [])
  const url = '/manual/external'
  const headers = { 'sec-fetch-site': 'same-origin', 'x-preview-session': peer.view.mediaKey }
  assert.equal((await data.request(url)).statusCode, 403)
  assert.equal((await data.request(url, { headers })).statusCode, 204)
  peer.skipFetch = true
  peer.displayed = { external: randomUUID(), gripper: randomUUID() }
  peer.send({ type: 'preview' })
  await until(() => peer.view.cameras === 'started')
  peer.arm()
  await until(() => peer.entries.filter((row) => row.action === '조작 차단').length === 2)
  assert.deepEqual([...data.calls], [])
  peer.skipFetch = false
  await until(() => peer.view.displayConfirmed)
  const head = await data.request(url, { method: 'HEAD', headers })
  assert.equal(head.statusCode, 405)
  assert.equal(head.headers['x-frame-key'], undefined)
  const image = await data.request(url, { headers })
  assert.equal(image.statusCode, 200)
  assert.equal(image.headers['cache-control'], 'no-store')
  assert.equal(image.headers['content-type'], 'image/jpeg')
  peer.ws.close()
  await peer.closed
  const next = await open(t, data)
  await next.wait('idle')
  assert.equal((await data.request(url, { headers })).statusCode, 403)
  assert.ok(next.entries.some((row) => row.action === '조작 차단'))
})

test('집게 영상 정체 시 유지 중단과 DISARM을 확인하고 원인을 재접속 후에도 제공한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  data.freeze = 'gripper'
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.view.reading?.off, true)
  assert.equal(data.calls.at(-1)?.cmd, 'disarm')
  assert.ok(peer.entries.some((row) => row.kind === 'fault' && row.detail.includes('집게 위 카메라')))
  assert.ok(peer.entries.some((row) => row.kind === 'accepted' && row.detail === '응답 #2'))
  assert.ok(peer.entries.some((row) => row.kind === 'verified' && row.detail.includes('5축 OFF')))
  const next = await open(t, data, false)
  await next.wait('idle')
  assert.equal(next.view.cameras, 'off')
  assert.ok(next.entries.some((row) => row.kind === 'fault' && row.detail.includes('집게 위 카메라')))
  assert.equal(data.calls.filter((p) => p.lease === 'start').length, 1)
})

test('영상 실패 전 시작한 축 권한 조회가 늦게 끝나도 새 출력을 전송하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  let resume!: () => void
  data.waitLease = new Promise((resolve) => {
    resume = resolve
  })
  const before = data.reads.length
  peer.press()
  await until(() => data.reads.length > before)
  assert.ok(data.failCamera)
  data.failCamera('외부 카메라 · 응답 시간 초과')
  await until(() => data.calls.at(-1)?.cmd === 'disarm')
  resume()
  await peer.closed
  assert.deepEqual(
    data.calls.map((p) => p.cmd),
    ['arm', 'disarm'],
  )
  assert.ok(peer.entries.some((row) => row.detail.includes('외부 카메라')))
})

test('기록 잠금 중 구동하지 않고 STOP을 즉시 전달한다', { timeout: 6000 }, async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'manual-'))
  t.after(() => rm(dir, { recursive: true, force: true }))
  const path = join(dir, 'history.sqlite')
  const data = await setup(t, { path })
  const peer = await armed(t, data)
  const lock = new DatabaseSync(path)
  try {
    lock.exec('PRAGMA busy_timeout=500; BEGIN IMMEDIATE')
    peer.press()
    await peer.wait('pressing')
    await delay(180)
    assert.deepEqual(
      data.calls.map((p) => p.cmd),
      ['arm'],
    )
    peer.send({ type: 'stop' })
    await peer.wait('idle')
    assert.deepEqual(
      data.calls.map((p) => p.cmd),
      ['arm', 'stop'],
    )
  } finally {
    lock.close()
  }
  await delay(200)
  assert.equal(data.calls.length, 2)
  assert.ok(peer.entries.some((row) => row.detail.includes('미전송')))
})

test('대기 중 조회 지연은 현재값과 ARM을 잠그고 다음 조회에서 같은 영상으로 복귀한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  const key = peer.view.mediaKey
  data.slowRead = '/actions'
  await peer.wait('checking')
  assert.equal(peer.view.reading ?? null, null)
  assert.match(peer.entries[0].detail, /GET \/actions · 500ms · 헤더 대기/)
  peer.send({ type: 'arm', ticket: peer.idleTicket })
  await until(() => peer.rejected)
  peer.arm()
  await peer.wait('idle')
  assert.equal(peer.view.mediaKey, key)
  assert.deepEqual([...data.calls], [])
})

test('M3 해제 승인 후 상태 조회만 늦으면 DISARM과 OFF를 확인하고 새 ARM 전까지 구동하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  const key = peer.view.mediaKey
  data.slowReleaseCheck = true
  peer.press(3)
  await peer.wait('running')
  peer.held = null
  peer.send({ type: 'release' })
  await peer.wait('checking')
  assert.equal(peer.view.reading ?? null, null)
  assert.equal(peer.view.cameras, 'started')
  const history = peer.entries.slice().reverse()
  const stop = history.findIndex((row) => row.kind === 'accepted' && row.action.includes('해제'))
  assert.ok(stop > 0)
  const fault = history.findIndex((row) => row.kind === 'fault' && row.action === '해제 확인')
  assert.ok(fault > stop)
  assert.match(history[fault].detail, /GET \/status · 400ms · 헤더 대기/)
  assert.ok(
    history.slice(fault + 1).some((row) => row.kind === 'verified' && row.action === 'DISARM 종료 확인'),
  )
  await peer.wait('idle')
  assert.equal(peer.view.mediaKey, key)
  assert.ok(peer.view.reading?.off)
  assert.match(peer.view.holdReason, /다시 ARM 필요/)
  assert.deepEqual(
    data.calls.map((p) => p.cmd ?? p.action),
    ['arm', 'up', 'stop', 'disarm'],
  )
  peer.arm()
  await peer.wait('armed')
  assert.equal(peer.view.holdReason, '')
  assert.equal(data.calls.at(-1)?.cmd, 'arm')
})

for (const failure of ['lostDisarm', 'slowReleasePost'] as const) {
  test('해제 지연과 ' + failure + ' 발생 시 연결 또는 ARM을 복구하지 않는다', async (t) => {
    const data = await setup(t)
    const peer = await armed(t, data)
    data.slowReleaseCheck = failure === 'lostDisarm'
    data[failure] = true
    peer.press()
    await peer.wait('running')
    peer.held = null
    peer.send({ type: 'release' })
    await peer.closed
    assert.equal(peer.view.phase, 'failed')
    assert.equal(peer.view.reading?.off, failure === 'lostDisarm' ? undefined : true)
    assert.deepEqual(
      data.calls.map((p) => p.cmd ?? p.action),
      ['arm', 'up', 'stop', 'disarm'],
    )
    if (failure === 'slowReleasePost') assert.ok(peer.entries.some((e) => e.detail.includes('POST /joint')))
  })
}

test('읽던 본문이 늦어져도 전체 기한을 유지하고 실패 구간을 구분한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.slowBody = true
  data.slowRead = '/manual_leases'
  await peer.wait('checking')
  assert.match(peer.entries[0].detail, /GET \/manual_leases · 500ms · 본문 수신/)
  assert.deepEqual([...data.calls], [])
})

test('해제 응답보다 STOP이 먼저 끝나면 해제 작업에서 추가 상태 조회를 시작하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  let resume!: () => void
  data.releaseGate = new Promise((resolve) => {
    resume = resolve
  })
  peer.held = null
  peer.send({ type: 'release' })
  await until(() => data.calls.at(-1)?.action === 'stop')
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  const reads = data.reads.length
  resume()
  await delay(140)
  assert.equal(data.reads.length, reads)
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
  assert.equal(peer.view.phase, 'idle')
})

test('대기 조회 도중 사용자가 연결을 종료하면 후속 조회와 취소 장애를 남기지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  let resume!: () => void
  data.actionGate = new Promise((resolve) => {
    resume = resolve
  })
  const size = data.reads.length
  await until(() => data.reads.length > size)
  peer.ws.close()
  await peer.closed
  resume()
  await delay(100)
  assert.deepEqual(data.reads.slice(size), ['/actions'])
  const next = await open(t, data, false)
  await next.wait('idle')
  assert.deepEqual(
    next.entries.filter((r) => r.kind === 'fault'),
    [],
  )
})

test('DISARM 확인 중 STOP이 우선하면 뒤늦은 조회 취소를 장애로 기록하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  let resume!: () => void
  data.statusGate = new Promise((resolve) => {
    resume = resolve
  })
  const size = data.reads.length
  peer.send({ type: 'disarm' })
  await until(() => data.reads.length > size && data.calls.at(-1)?.cmd === 'disarm')
  data.statusGate = null
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  resume()
  await delay(130)
  assert.deepEqual(data.reads.slice(size), ['/status', '/status', '/manual_leases'])
  assert.deepEqual(
    peer.entries.filter((r) => r.kind === 'fault'),
    [],
  )
})

test('대기 중 390ms 상태 응답은 허용하고 ARM 직전 같은 지연에는 명령 없이 연결을 유지한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  const key = peer.view.mediaKey
  const n = data.reads.length
  data.slowMs = 390
  data.slowRead = '/status'
  await until(() => data.reads.length >= n + 3)
  assert.equal(peer.view.phase, 'idle')
  assert.ok(!peer.entries.some((e) => e.kind === 'fault'))
  data.slowRead = '/status'
  peer.arm()
  await peer.wait('checking')
  assert.match(peer.entries[0].detail, /300ms/)
  await peer.wait('idle')
  assert.match(peer.view.holdReason, /명령 미전송/)
  assert.equal(peer.view.mediaKey, key)
  assert.deepEqual([...data.calls], [])
})

test('ARM 직전 조회 둘이 각각 기한 안이어도 누름이 만료되면 자동 전송하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.readDelay = { '/status': 205, '/manual_leases': 205 }
  peer.arm()
  await peer.wait('checking')
  assert.match(peer.entries[0].detail, /전송 조건 만료/)
  data.readDelay = null
  await peer.wait('idle')
  assert.deepEqual([...data.calls], [])
  peer.arm()
  await peer.wait('armed')
  assert.deepEqual(
    data.calls.map((p) => p.cmd),
    ['arm'],
  )
})

test('대기 조회는 요청별 한도와 별개로 한 주기 전체 기한을 적용한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.readDelay = { '/actions': 305, '/status': 305, '/manual_leases': 305 }
  await peer.wait('checking')
  assert.match(peer.entries[0].detail, /조작 대기 전체 750ms/)
  data.readDelay = null
  await peer.wait('idle')
  assert.deepEqual([...data.calls], [])
})

test('구동 상태 수신 중 해제하면 기존 조회 소켓을 닫고 해제 요청과 출력 확인을 완료한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.slowRead = '/status'
  peer.press()
  await until(() => data.calls.at(-1)?.lease === 'start' && data.slowRead === null)
  peer.held = null
  peer.send({ type: 'release' })
  await peer.wait('armed')
  await until(() => data.cancelled.includes('/status'))
  assert.equal(peer.view.reading?.off, true)
  assert.deepEqual(
    data.calls.map((p) => p.cmd ?? p.action),
    ['arm', 'up', 'stop'],
  )
  assert.deepEqual(
    peer.entries.filter((e) => e.kind === 'fault'),
    [],
  )
})

test('ARM 조회 지연 후 STOP이 성공해도 전체 대기 조회가 끝나기 전에는 ARM을 허용하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  data.slowRead = '/status'
  peer.arm()
  await peer.wait('checking')
  data.stall = '/actions'
  const n = data.reads.length
  await until(() => data.reads.length > n)
  peer.send({ type: 'stop' })
  await until(() => peer.entries.some((e) => e.kind === 'verified' && e.action === 'STOP 종료 확인'))
  assert.equal(peer.view.phase, 'checking')
  assert.equal(peer.view.reading ?? null, null)
  peer.arm()
  await until(() => peer.rejected)
  assert.deepEqual(
    data.calls.map((p) => p.cmd),
    ['stop'],
  )
  data.stall = null
  await peer.wait('idle')
  assert.deepEqual(data.reads.slice(-3), ['/actions', '/status', '/manual_leases'])
  peer.arm()
  await peer.wait('armed')
  assert.deepEqual(
    data.calls.map((p) => p.cmd),
    ['stop', 'arm'],
  )
})

test('해제 승인과 5축 권한 종료 뒤 상태 본문이 345ms 걸려도 전체 기한 안에서 대조한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.slowReleaseCheck = true
  data.slowBody = true
  data.slowMs = 345
  peer.press(4)
  await peer.wait('running')
  peer.held = null
  peer.send({ type: 'release' })
  await peer.wait('armed')
  assert.deepEqual(data.reads.slice(-3), ['/manual_leases', '/status', '/manual_leases'])
  assert.equal(peer.view.reading?.off, true)
  assert.deepEqual(
    data.calls.map((c) => c.cmd ?? c.action),
    ['arm', 'up', 'stop'],
  )
})

for (const conflict of ['same', 'different', 'other']) {
  test('해제와 겹친 유지 요청의 거절을 해제 명령 번호와 대조한다 ' + conflict, async (t) => {
    const data = await setup(t)
    const peer = await armed(t, data)
    data.lateRenewal = (id) =>
      conflict === 'same'
        ? {}
        : conflict === 'other'
          ? { error: 'ops_manual_session_or_time' }
          : {
              lastCommand: {
                id: id + 1,
                seen: true,
                type: 'joint stop',
                source: 'web',
                success: true,
                message: 'wrist stop',
              },
            }
    peer.press()
    await until(() => data.rejectRenewal)
    peer.held = null
    peer.send({ type: 'release' })
    if (conflict === 'same') {
      await peer.wait('armed')
      assert.ok(peer.view.reading?.off)
      assert.ok(peer.entries.some((e) => e.detail.includes('유지 거절')))
      assert.deepEqual(
        peer.entries.filter((e) => e.kind === 'fault'),
        [],
      )
      peer.send({ type: 'disarm' })
      await peer.wait('idle')
    } else {
      await peer.closed
      assert.equal(peer.view.phase, 'failed')
      assert.ok(peer.entries.some((e) => e.kind === 'fault' && e.detail.includes('409')))
    }
    assert.deepEqual(
      data.calls.map((c) => c.cmd ?? c.lease ?? c.action),
      ['arm', 'start', 'renew', 'stop', 'disarm'],
    )
  })
}

test('축 해제 승인 후 개별 응답이 빨라도 합계가 600ms에 이르면 DISARM 한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  data.readDelay = { '/manual_leases': 210, '/status': 230 }
  peer.held = null
  peer.send({ type: 'release' })
  await until(() => data.calls.at(-1)?.cmd === 'disarm')
  data.readDelay = null
  await peer.wait('checking')
  assert.ok(peer.entries.some((e) => e.kind === 'fault' && e.detail.includes('해제 후 출력 대조 전체 600ms')))
  await peer.wait('idle')
  assert.equal(peer.view.reading?.off, true)
})

test('해제 검증 도중 STOP으로 중단돼도 확인하지 못한 유지 거절 원인을 보존한다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  data.lateRenewal = (id) => ({
    lastCommand: {
      id: id + 1,
      seen: true,
      type: 'joint stop',
      source: 'web',
      success: true,
      message: 'wrist stop',
    },
  })
  data.slowReleaseCheck = true
  peer.press()
  await until(() => data.rejectRenewal)
  peer.held = null
  peer.send({ type: 'release' })
  await until(() => data.calls.at(-1)?.action === 'stop' && data.slowRead === null)
  peer.send({ type: 'stop' })
  await peer.closed
  assert.equal(peer.view.phase, 'failed')
  assert.equal(peer.entries.filter((e) => e.kind === 'fault' && e.detail.includes('409')).length, 1)
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
})

test('라이트는 대기와 ARM 후 정지 상태에서만 한 번씩 전송하고 실제 상태를 확인한다', async (t) => {
  const data = await setup(t)
  const peer = await open(t, data)
  await peer.wait('idle')
  const packet = { type: 'light', on: true, ticket: peer.view.ticket }
  peer.send(packet)
  peer.send(packet)
  peer.arm()
  await until(() => peer.view.reading?.light === true)
  assert.deepEqual([...data.calls], [{ action: 'on' }])
  peer.arm()
  await peer.wait('armed')
  peer.press()
  await peer.wait('running')
  peer.send({ type: 'light', on: false, ticket: peer.view.ticket })
  await until(() => data.calls.some((c) => c.lease === 'renew'))
  assert.equal(data.light, true)
  peer.held = null
  peer.send({ type: 'release' })
  await peer.wait('armed')
  peer.send({ type: 'light', on: false, ticket: peer.view.ticket })
  peer.press()
  await until(() => peer.view.reading?.light === false)
  assert.equal(data.calls.filter((c) => c.lease === 'start').length, 1)
  assert.equal(peer.view.phase, 'armed')
  assert.equal(data.calls.filter((c) => c.action === 'off').length, 1)
  assert.ok(peer.entries.some((e) => e.kind === 'verified' && e.action === '라이트 끄기'))
})

test('라이트 상태가 없거나 제어기 응답과 불일치하면 확인 완료로 표시하지 않는다', async (t) => {
  const data = await setup(t)
  data.light = undefined
  const peer = await open(t, data)
  await peer.wait('idle')
  assert.equal(peer.view.reading?.light, null)
  peer.send({ type: 'light', on: true, ticket: peer.view.ticket })
  data.light = false
  await until(() => peer.view.reading?.light === false)
  assert.deepEqual([...data.calls], [])
  data.lightMismatch = true
  peer.send({ type: 'light', on: true, ticket: peer.view.ticket })
  await peer.closed
  assert.deepEqual([...data.calls], [{ action: 'on' }])
  assert.ok(peer.entries.some((e) => e.kind === 'fault' && e.detail.includes('라이트 상태 불일치')))
  assert.ok(!peer.entries.some((e) => e.kind === 'verified'))
})

test('라이트 응답 도중 STOP을 지연하지 않고 늦은 응답으로 ARM을 회복하지 않는다', async (t) => {
  const data = await setup(t)
  const peer = await armed(t, data)
  let resume!: () => void
  data.lightGate = new Promise((resolve) => {
    resume = resolve
  })
  peer.send({ type: 'light', on: true, ticket: peer.view.ticket })
  await until(() => data.calls.at(-1)?.action === 'on')
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  resume()
  await delay(120)
  assert.equal(peer.view.phase, 'idle')
  assert.deepEqual(
    data.calls.map((c) => c.cmd ?? c.action),
    ['arm', 'on', 'stop'],
  )
  assert.ok(!peer.entries.some((e) => e.kind === 'verified' && e.action === '라이트 켜기'))
})

test('축 해제와 DISARM의 출력 확인은 각각 해당 명령에만 연결된다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-'))
  t.after(() => rm(dir, { recursive: true, force: true }))
  const path = join(dir, 'events.sqlite')
  const data = await setup(t, { path })
  const peer = await armed(t, data)
  peer.press()
  await peer.wait('running')
  peer.held = null
  peer.send({ type: 'release' })
  await peer.wait('armed')
  peer.send({ type: 'disarm' })
  await peer.wait('idle')
  const db = new DatabaseSync(path, { readOnly: true })
  t.after(() => db.close())
  const confirmations = db.prepare("SELECT request FROM events WHERE kind='verified' ORDER BY id")
  await until(() => confirmations.all().length === 2)
  const [release, disarm] = confirmations.all()
  assert.notEqual(release.request, disarm.request)
  for (const { request } of [release, disarm]) {
    const rows = db.prepare('SELECT kind FROM events WHERE request=? ORDER BY id').all(request)
    assert.deepEqual(
      rows.map((row) => row.kind),
      ['sent', 'accepted', 'verified'],
    )
  }
})

test('영상 권한과 검출 ID는 구분하며 외부 추론 대기 중에도 STOP은 독립 처리한다', async (t) => {
  const blocked = Promise.withResolvers<void>()
  let calls = 0
  const data = await setup(t, {
    detect: async () => {
      calls++
      await blocked.promise
      return { status: 'busy' }
    },
  })
  data.externalSize = [1920, 1080]
  const peer = await armed(t, data)
  const headers = {
    'sec-fetch-site': 'same-origin',
    'x-preview-session': peer.view.mediaKey,
    'x-detect': '1',
  }
  await data.request('/manual/gripper', { headers })
  assert.equal(calls, 0)
  const response = await data.request('/manual/external', { headers })
  const id = response.headers['x-detection-id']
  assert.ok(typeof id === 'string')
  assert.notEqual(id, response.headers['x-frame-key'])
  assert.equal(calls, 1)
  const path = '/manual/detection'
  assert.equal(
    (await data.request(path, { headers: { 'sec-fetch-site': 'same-origin', 'x-detection-id': id } }))
      .statusCode,
    403,
  )
  assert.equal((await data.request(path, { headers })).statusCode, 204)
  const pending = data.request(path, { headers: { ...headers, 'x-detection-id': id } })
  peer.send({ type: 'stop' })
  await peer.wait('idle')
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
  peer.ws.close()
  await peer.closed
  blocked.resolve()
  assert.equal((await pending).statusCode, 403)
})

async function recordingsAccess(data: Fixture, expectedRole = 'operator') {
  const ws = data.connect('/operations')
  await once(ws, 'open')
  const response = once(ws, 'message')
  ws.send(JSON.stringify({ type: 'login', token }))
  const [raw] = await response
  const packet = JSON.parse(String(raw))
  assert.equal(packet.type, 'monitor')
  assert.equal(packet.role, expectedRole)
  if (expectedRole === 'viewer') assert.equal(packet.recordingKey, undefined)
  else assert.match(packet.recordingKey, /^[0-9a-f-]{36}$/)
  return { ws, headers: { 'sec-fetch-site': 'same-origin', 'x-recordings-key': packet.recordingKey ?? '' } }
}

async function finishedRecording(data: Fixture, headers: Record<string, string>, waitForCandidate = false) {
  for (let i = 0; i < 60; i++) {
    const response = await data.request('/recordings', { headers })
    assert.equal(response.statusCode, 200)
    const rows: Recording[] = JSON.parse(response.body.toString())
    if (rows[0] && rows[0].status !== 'recording' && (!waitForCandidate || rows[0].candidate !== 'pending')) {
      const reply = await data.request('/recordings/' + rows[0].id, { headers })
      assert.equal(reply.statusCode, 200)
      return JSON.parse(reply.body.toString()) as RecordingDetail
    }
    await delay(65)
  }
  return assert.fail('종료한 자동 기록 없음')
}

test('평소 수동 조작의 5축 출력·명령·양안을 자동 기록하고 시도 구간을 내보낸다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-demonstration-'))
  const data = await setup(t, { recordings: dir })
  t.after(() => rm(dir, { recursive: true, force: true }))
  const { ws, headers } = await recordingsAccess(data)
  t.after(() => ws.terminate())
  assert.equal((await data.request('/recordings')).statusCode, 403)
  assert.equal(
    (await data.request('/recordings', { headers: { ...headers, 'sec-fetch-site': 'cross-site' } }))
      .statusCode,
    403,
  )
  const peer = await open(t, data)
  await peer.wait('idle')
  await delay(450)
  peer.arm()
  await peer.wait('armed')
  for (let axis = 1; axis <= 5; axis++) {
    peer.press(axis)
    await peer.wait('running')
    peer.held = null
    peer.send({ type: 'release' })
    await peer.wait('armed')
  }
  peer.send({ type: 'disarm' })
  await peer.wait('idle')
  const detail = await finishedRecording(data, headers, true)
  const { recording, outputs, commands, frames, cursors } = detail
  assert.deepEqual(recording.issues, [])
  assert.equal(recording.status, 'complete')
  assert.equal(recording.candidate, 'saved')
  assert.equal(recording.attempts.length, 0)
  const inbox = join(dir, 'dataset', 'inbox', recording.id)
  const automatic = JSON.parse(await readFile(join(inbox, 'manifest.json'), 'utf8'))
  assert.equal(automatic.collection, 'automatic_candidate')
  assert.equal(automatic.outcome, 'unknown')
  assert.equal(automatic.source, recording.id)
  assert.deepEqual(automatic.outputs, outputs)
  assert.deepEqual(
    new Set(automatic.frames.map((frame: { view: string }) => frame.view)),
    new Set(['external', 'gripper']),
  )
  assert.equal((await readFile(join(inbox, automatic.frames[0].file))).subarray(0, 2).toString('hex'), 'ffd8')
  assert.deepEqual(
    cursors.map((cursor) => cursor.sequence),
    [5, 15],
  )
  assert.deepEqual(
    outputs.map((edge) => [edge.sequence, edge.motor, edge.pwm]),
    Array.from({ length: 10 }, (_, i) => [6 + i, 1 + Math.floor(i / 2), i % 2 ? 0 : 55]),
  )
  assert.ok(outputs.every((edge) => edge.from !== null && edge.to !== null && edge.to >= edge.from))
  const starts = commands.filter((event) => event.command?.fields?.lease === 'start')
  assert.equal(starts.length, 5)
  assert.ok(starts.every((event) => event.command?.fields?.percent === 40))
  assert.ok(commands.some((event) => event.action === 'DISARM' && event.kind === 'accepted'))
  assert.ok(!JSON.stringify(detail).includes('fixture-device-key'))
  assert.ok(!JSON.stringify(detail).includes('opsSession'))
  assert.ok(recording.to)
  for (const view of ['external', 'gripper'] as const) {
    const items = frames.filter((frame) => frame.view === view)
    assert.ok(items.length >= 5)
    assert.ok(items[0].at < recording.armAt)
    assert.ok(items.at(-1)?.at && (items.at(-1)?.at ?? 0) > (commands.at(-1)?.at ?? 0))
    const image = await data.request(
      '/recordings/' + recording.id + '/frame/' + view + '/' + items[0].sequence,
      { headers },
    )
    assert.equal(image.statusCode, 200)
    assert.equal(image.body.subarray(0, 2).toString('hex'), 'ffd8')
  }
  const url = '/recordings/' + recording.id + '/attempts'
  const payload = JSON.stringify({
    from: recording.from,
    to: recording.to,
    outcome: 'intervention',
    note: '물체 위치 보정',
  })
  assert.equal((await data.request(url, { method: 'POST', payload })).statusCode, 403)
  const saved = await data.request(url, { method: 'POST', headers, payload })
  assert.equal(saved.statusCode, 200, saved.body.toString())
  const id = JSON.parse(saved.body.toString()).id
  const destination = join(dir, 'dataset', id)
  const manifest = JSON.parse(await readFile(join(destination, 'manifest.json'), 'utf8'))
  assert.equal(manifest.source, recording.id)
  assert.equal(manifest.outcome, 'intervention')
  assert.equal(manifest.collection, 'selected_attempt')
  assert.equal(manifest.videoCoverage, true)
  assert.deepEqual(manifest.outputStarts, [0, 0, 0, 0, 0])
  assert.deepEqual(manifest.outputs, outputs)
  for (const frame of [manifest.frames[0], manifest.frames.at(-1)]) {
    const jpeg = await readFile(join(destination, frame.file))
    assert.equal(jpeg.subarray(0, 2).toString('hex'), 'ffd8')
  }
  const repeated = await data.request(url, { method: 'POST', headers, payload })
  assert.equal(JSON.parse(repeated.body.toString()).id, id)
  assert.equal((await finishedRecording(data, headers)).recording.attempts.length, 1)
  const closed = once(ws, 'close')
  ws.close()
  await closed
  assert.equal((await data.request('/recordings', { headers })).statusCode, 403)
  data.role = 'viewer'
  const viewer = await recordingsAccess(data, 'viewer')
  t.after(() => viewer.ws.terminate())
  assert.equal((await data.request('/recordings', { headers: viewer.headers })).statusCode, 403)
})

test('출력이 덮어써지고 카메라가 끊긴 기록을 누락으로 표시하고 DISARM을 보낸다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-demonstration-gap-'))
  const data = await setup(t, { recordings: dir })
  t.after(() => rm(dir, { recursive: true, force: true }))
  const { ws, headers } = await recordingsAccess(data)
  t.after(() => ws.terminate())
  const peer = await open(t, data)
  await peer.wait('idle')
  await delay(450)
  peer.arm()
  await peer.wait('armed')
  data.outputDrop = 6
  peer.press(2)
  await peer.wait('running')
  data.failCamera?.('모의 영상 중단')
  await until(() => data.calls.some(({ cmd }) => cmd === 'disarm'))
  const detail = await finishedRecording(data, headers)
  assert.equal(detail.recording.status, 'partial')
  assert.ok(detail.recording.issues.some((issue) => issue.includes('순번')))
  assert.ok(detail.recording.issues.some((issue) => issue.includes('영상')))
  assert.equal(detail.outputs.at(-1)?.reason, 'forced_off')
})

test('ARM 사전 조회 중 연결을 닫아도 진행 중 기록이 남지 않는다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-demonstration-abort-'))
  const data = await setup(t, { recordings: dir })
  t.after(() => rm(dir, { recursive: true, force: true }))
  const { ws, headers } = await recordingsAccess(data)
  t.after(() => ws.terminate())
  const peer = await open(t, data)
  await peer.wait('idle')
  await delay(450)
  data.statusGate = new Promise(() => {})
  peer.arm()
  await peer.wait('arming')
  peer.ws.close()
  const detail = await finishedRecording(data, headers)
  assert.equal(detail.recording.status, 'partial')
  assert.equal(detail.recording.candidate, null)
  assert.equal(data.calls.length, 0)
})

test('출력 조회가 정체돼도 DISARM 응답 유실 후 새 연결에서 바로 STOP을 보낼 수 있다', async (t) => {
  const dir = await mkdtemp(join(tmpdir(), 'ops-demonstration-reconnect-'))
  const data = await setup(t, { recordings: dir })
  t.after(() => rm(dir, { recursive: true, force: true }))
  const { ws, headers } = await recordingsAccess(data)
  t.after(() => ws.terminate())
  const peer = await open(t, data)
  await peer.wait('idle')
  await delay(450)
  peer.arm()
  await peer.wait('armed')
  data.outputGate = new Promise(() => {})
  data.lostDisarm = true
  peer.send({ type: 'disarm' })
  await peer.closed
  const recovery = await open(t, data, false)
  await recovery.wait('recovery')
  recovery.send({ type: 'stop' })
  await recovery.wait('idle')
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
  const detail = await finishedRecording(data, headers)
  assert.equal(detail.recording.status, 'partial')
  assert.ok(detail.recording.issues.includes('종료 시 5축 OFF 미확인'))
})

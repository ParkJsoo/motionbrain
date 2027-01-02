import type { ManualView } from '../contracts/manual.ts'
import type { Preview } from '../server/domain/ports.ts'
import type { Media } from '../server/application/manualSession.ts'
import { manualSession } from '../server/application/manualSession.ts'
import { controller } from '../server/infrastructure/controller.ts'
import assert from 'node:assert/strict'
import { test, type TestContext } from 'node:test'
import { randomUUID } from 'node:crypto'

async function setup(t: TestContext) {
  t.mock.timers.enable({ apis: ['setInterval', 'Date'], now: 1000 })
  t.mock.method(performance, 'now', () => Date.now())
  const device = controller({ host: 'unused', token: '', bootId: '' })
  const idle = { state: 'IDLE' as const, light: false, off: true, pwm: [0, 0, 0, 0, 0], angle: null }
  device.connect = async () => idle
  let latest!: ManualView, media!: Media, receive!: Parameters<Preview>[0]
  let closed = false
  const session = manualSession({
    client: {
      open: true,
      bufferedAmount: 0,
      send: (view) => {
        latest = view
      },
      close: () => {
        closed = true
      },
    },
    login: async () => ({ actor: 'test', canControl: true, role: 'operator', verify: async () => {} }),
    ownership: {
      claimOwner() {},
      releaseOwner() {},
      owns: () => true,
      occupied: () => false,
      setMedia(value) {
        if (value) media = value
      },
    },
    preview(callback) {
      receive = callback
      return undefined
    },
    ops: {
      healthy: true,
      claim: () => ({ device, phase() {}, unavailable() {}, sample() {}, release() {} }),
    },
  })
  t.after(() => session.disconnect())
  await session.onMessage({})
  await session.onMessage({ type: 'preview' })
  const displayed = { external: '', gripper: '' }
  for (const view of ['external', 'gripper'] as const) {
    receive({ view, sequence: 0, sourceMs: view === 'external' ? 450 : 850, ingressMs: 0, jpeg: '' })
    const frame = media.cameras.nextFrame(view)
    assert.ok(frame)
    displayed[view] = frame.frameKey
  }
  const pulse = { type: 'pulse', ticket: latest.ticket, displayed, held: null, percent: 1 }
  await session.onMessage(pulse)
  return { session, device, displayed, receive, media, idle, latest: () => latest, closed: () => closed }
}

test('표시 확인은 두 영상만 갱신하고 누름·조작 연결 기한은 연장하지 않는다', async (t) => {
  const { session, device, displayed, receive, media, latest, closed } = await setup(t)
  t.mock.timers.tick(90)
  assert.ok(latest().displayConfirmed)
  for (const view of ['external', 'gripper'] as const) {
    receive({ view, sequence: 1, sourceMs: 1090, ingressMs: 0, jpeg: '' })
    const frame = media.cameras.nextFrame(view)
    assert.ok(frame)
    displayed[view] = frame.frameKey
  }
  const packet = { type: 'display', ticket: latest().ticket, displayed }
  await session.onMessage(packet)
  t.mock.timers.tick(90)
  assert.ok(latest().displayConfirmed)
  await session.onMessage({ ...packet, ticket: latest().ticket, displayed: { ...displayed, gripper: null } })
  t.mock.timers.tick(90)
  assert.equal(latest().displayConfirmed, false)
  await session.onMessage({ ...packet, ticket: latest().ticket })
  t.mock.timers.tick(90)
  assert.ok(closed())
  assert.deepEqual(
    device.history.map((e) => e.action),
    ['두 카메라'],
  )
})

test('ARM 조회 중 직전 세대 화면 무효화가 도착하면 새 세션을 열지 않는다', async (t) => {
  const { session, device, displayed, idle, latest, closed } = await setup(t)
  const gate = Promise.withResolvers<void>()
  let sent = false
  device.arm = async (begin) => {
    await gate.promise
    sent = 'session' in begin()
    return { ...idle, state: 'ARMED' }
  }
  const ticket = latest().ticket
  await session.onMessage({ type: 'arm', ticket })
  assert.equal(latest().phase, 'arming')
  await session.onMessage({ type: 'display', ticket, displayed: { ...displayed, gripper: null } })
  gate.resolve()
  await gate.promise
  assert.equal(sent, false)
  assert.ok(closed())
  assert.ok(device.history.some((e) => e.detail.includes('집게 위 카메라')))
})

test('직전 세대 표시 확인으로 ARM 도중 이전 영상의 기한을 늘리지 않는다', async (t) => {
  const { session, device, displayed, receive, media, latest, closed } = await setup(t)
  device.arm = () => new Promise(() => {})
  const ticket = latest().ticket
  await session.onMessage({ type: 'arm', ticket })
  t.mock.timers.tick(90)
  receive({ view: 'external', sequence: 1, sourceMs: 1090, ingressMs: 0, jpeg: '' })
  const frame = media.cameras.nextFrame('external')
  assert.ok(frame)
  await session.onMessage({ type: 'display', ticket, displayed: { ...displayed, external: frame.frameKey } })
  t.mock.timers.tick(90)
  await Promise.resolve()
  assert.ok(closed())
  assert.ok(device.history.some((e) => e.detail.includes('원본 90ms · 표시 730ms')))
})

for (const type of ['display', 'pulse']) {
  test(type + '로 직전 화면 기한 초과를 덮어도 대기 중인 구동은 차단한다', async (t) => {
    const { session, device, displayed, receive, media, idle, latest } = await setup(t)
    const gate = Promise.withResolvers<void>()
    const calls: string[] = []
    const armed = { ...idle, state: 'ARMED' as const }
    device.arm = async (begin) => {
      assert.ok('session' in begin())
      return armed
    }
    device.move = async (_owner, _gesture, valid) => {
      calls.push('lease')
      await gate.promise
      if (valid()) calls.push('joint')
      return armed
    }
    device.end = async (cmd) => {
      calls.push(cmd)
      return idle
    }
    const id = randomUUID()
    await session.onMessage({ type: 'arm', ticket: latest().ticket })
    await session.onMessage({ type: 'press', ticket: latest().ticket, id, axis: 2, side: 0 })
    const pulse = { type: 'pulse', ticket: latest().ticket, held: id, percent: 1, displayed }
    await session.onMessage(pulse)
    assert.deepEqual(calls, ['lease'])
    t.mock.timers.tick(90)
    t.mock.timers.tick(60)
    receive({ view: 'external', sequence: 1, sourceMs: 1150, ingressMs: 0, jpeg: '' })
    const frame = media.cameras.nextFrame('external')
    assert.ok(frame)
    displayed.external = frame.frameKey
    await session.onMessage({ ...(type === 'pulse' ? pulse : {}), type, ticket: latest().ticket, displayed })
    gate.resolve()
    await gate.promise
    assert.deepEqual(calls, ['lease', 'disarm'])
    assert.ok(device.history.some((e) => e.detail.includes('원본 0ms · 표시 700ms')))
  })
}

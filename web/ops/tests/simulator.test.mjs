import assert from 'node:assert/strict'
import { once } from 'node:events'
import { test } from 'node:test'
import { WebSocket } from 'ws'
import { Bench } from '../simulator.mjs'
import { input, state, ticketFor } from '../src/simProtocol.ts'
import { gateway } from '../gateway.mjs'

const jog = { kind: 'jog', axis: 3, direction: -1 }
const claim = mode => ({ kind: 'claim', mode })

function fixture() {
  let now = 0, seq = 0
  const bench = new Bench(() => now)
  const a = bench.join(), b = bench.join()
  const view = peer => state.parse(bench.snapshot(peer))
  const packet = (peer, action) => input.parse({
    type: 'request', ticket: ticketFor(view(peer), action), seq: ++seq, action,
  })
  const send = (peer, cmd) => bench.receive(peer, packet(peer, typeof cmd === 'string' ? { kind: cmd } : cmd))
  const pulse = (peer, confirm) => bench.receive(peer, {
    type: 'pulse', ticket: view(peer).ticket, confirm,
  })
  const advance = ms => { now += ms; bench.tick() }
  function arm(mode) {
    assert.ok(send(a, claim(mode)).ok)
    assert.ok(send(a, 'arm').ok)
  }
  return { bench, a, b, arm, view, send, packet, pulse, advance }
}

test('같은 세대의 두 신청 중 한 콘솔만 점유하고 모드 변경에는 반납이 필요하다', () => {
  const { bench, a, b, send, packet } = fixture()
  const local = packet(b, claim('local'))
  assert.ok(send(a, claim('manual')).ok)
  assert.equal(bench.receive(b, local).ok, false)
  assert.equal(send(b, 'arm').ok, false)
  assert.ok(send(a, 'arm').ok)
  assert.equal(send(a, 'cycle').ok, false)
  assert.equal(send(a, claim('automatic')).ok, false)
  assert.ok(send(a, 'release').ok)
  assert.ok(send(b, claim('local')).ok)
  assert.equal(bench.armed, false)
  assert.equal(send(a, jog).ok, false)
  assert.ok(send(b, 'arm').ok)
  assert.ok(send(b, jog).ok)
})

test('동작 응답 유실과 뒤늦은 확인은 출력 없이 조작권을 해제한다', () => {
  const { bench, a, arm, send, advance, pulse } = fixture()
  arm('manual')
  const reply = send(a, jog)
  assert.ok(reply.confirm)
  advance(349)
  pulse(a)
  advance(1)
  pulse(a, reply.confirm)
  assert.equal(bench.outputs, 0)
  assert.equal(bench.owner, null)
  assert.equal(bench.armed, false)
})

test('중복, 만료, 이전 세대 요청은 재실행할 수 없다', () => {
  const { bench, a, arm, packet, pulse, advance, send } = fixture()
  arm('manual')
  const old = packet(a, jog)
  advance(350)
  assert.equal(bench.receive(a, old).ok, false)
  const move = packet(a, jog)
  const reply = bench.receive(a, move)
  pulse(a, reply.confirm)
  assert.equal(bench.receive(a, move).ok, false)
  pulse(a, reply.confirm)
  assert.equal(send(a, jog).ok, false)
  advance(500)
  assert.equal(bench.motion, null)
  assert.equal(bench.outputs, 1)
  const late = packet(a, jog)
  assert.ok(send(a, 'disarm').ok)
  assert.ok(send(a, 'arm').ok)
  assert.equal(bench.receive(a, { ...late, seq: 100 }).ok, false)
  assert.equal(bench.outputs, 1)
})

test('다른 콘솔의 STOP은 즉시 모의 출력을 끊고 DISARM까지 다시 시작할 수 없다', () => {
  const { bench, a, b, arm, pulse, send } = fixture()
  arm('manual')
  pulse(a, send(a, jog).confirm)
  assert.equal(bench.motion.phase, 'active')
  assert.ok(send(b, 'stop').ok)
  assert.equal(bench.motion, null)
  assert.equal(bench.armed, true)
  assert.equal(bench.stopped, true)
  assert.equal(send(a, jog).ok, false)
  assert.ok(send(b, 'disarm').ok)
  assert.equal(bench.armed, false)
  assert.equal(bench.stopped, false)
  assert.equal(send(a, jog).ok, false)
})

test('자율 동작 중 현장 수동 개입은 양쪽 출력을 중단하고 재개하지 않는다', () => {
  const { bench, a, b, arm, pulse, send, advance } = fixture()
  arm('automatic')
  assert.equal(send(a, jog).ok, false)
  pulse(a, send(a, 'cycle').confirm)
  assert.equal(send(b, claim('local')).ok, false)
  assert.ok(send(b, 'intervene').ok)
  for (let i = 0; i < 10; i++) { advance(300); pulse(a) }
  assert.equal(bench.outputs, 1)
  assert.equal(bench.motion, null)
  assert.equal(bench.stopped, true)
  assert.equal(send(b, jog).ok, false)
  assert.equal(send(a, 'cycle').ok, false)
})

test('자율 단계 사이 OFF 확인이 없거나 연결이 끊기면 다음 단계는 시작하지 않는다', () => {
  for (const disconnect of [false, true]) {
    const { bench, a, b, arm, pulse, send, advance } = fixture()
    arm('automatic')
    pulse(a, send(a, 'cycle').confirm)
    advance(500)
    assert.equal(bench.motion.phase, 'gap')
    if (disconnect) bench.leave(a)
    advance(250)
    pulse(a)
    advance(500)
    assert.equal(bench.owner, null)
    assert.equal(bench.outputs, 1)
    assert.equal(bench.motion, null)
    assert.equal(send(b, 'cycle').ok, false)
  }
})

test('OFF 구간 초반의 신호만 남고 연결이 멎으면 다음 출력을 시작하지 않는다', () => {
  const { bench, a, arm, pulse, send, advance } = fixture()
  arm('automatic')
  pulse(a, send(a, 'cycle').confirm)
  advance(500)
  pulse(a)
  advance(300)
  assert.equal(bench.outputs, 1)
  advance(350)
  assert.equal(bench.owner, null)
  assert.equal(bench.outputs, 1)
})

test('동작 응답 전에도 같은 상태에서 STOP으로 취소할 수 있다', () => {
  const { bench, a, arm, packet, pulse } = fixture()
  arm('manual')
  const move = packet(a, jog)
  const reply = bench.receive(a, move)
  const stop = packet(a, { kind: 'stop' })
  assert.ok(bench.receive(a, stop).ok)
  pulse(a, reply.confirm)
  assert.equal(bench.stopped, true)
  assert.equal(bench.outputs, 0)
})

test('지연된 중단은 같은 점유 구간에만 적용된다', () => {
  for (const kind of ['stop', 'disarm', 'intervene']) {
    const { bench, a, b, arm, pulse, send, advance, packet } = fixture()
    arm('automatic')
    pulse(a, send(a, 'cycle').confirm)
    const interrupt = packet(b, { kind })
    advance(360)
    assert.ok(bench.receive(b, interrupt).ok)
    for (let i = 0; i < 4; i++) { advance(200); pulse(a) }
    assert.equal(bench.outputs, 1)
    assert.equal(bench.motion, null)
    const stale = packet(b, { kind })
    assert.ok(send(a, 'release').ok)
    arm('automatic')
    assert.equal(bench.receive(b, stale).ok, false)
    assert.equal(bench.armed, true)
    assert.equal(bench.stopped, false)
  }
})

test('자율 단계 전환 직전에 보낸 반납은 같은 소유자의 같은 점유에만 적용된다', () => {
  const { bench, a, b, arm, pulse, send, advance, packet } = fixture()
  arm('automatic')
  pulse(a, send(a, 'cycle').confirm)
  advance(490)
  assert.equal(send(b, 'release').ok, false)
  const release = packet(a, { kind: 'release' })
  const delayed = packet(a, { kind: 'release' })
  advance(11)
  assert.equal(bench.motion.phase, 'gap')
  assert.ok(bench.receive(a, release).ok)
  advance(310)
  pulse(a)
  assert.equal(bench.owner, null)
  assert.equal(bench.armed, false)
  assert.equal(bench.outputs, 1)
  arm('automatic')
  assert.equal(bench.receive(a, { ...delayed, seq: 100 }).ok, false)
  assert.equal(bench.owner, a)
  assert.equal(bench.armed, true)
})

test('모의 자율 주기는 매 단계 신호를 확인하며 3회 출력 후 종료한다', () => {
  const { bench, a, arm, pulse, send, advance } = fixture()
  arm('automatic')
  pulse(a, send(a, 'cycle').confirm)
  for (let i = 1; i <= 3; i++) {
    assert.equal(bench.motion.step, i)
    advance(500)
    if (i === 3) break
    assert.equal(bench.motion.phase, 'gap')
    pulse(a)
    advance(300)
    pulse(a)
  }
  assert.equal(bench.motion, null)
  assert.equal(bench.outputs, 3)
})

test('모의 채널은 명시적으로 열어야 하며 잘못된 출처와 실물 형식 입력을 거부한다', async t => {
  for (const simulate of [false, true]) {
    const relay = gateway({ dist: 'tests', simulate })
    relay.server.listen(0, '127.0.0.1')
    await once(relay.server, 'listening')
    t.after(relay.close)
    const host = '127.0.0.1:' + relay.server.address().port
    const url = 'ws://' + host + '/simulation'
    const origin = 'http://' + host
    const invalid = new WebSocket(url, { origin: 'https://invalid.example' })
    assert.match((await once(invalid, 'error'))[0].message, /403/)
    const ws = new WebSocket(url, { origin })
    if (!simulate) {
      assert.match((await once(ws, 'error'))[0].message, /403/)
      continue
    }
    const hello = state.parse(JSON.parse((await once(ws, 'message'))[0]))
    assert.equal(hello.owner, null)
    ws.send(JSON.stringify({ type: 'request', seq: 1, ticket: hello.ticket, action: { ...jog, pwm: 2 } }))
    await once(ws, 'close')
  }
})

test('단계별 저장 확인 전에는 다음 출력이 없고 명령별 기록이 순서대로 연결된다', async () => {
  const { execution } = await import('../simulator.mjs')
  const { bench, a, arm, packet, pulse, advance } = fixture()
  const rows = []
  const trace = execution({ record: async (key, row) => rows.push({ key, ...row }) }, assert.fail)
  arm('automatic')
  const reply = bench.receive(a, packet(a, { kind: 'cycle' }), trace)
  await trace.record('pending', reply.message)
  pulse(a, reply.confirm)
  for (let i = 1; i <= 3; i++) {
    advance(500)
    if (i < 3) {
      pulse(a)
      advance(300)
      pulse(a)
      assert.equal(bench.outputs, i)
      await new Promise(resolve => setImmediate(resolve))
      pulse(a)
      assert.equal(bench.outputs, i + 1)
    }
  }
  await new Promise(resolve => setImmediate(resolve))
  assert.deepEqual(rows.map(r => r.phase), ['pending','active','gap','active','gap','active','completed'])
  assert.ok(rows.every((r, i) => r.key === trace.key && r.position === i + 1))
})

test('응답 확인 만료와 콘솔 단절은 모의 완료와 구분해 남긴다', () => {
  for (const disconnected of [false, true]) {
    const { bench, a, arm, packet, advance } = fixture()
    const events = []
    arm('manual')
    bench.receive(a, packet(a, jog), { record: (phase, detail) => events.push({ phase, detail }) })
    if (disconnected) bench.leave(a)
    else advance(350)
    assert.equal(bench.outputs, 0)
    assert.equal(events.length, 1)
    assert.equal(events[0].phase, 'interrupted')
    assert.match(events[0].detail, disconnected ? /연결 종료/ : /확인 만료/)
  }
})

test('종료 저장 중에는 새 출력을 차단하고 저장 실패는 원래 점유만 해제한다', async () => {
  const { execution } = await import('../simulator.mjs')
  for (const handoff of [false, true]) {
    const { bench, a, arm, packet, pulse, advance, send } = fixture()
    let fail
    const trace = execution({
      record: (_, event) => event.phase === 'completed'
        ? new Promise((_, reject) => { fail = reject }) : Promise.resolve(),
    }, failed => bench.recordingFailed(a, failed))
    arm('manual')
    const reply = bench.receive(a, packet(a, jog), trace)
    await trace.record('pending', reply.message)
    pulse(a, reply.confirm)
    advance(500)
    await new Promise(resolve => setImmediate(resolve))
    assert.equal(send(a, jog).ok, false)
    assert.equal(bench.outputs, 1)
    if (handoff) {
      assert.ok(send(a, 'release').ok)
      arm('manual')
    }
    fail(Error('저장 실패'))
    await new Promise(resolve => setImmediate(resolve))
    assert.equal(bench.armed, handoff)
    assert.equal(bench.owner, handoff ? a : null)
    assert.equal(send(a, jog).ok, handoff)
  }
})

test('중단 처리 경과 시간은 뒤늦은 저장 응답과 분리한다', async () => {
  const { execution } = await import('../simulator.mjs')
  const events = []
  const trace = execution({ record: (_, event) => events.push(event) }, assert.fail)
  const stoppedMs = trace.elapsed()
  await new Promise(resolve => setTimeout(resolve, 15))
  await trace.record('applied', 'STOP', undefined, stoppedMs)
  assert.equal(events[0].elapsed_ms, stoppedMs)
  assert.ok(trace.elapsed() > stoppedMs)
})

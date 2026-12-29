// One in-memory virtual arm per process. Optional role decisions stay separate from motion.
import { randomUUID } from 'node:crypto'
import { WebSocket, WebSocketServer } from 'ws'
import { authenticate } from './access.mjs'
import { commandQuery, input, interrupts } from './src/simProtocol.ts'

const LEASE = 750, FRESH = 350, ON = 500, GAP = 300
const sequence = [
  { name: '접근', axis: 4, direction: 1 },
  { name: '집기', axis: 1, direction: -1 },
  { name: '들기', axis: 4, direction: -1 },
]

export class Bench {
  revision = 0
  outputs = 0
  log = []
  owner = null
  stopTicket = null
  mode = null
  armed = false
  stopped = false
  motion = null
  lastClient = 0
  constructor(now = () => performance.now()) {
    this.now = now
  }
  join() {
    return { id: ++this.lastClient, tickets: new Map(), seq: -1 }
  }
  mark(message) {
    this.log.unshift({ revision: ++this.revision, message, time: Date.now() })
    this.log.length = Math.min(16, this.log.length)
  }
  finish(phase, message, cause) {
    if (this.trace) {
      this.finalizing = this.trace
      this.trace.record(phase, message, cause)
    }
    this.trace = null
    this.motion = null
  }
  disarm(message, release = false, cause) {
    this.finish('interrupted', message, cause)
    this.armed = this.stopped = false
    if (release) this.owner = this.mode = this.stopTicket = this.finalizing = null
    this.mark(message)
  }
  leave(peer) {
    peer.closed = true
    if (peer === this.owner) this.disarm('연결 종료 · 조작권 해제', true)
  }
  recordingFailed(peer, failed) {
    if (peer !== this.owner || (this.trace !== failed && this.finalizing !== failed)) return false
    this.disarm('실행 기록 미확인 · 조작권 해제', true)
    return true
  }
  activate(now) {
    this.motion.phase = 'active'
    this.until = now + ON
    this.outputs++
    const m = this.motion
    this.trace?.record('active', m.total === 1 ? m.name + ' ON' : m.name + ' · M' + m.axis + (m.direction > 0 ? ' + ON' : ' − ON'))
    this.mark(this.motion.name + ' · 모의 출력 시작')
  }
  tick() {
    const now = this.now()
    if (!this.owner) return
    if (now >= this.expires) return this.disarm('유지 신호 만료 · 조작권 해제', true)
    const m = this.motion
    if (!m || now < this.until) return
    if (m.phase === 'pending') return this.disarm('응답 확인 만료 · 조작권 해제', true)
    if (m.phase === 'active') {
      if (m.step === m.total) {
        this.finish('completed', '모의 동작 종료 · 5축 OFF')
        this.mark('모의 동작 종료 · 5축 OFF')
      } else {
        m.phase = 'gap'
        this.until = now + GAP
        this.trace?.record('gap', m.name + ' 종료 · 5축 OFF')
        this.mark(m.name + ' 종료 · 5축 OFF')
      }
    } else if (now >= this.until + FRESH) {
      this.disarm('다음 단계 확인 만료 · 조작권 해제', true)
    }
  }
  stage(step) {
    return { ...sequence[step - 1], step, total: sequence.length, phase: 'pending' }
  }
  snapshot(peer) {
    this.tick()
    const ticket = randomUUID()
    const now = this.now()
    for (const [key, issued] of peer.tickets) {
      if (now - issued.time >= FRESH || peer.tickets.size >= 12) peer.tickets.delete(key)
    }
    peer.tickets.set(ticket, { revision: this.revision, time: now, pulse: false })
    return { type: 'simulation', ticket, revision: this.revision, client: peer.id,
      stopTicket: this.stopTicket, owner: this.owner?.id ?? null, mode: this.mode, armed: this.armed, stopped: this.stopped,
      motion: this.motion && { ...this.motion }, outputs: this.outputs, log: [...this.log] }
  }
  receive(peer, packet, trace) {
    this.tick()
    const now = this.now()
    if (peer.closed) return
    const ticket = peer.tickets.get(packet.ticket)
    const fresh = ticket && now - ticket.time < FRESH
    if (packet.type === 'pulse') {
      if (!fresh || peer !== this.owner || ticket.pulse || ticket.revision !== this.revision) return
      ticket.pulse = true
      this.expires = Math.max(this.expires, ticket.time + LEASE)
      if (this.trace?.writing) return
      if (this.motion?.phase === 'pending' && packet.confirm === this.confirm) this.activate(now)
      else if (this.motion?.phase === 'gap' && ticket.time >= this.until) {
        this.motion = this.stage(this.motion.step + 1)
        this.activate(now)
      }
      return
    }

    const { seq, action: a } = packet
    const reply = (ok, message, confirm) => ({ type: 'receipt', seq, ok, message, confirm })
    const reject = message => reply(false, message)
    if (seq <= peer.seq) return reject('중복 또는 역순 요청')
    peer.seq = seq
    // A delayed interrupt still applies across stages, but never across handoff.
    if (interrupts(a)) {
      if (!this.owner || packet.ticket !== this.stopTicket) return reject('조작권 변경')
      if (a.kind === 'intervene' && this.mode !== 'automatic') return reject('자율 모드가 아님')
      if (a.kind === 'release') {
        if (peer !== this.owner) return reject('조작권 없음')
        this.disarm('조작권 반납 · DISARM', true, trace?.key)
      } else if (a.kind === 'disarm') {
        this.disarm('DISARM · 5축 OFF', false, trace?.key)
      } else {
        const message = a.kind === 'stop' ? 'STOP · 5축 OFF' : '현장 수동 개입 · 자율 취소 및 수동 출력 거부'
        this.finish('interrupted', message, trace?.key)
        this.stopped = true
        this.mark(message)
      }
      return reply(true, this.log[0].message)
    }
    if (!fresh) return reject('요청 기한 만료')
    peer.tickets.delete(packet.ticket)
    if (ticket.revision !== this.revision) return reject('상태 변경 · 다시 확인하세요')
    if (a.kind === 'claim') {
      if (this.owner) return reject('다른 조작자가 점유 중')
      this.owner = peer
      this.stopTicket = randomUUID()
      this.expires = now + LEASE
      this.mode = a.mode
      this.mark('콘솔 ' + peer.id + ' · 조작권 획득')
    } else {
      if (peer !== this.owner) return reject('조작권 없음')
      if (this.stopped) {
        return reject('STOP 잠금 · DISARM 필요')
      } else if (a.kind === 'arm') {
        if (this.armed) return reject('이미 ARM 상태')
        this.armed = true
        this.mark('ARM · 모의 출력 허용')
      } else {
        if (this.finalizing?.writing) return reject('이전 종료 기록 저장 중')
        if (!this.armed || this.motion) return reject('출력 불가')
        if (a.kind === 'cycle' && this.mode === 'automatic') {
          this.motion = this.stage(1)
        } else if (a.kind === 'jog' && this.mode !== 'automatic') {
          this.motion = { name: 'M' + a.axis + (a.direction === 1 ? ' +' : ' −'), axis: a.axis,
            direction: a.direction, step: 1, total: 1, phase: 'pending' }
        } else return reject('운전 모드 불일치')
        // Activation needs the owner's echo of this receipt on a newer state ticket.
        this.trace = trace
        this.confirm = randomUUID()
        this.until = now + FRESH
        this.mark(this.motion.name + ' · 응답 확인 대기')
        return reply(true, this.log[0].message, this.confirm)
      }
    }
    return reply(true, this.log[0].message)
  }
}

// Preserve event order per request. Never retry a motion or infer a missing transition.
export function execution(access, onFailure) {
  const key = randomUUID(), start = performance.now()
  let position = 0, chain = Promise.resolve()
  const trace = {
    key,
    writing: false,
    elapsed: () => Math.round(performance.now() - start),
    record(phase, detail, cause_key, elapsed_ms = trace.elapsed()) {
      const event = { position: ++position, phase, detail, cause_key, elapsed_ms }
      trace.writing = true
      chain = chain.then(() => access.record(key, event)).then(() => {
        if (position === event.position) trace.writing = false
      })
      chain.catch(() => onFailure(trace))
      return chain
    },
  }
  return trace
}

export function simulator(api, gatewayKey) {
  const bench = new Bench()
  const sockets = new WebSocketServer({ noServer: true, maxPayload: api ? 2048 : 512, perMessageDeflate: false })
  function publish(ws) {
    if (ws.readyState !== WebSocket.OPEN || (api && !ws.access)) return
    if (ws.bufferedAmount > 32768) return ws.terminate()
    ws.send(JSON.stringify(bench.snapshot(ws.peer)))
  }
  let beats = 0
  const clock = setInterval(() => {
    bench.tick()
    beats++
    for (const ws of sockets.clients) {
      if (beats % 50 === 0) {
        if (ws.awaitingPong) { ws.terminate(); continue }
        ws.awaitingPong = true
        ws.ping()
      }
      publish(ws)
    }
  }, 100)
  clock.unref()
  return {
    upgrade(req, socket, head) {
      if (sockets.clients.size >= 16) return socket.destroy()
      sockets.handleUpgrade(req, socket, head, ws => {
        ws.peer = bench.join()
        ws.on('pong', () => { ws.awaitingPong = false })
        ws.on('error', () => ws.terminate())
        ws.on('close', () => bench.leave(ws.peer))
        let authenticating = false, refreshing = false, reporting = false, outstanding = 0
        const timeout = api && setTimeout(() => ws.terminate(), 3000)
        if (api) ws.once('close', () => clearTimeout(timeout))
        function reply(result) {
          if (!result || ws.readyState !== WebSocket.OPEN) return
          ws.send(JSON.stringify(result))
          publish(ws)
        }
        async function message(data, binary) {
          if (binary || ws.readyState !== WebSocket.OPEN) throw Error()
          const raw = JSON.parse(data.toString())
          if (api && !ws.access) {
            if (authenticating) throw Error()
            authenticating = true
            const access = await authenticate(api, raw, gatewayKey)
            const history = await access.history()
            if (ws.readyState !== WebSocket.OPEN) return
            clearTimeout(timeout)
            ws.access = access
            const check = setInterval(() => {
              access.verify().catch(() => {
                bench.leave(ws.peer)
                ws.terminate()
              })
            }, 5000)
            ws.once('close', () => clearInterval(check))
            ws.send(JSON.stringify(history))
            return publish(ws)
          }
          if (api && raw.type === 'commands') {
            if (reporting) return
            reporting = true
            let result
            try {
              result = await ws.access.commands(commandQuery.parse(raw))
            } catch {
              result = { type: 'commands-unavailable' }
            } finally {
              reporting = false
            }
            if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(result))
            return
          }
          if (api && raw.type === 'history') {
            if (refreshing) return
            refreshing = true
            const history = await ws.access.history()
            if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(history))
            refreshing = false
            return
          }
          const packet = input.parse(raw)
          if (!api || packet.type === 'pulse') return reply(bench.receive(ws.peer, packet))

          // An authenticated operator may cut output immediately, even during a DB outage.
          // Outstanding grants still have to pass the original ticket, sequence and lease checks.
          const trace = execution(ws.access, failed => {
            if (bench.recordingFailed(ws.peer, failed)) ws.terminate()
          })
          const interrupt = ws.access.canControl && interrupts(packet.action)
          const stopped = interrupt && bench.receive(ws.peer, packet, trace)
          const stoppedMs = stopped ? trace.elapsed() : undefined
          if (++outstanding > 4) throw Error()
          const allowed = await ws.access.authorize(packet.action, trace.key)
          if (!allowed) {
            outstanding--
            return reply({ type: 'receipt', seq: packet.seq, ok: false, message: '조회 전용 계정' })
          }
          const result = stopped || (ws.readyState === WebSocket.OPEN && bench.receive(ws.peer, packet, trace))
          const phase = !result?.ok ? 'rejected' : result.confirm ? 'pending' : 'applied'
          await trace.record(phase, result?.message ?? '처리 전 연결 종료', undefined, stoppedMs)
          outstanding--
          reply(result)
        }
        ws.on('message', (data, binary) => {
          message(data, binary).catch(() => {
            bench.leave(ws.peer)
            ws.terminate()
          })
        })
        publish(ws)
      })
    },
    close() {
      clearInterval(clock)
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

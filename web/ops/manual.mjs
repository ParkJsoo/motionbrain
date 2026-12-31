import { mkdirSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { operations } from './operations.mjs'
import { randomBytes, randomUUID } from 'node:crypto'
import { WebSocket, WebSocketServer } from 'ws'
import { authenticate } from './access.mjs'
import { controller, manualSettings, failureReason, ReadTimeout, NotSent } from './controller.mjs'
import { cameraSession, startPreview } from './preview.mjs'
import { statusReadFailure } from './contracts/incident.ts'
import { joints, manualInput } from './src/manualProtocol.ts'

export function localManual(directory, apiPort) {
  const device = controller(manualSettings(directory))
  const data = process.env.OPS_DATA || resolve(import.meta.dirname, '../../.local/ops')
  mkdirSync(data, { mode: 0o700, recursive: true })
  return manualChannel('http://127.0.0.1:' + apiPort + '/v1', device, startPreview, join(data, 'operations.sqlite'))
}

export function manualChannel(base, controller, preview, path) {
  const ops = operations(base, controller, path)
  let closing = false
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 512, perMessageDeflate: false })
  let owner = null
  let media = null

  function connect(ws) {
    let channel, device
    function relinquish() {
      if (owner !== ws) return
      device.cancelReads()
      channel.release()
      owner = null
      if (closing) ops.close()
    }
    let account, verifying = false, authenticating = false, closed = false
    let phase, reading, gesture, session, pending, timer, endingCommand, lastMove
    let readinessRequired = false
    let generation = 0, lastPulse = 0, lastCheck = 0, verified = 0
    const tickets = new Map()
    const mediaKey = randomUUID()
    let displayed = null, lastEntry = 0, holdReason = ''
    const cameras = cameraSession(preview, reason => {
      device.record('fault', '카메라', reason)
      if (requiresVideo()) void finish('disarm', true)
    })
    const requiresVideo = () => (phase === 'lighting' && !!session) || ['arming', 'armed', 'pressing', 'running', 'releasing'].includes(phase)
    function checkVideo() {
      const issue = cameras.missing(displayed)
      if (!issue) return true
      device.record('fault', '조작 차단', issue)
      if (requiresVideo()) void finish('disarm', true)
      return false
    }
    const now = () => performance.now()
    const alive = () => !closed && owner === ws && ws.readyState === WebSocket.OPEN &&
      now() - lastPulse < 350 && now() - verified < 5000

    function publish(inputRejected = false) {
      if (closed || ws.readyState !== WebSocket.OPEN) return
      const ticket = randomUUID()
      tickets.set(ticket, { time: now(), generation, phase, used: false })
      for (const [key, entry] of tickets) if (now() - entry.time >= 350) tickets.delete(key)
      const entries = device.history.filter(row => row.id > lastEntry)
      if (entries.length) lastEntry = entries[0].id
      ws.send(JSON.stringify({ ticket, phase, axis: gesture?.axis ?? null, reading,
        mediaKey, cameras: cameras.status, cameraFault: cameras.failure,
        inputRejected, holdReason, displayConfirmed: !cameras.missing(displayed), entries }))
    }

    function transition(next, state = null) {
      generation++
      device.cancelReads()
      pending = null
      phase = next
      channel.phase(next)
      reading = state
      lastCheck = now()
      publish()
    }

    // Invalidate unfinished reads before sending an interrupt. No movement is queued.
    async function finish(cmd, fault = false, readFailure = '') {
      if (phase === 'failed') return
      if (phase === 'ending' && (cmd !== 'stop' || endingCommand === 'stop')) return
      endingCommand = cmd
      const start = now()
      const ending = session
      const request = ending || cmd === 'stop' ? randomUUID() : null
      session = gesture = null
      transition('ending')
      const current = generation
      let state = null
      try {
        if (request) state = await device.end(cmd, ending, () => generation===current, request)
        else if (!fault) state = await device.ready(() => generation===current)
      } catch (error) {
        if (generation !== current) return
        device.fault(cmd.toUpperCase() + ' 종료 확인', error)
        fault = true
      }
      try { await lastMove?.receipt } catch (error) {
        device.fault('구동 응답 확인', error)
        fault = true
        readFailure = ''
      }
      if (generation !== current) return
      // STOP can verify outputs while the complete readiness check is still missing.
      if (state && !readinessRequired) channel.sample(state, start)
      if (state?.off) device.record('verified', cmd.toUpperCase() + ' 종료 확인', 'IDLE · 5축 OFF', { request })
      lastMove = null
      if (closed) {
        relinquish()
      } else if (readFailure && ending && cmd==='disarm' && state?.state==='IDLE' && state.off &&
                 alive() && ops.healthy && !cameras.failure) {
        // Only an acknowledged DISARM with independent output and lease checks
        // can keep video open. The next scheduled observation must pass before ARM.
        holdReason = readFailure + ' · DISARM 및 5축 OFF 확인 · 다시 ARM 필요'
        transition('checking')
      } else if (fault) {
        transition('failed', state)
        disconnect(1011)
      } else if (readinessRequired) {
        transition('checking')
      } else {
        transition('idle', state)
      }
    }

    function disconnect(code = 1008) {
      if (closed) return
      closed = true
      if (owner === ws) {
        media = null
        if (session) device.record('fault', '조작 연결 종료', 'DISARM 요청')
      }
      cameras.close()
      clearInterval(timer)
      clearTimeout(loginDeadline)
      if (owner === ws && phase !== 'ending') {
        if (session) void finish('disarm', true)
        else relinquish()
      }
      if (ws.readyState === WebSocket.OPEN) ws.close(code)
    }

    async function perform(task, success) {
      const current = generation
      const valid = () => generation === current && alive()
      const start = now()
      pending = current
      try {
        const state = await task(valid)
        if (current !== generation) return
        if (!valid()) return disconnect()
        pending = null
        channel.sample(state, start)
        success(state)
      } catch (error) {
        if (closed || generation !== current) return
        if (ws.readyState !== WebSocket.OPEN) return disconnect()
        const stage = { lighting:'라이트 확인', arming: 'ARM', pressing: '구동 시작', running: '유지', releasing: '해제 확인' }
        const action = stage[phase] ?? '상태 조회'
        const code = stage[phase] ? undefined : statusReadFailure
        const beforeArm = phase==='arming' && !session
        if (error instanceof ReadTimeout || (beforeArm && error instanceof NotSent)) {
          const reason = failureReason(error)
          if (phase!=='checking') device.fault(action, error, code)
          readinessRequired = true
          channel.unavailable(reason, error instanceof ReadTimeout)
          if (phase==='idle' || phase==='checking' || beforeArm || (phase==='lighting' && !session)) {
            if (phase==='idle') holdReason = ''
            if (beforeArm) holdReason = 'ARM 조건 미확인 · 명령 미전송 · 다시 ARM 필요'
            transition('checking')
            return
          }
          if (session) return void finish('disarm', true, action + ' 지연')
        } else device.fault(action, error, code)
        void finish('disarm', true)
      }
    }

    function release() {
      if (!gesture) return
      const { joint, label } = gesture
      gesture = null
      const request = randomUUID()
      transition('releasing')
      void perform(valid => device.release(joint, session, label, valid, lastMove?.receipt, request), state => {
        lastMove = null
        device.record('verified', label + ' 해제', 'ARMED · 5축 OFF', { request })
        transition('armed', state)
      })
    }

    function receive(message) {
      if (message.type === 'stop' || message.type === 'disarm') {
        if (session || phase === 'arming' || message.type === 'stop') void finish(message.type)
        return
      }
      if (message.type === 'release') return release()
      if (message.type === 'preview') {
        if (phase === 'idle' && alive() && cameras.status === 'off') {
          cameras.begin()
          device.record('session', '두 카메라', '영상 시작 요청')
        }
        return
      }
      const entry = tickets.get(message.ticket)
      if (!alive()) return disconnect()
      if (entry?.beforeLight && (message.type==='arm' || message.type==='press')) return publish(true)
      if (message.type==='arm' && phase==='checking' && entry?.phase==='idle' &&
          entry.generation===generation-1 && now()-entry.time<350) return publish(true)
      if (!entry || entry.generation !== generation || now() - entry.time >= 350) {
        if (message.type === 'light') return publish(true)
        if (message.type !== 'pulse') disconnect()
        return
      }
      if (requiresVideo() && !ops.healthy) return void finish('disarm', true)
      if (message.type === 'pulse') {
        if (entry.used) return
        entry.used = true
        lastPulse = entry.time
        displayed = message.displayed
        if (requiresVideo() && !checkVideo()) return
        if (!gesture) return
        if (message.held !== gesture.id) return release()
        if (pending !== null || now() - gesture.sentAt < 180) return
        gesture.percent = message.percent
        gesture.sentAt = now()
        lastMove = gesture
        void perform(valid => device.move(session, gesture, () => valid() && ops.healthy && now() - entry.time < 350 && !cameras.missing(displayed), valid),
          state => transition('running', state))
        return
      }
      if (message.type === 'light') {
        if (!['idle','armed'].includes(phase) || !reading?.off || reading.light==null ||
            reading.light===message.on || !ops.healthy || (session && !checkVideo())) return publish(true)
        for (const ticket of tickets.values()) if (ticket.generation===generation) ticket.beforeLight=true
        const previous = phase
        transition('lighting')
        void perform(valid => device.light(message.on, previous==='armed', valid,
          () => valid() && ops.healthy && now()-entry.time<350 && (!session || !cameras.missing(displayed))),
          state => transition(previous, state))
        return
      }
      if (message.type === 'arm' && phase==='checking') return publish(true)
      if (message.type === 'arm' && phase === 'idle') {
        if (!checkVideo()) return publish(true)
        if (!ops.healthy) {
          device.record('fault', 'ARM 차단', '기록 저장소 확인 필요')
          return publish(true)
        }
        holdReason = ''
        transition('arming')
        void perform(valid => device.arm(() => {
          if (!valid() || !ops.healthy || now() - entry.time >= 350 || cameras.missing(displayed)) return null
          session = randomBytes(16).toString('hex')
          return session
        }, valid), state => transition('armed', state))
        return
      }
      if (message.type === 'press' && phase === 'armed') {
        const { axis, side, id } = message
        if (!checkVideo()) return
        const { joint, name, actions, labels } = joints[axis - 1]
        const label = 'M' + axis + ' ' + name + ' ' + labels[side]
        gesture = { axis, joint, label, action: actions[side], id, sentAt: -Infinity }
        // A new challenge must return with this press still held before the first POST.
        transition('pressing')
        return
      }
      disconnect()
    }

    function tick() {
      if (!alive() || ws.bufferedAmount > 4096) return disconnect()
      cameras.checkSource()
      if (requiresVideo() && !ops.healthy) {
        device.record('fault', '기록 저장 중단', 'DISARM 요청')
        return void finish('disarm', true)
      }
      if (requiresVideo() && !checkVideo()) return
      if (!verifying && now() - verified >= 3000) {
        verifying = true
        account.verify().then(() => {
          verified = now()
          verifying = false
        }, () => {
          if (closed) return
          device.record('fault', '조작 권한', '권한 재확인 실패')
          disconnect()
        })
      }
      if (pending === null && now() - lastCheck >= 550 && ['armed','idle','checking'].includes(phase)) {
        lastCheck = now()
        void perform(phase === 'armed' ? device.checkArmed : device.standby, state => {
          if (phase==='checking') {
            readinessRequired = false
            transition('idle',state)
          } else reading = state
        })
      }
      publish()
    }

    const loginDeadline = setTimeout(() => disconnect(), 4000)
    ws.on('close', () => disconnect())
    ws.on('error', () => disconnect())
    ws.on('message', async (raw, binary) => {
      if (closed) return
      try {
        if (binary) return disconnect()
        const message = JSON.parse(raw.toString())
        if (phase) return receive(manualInput.parse(message))
        if (authenticating) return disconnect()
        authenticating = true
        account = await authenticate(base, message)
        if (closed) return
        if (!account.canControl || owner) {
          ws.close(1008, owner ? '조작권이 이미 사용 중입니다. 운영 현황에서 실시간 상태를 확인하세요.' : '운영자 또는 관리자 권한이 필요합니다.')
          return disconnect()
        }
        owner = ws
        channel = ops.claim(account.actor, cameras)
        device = channel.device
        verified = now()
        const state = await device.connect(() => !closed && owner===ws)
        if (closed) return
        clearTimeout(loginDeadline)
        lastPulse = now()
        if (state) channel.sample(state, verified)
        else device.record('fault', '이전 ARM 감지', 'STOP 후 출력 확인 필요')
        media = { mediaKey, cameras, alive }
        transition(state ? 'idle' : 'recovery', state)
        timer = setInterval(tick, 90)
      } catch (error) {
        if (owner === ws && !phase && !closed) {
          const reason = failureReason(error)
          device.record('fault', '초기 상태 확인', reason)
          ws.close(1011, reason.slice(0, 40))
        }
        disconnect()
      }
    })
  }

  return {
    operations: ops,
    frame(view, req, res) {
      res.setHeader('Cache-Control', 'no-store')
      res.setHeader('Cross-Origin-Resource-Policy', 'same-origin')
      if (!media?.alive() || req.headers['sec-fetch-site'] !== 'same-origin') return res.writeHead(403).end()
      const ownerFrame = req.headers['x-preview-session'] === media.mediaKey
      if (!ownerFrame && !ops.canObserve(req.headers['x-observe-session'])) return res.writeHead(403).end()
      media.cameras.serve(view, req.headers['x-last-sequence'], res, ownerFrame)
    },
    upgrade(req, socket, head) { sockets.handleUpgrade(req, socket, head, connect) },
    close() {
      closing = true
      if (!owner) ops.close()
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

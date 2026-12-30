import { randomBytes, randomUUID } from 'node:crypto'
import { WebSocket, WebSocketServer } from 'ws'
import { authenticate } from './access.mjs'
import { controller, manualSettings } from './controller.mjs'
import { joints, manualInput } from './src/manualProtocol.ts'

export function localManual(directory, apiPort) {
  const device = controller(manualSettings(directory))
  return manualChannel('http://127.0.0.1:' + apiPort + '/v1', device)
}

export function manualChannel(base, device) {
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 512, perMessageDeflate: false })
  let owner = null

  function connect(ws) {
    let account, verifying = false, authenticating = false, closed = false
    let phase, reading, gesture, session, pending, timer, endingCommand, lastMove
    let generation = 0, lastPulse = 0, lastCheck = 0, verified = 0
    const tickets = new Map()
    const now = () => performance.now()
    const alive = () => !closed && owner === ws && ws.readyState === WebSocket.OPEN &&
      now() - lastPulse < 350 && now() - verified < 5000

    function publish() {
      if (closed || ws.readyState !== WebSocket.OPEN) return
      const ticket = randomUUID()
      tickets.set(ticket, { time: now(), generation, used: false })
      for (const [key, entry] of tickets) if (now() - entry.time >= 350) tickets.delete(key)
      ws.send(JSON.stringify({ ticket, phase, axis: gesture?.axis ?? null, reading }))
    }

    function transition(next, state = null) {
      generation++
      pending = null
      phase = next
      reading = state
      lastCheck = now()
      publish()
    }

    // Invalidate unfinished reads before sending an interrupt. No movement is queued.
    async function finish(cmd, fault = false) {
      if (phase === 'failed') return
      if (phase === 'ending' && (cmd !== 'stop' || endingCommand === 'stop')) return
      endingCommand = cmd
      const ending = session
      session = gesture = null
      transition('ending')
      const current = generation
      let state = null
      if (ending || cmd === 'stop') {
        try { state = await device.end(cmd, ending) } catch { fault = true }
      } else if (!fault) {
        try { state = await device.ready() } catch { fault = true }
      }
      try { await lastMove?.receipt } catch { fault = true }
      if (generation !== current) return
      lastMove = null
      if (closed) {
        if (owner === ws) owner = null
      } else if (fault) {
        transition('failed', state)
        disconnect(1011)
      } else {
        transition('idle', state)
      }
    }

    function disconnect(code = 1008) {
      if (closed) return
      closed = true
      clearInterval(timer)
      clearTimeout(loginDeadline)
      if (owner === ws && phase !== 'ending') {
        if (session) void finish('disarm', true)
        else owner = null
      }
      if (ws.readyState === WebSocket.OPEN) ws.close(code)
    }

    async function perform(task, success) {
      const current = generation
      const valid = () => generation === current && alive()
      pending = current
      try {
        const state = await task(valid)
        if (current !== generation) return
        if (!valid()) return disconnect()
        pending = null
        success(state)
      } catch {
        if (generation === current) void finish('disarm', true)
      }
    }

    function release() {
      if (!gesture) return
      const { joint } = gesture
      gesture = null
      transition('releasing')
      void perform(async () => {
        const state = await device.release(joint, session)
        // The stop is urgent. Only wait for an outstanding receipt after sending it.
        await lastMove?.receipt
        return state
      }, state => transition('armed', state))
    }

    function receive(message) {
      if (message.type === 'stop' || message.type === 'disarm') {
        if (session || phase === 'arming' || message.type === 'stop') void finish(message.type)
        return
      }
      if (message.type === 'release') return release()
      const entry = tickets.get(message.ticket)
      if (!alive()) return disconnect()
      if (!entry || entry.generation !== generation || now() - entry.time >= 350) {
        if (message.type !== 'pulse') disconnect()
        return
      }
      if (message.type === 'pulse') {
        if (entry.used) return
        entry.used = true
        lastPulse = entry.time
        if (!gesture) return
        if (message.held !== gesture.id) return release()
        if (pending !== null || now() - gesture.sentAt < 180) return
        gesture.percent = message.percent
        gesture.sentAt = now()
        lastMove = gesture
        void perform(valid => device.move(session, gesture, () => valid() && now() - entry.time < 350),
          state => transition('running', state))
        return
      }
      if (message.type === 'arm' && phase === 'idle') {
        transition('arming')
        void perform(valid => device.arm(() => {
          if (!valid() || now() - entry.time >= 350) return null
          session = randomBytes(16).toString('hex')
          return session
        }), state => transition('armed', state))
        return
      }
      if (message.type === 'press' && phase === 'armed') {
        const { axis, side, id } = message
        const { joint, actions } = joints[axis - 1]
        gesture = { axis, joint, action: actions[side], id, sentAt: -Infinity }
        // A new challenge must return with this press still held before the first POST.
        transition('pressing')
        return
      }
      disconnect()
    }

    function tick() {
      if (!alive() || ws.bufferedAmount > 4096) return disconnect()
      if (!verifying && now() - verified >= 3000) {
        verifying = true
        account.verify().then(() => {
          verified = now()
          verifying = false
        }, () => disconnect())
      }
      if (pending === null && now() - lastCheck >= 550 && (phase === 'armed' || phase === 'idle')) {
        lastCheck = now()
        void perform(phase === 'armed' ? device.checkArmed : device.ready, state => { reading = state })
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
        if (closed || !account.canControl || owner) return disconnect()
        owner = ws
        verified = now()
        const state = await device.connect()
        if (closed) return
        clearTimeout(loginDeadline)
        lastPulse = now()
        transition(state ? 'idle' : 'recovery', state)
        timer = setInterval(tick, 90)
      } catch {
        disconnect()
      }
    })
  }

  return {
    upgrade(req, socket, head) { sockets.handleUpgrade(req, socket, head, connect) },
    close() {
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

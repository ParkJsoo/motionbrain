import { accessLimitMs, recheckAccessMs } from '../domain/control.ts'
import { WebSocketServer, WebSocket } from 'ws'
import { report } from '../../contracts/operations.ts'

export function operations(login, state, storage) {
  const { snapshot, samples, poll, observerKey } = state
  let summary = null,
    refreshing = false
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 2048, perMessageDeflate: false })
  const subscribers = new Set()
  function send(ws, packet) {
    if (ws.readyState !== WebSocket.OPEN) return
    if (ws.bufferedAmount > 256000) return ws.terminate()
    ws.send(JSON.stringify(packet))
  }
  function monitor(client) {
    if (!subscribers.has(client)) return
    const { actor, role } = client.account
    send(client.ws, {
      type: 'monitor',
      actor,
      role,
      health: snapshot(),
      observerKey: observerKey(client),
      samples,
      now: Date.now(),
      storage: storage.healthy,
      summary: storage.healthy ? summary : null,
    })
  }
  async function refresh() {
    if (refreshing || !subscribers.size || !storage.healthy) return
    refreshing = true
    try {
      summary = await storage.run({ type: 'summary' })
    } catch {
      summary = null
    } finally {
      refreshing = false
    }
  }

  function connect(ws) {
    const client = { ws }
    let busy = false,
      checking = false
    const deadline = setTimeout(() => ws.terminate(), 4000)
    ws.on('error', () => ws.terminate())
    ws.once('close', () => {
      clearTimeout(deadline)
      subscribers.delete(client)
      if (!subscribers.size) state.pause()
    })
    ws.on('message', async (raw, binary) => {
      if (binary || busy) return ws.close(1008)
      busy = true
      try {
        const message = JSON.parse(raw.toString())
        if (!client.account) {
          client.account = await login(message)
          if (ws.readyState !== WebSocket.OPEN) return
          clearTimeout(deadline)
          client.verified = performance.now()
          subscribers.add(client)
          void poll()
          await refresh()
          client.started = true
          monitor(client)
          return
        }
        const request = report.parse(message)
        let command
        if (request.type === 'review') {
          if (!client.account.canControl) return send(ws, { type: 'error', message: '처리 권한이 없습니다.' })
          await client.account.verify()
          if (!subscribers.has(client) || ws.readyState !== WebSocket.OPEN) return
          command = { ...request, actor: client.account.actor, observedAt: state.observedAt() }
        }
        const result = await storage.run(command ?? request)
        if (request.type === 'review') await refresh()
        if (subscribers.has(client)) send(ws, { type: request.type, result })
      } catch {
        if (client.account && !storage.healthy)
          send(ws, { type: 'error', message: '기록 저장소를 확인하세요.' })
        else ws.close(1008)
      } finally {
        busy = false
      }
    })
    client.tick = () => {
      if (!client.started) return
      const age = performance.now() - client.verified
      if (age >= accessLimitMs) return ws.terminate()
      if (age >= recheckAccessMs && !checking) {
        checking = true
        client.account.verify().then(
          () => {
            checking = false
            client.verified = performance.now()
          },
          () => ws.terminate(),
        )
      }
      monitor(client)
    }
  }

  let tick = 0
  const timer = setInterval(() => {
    // Keep the camera age meaningful between full reports without doing more device I/O.
    if (++tick % 4 !== 0) {
      if (state.streaming) {
        for (const client of subscribers) {
          if (client.started && performance.now() - client.verified < accessLimitMs) {
            send(client.ws, {
              type: 'metrics',
              now: Date.now(),
              health: snapshot(),
              observerKey: observerKey(client),
            })
          }
        }
      }
      return
    }
    if (subscribers.size) void poll()
    void refresh()
    for (const client of subscribers) client.tick()
  }, 250)

  return {
    upgrade(req, socket, head) {
      sockets.handleUpgrade(req, socket, head, connect)
    },
    get healthy() {
      return storage.healthy
    },
    canObserve(key) {
      if (!key) return false
      for (const client of subscribers) {
        if (client.started && client.ws.readyState === WebSocket.OPEN && observerKey(client) === key)
          return true
      }
      return false
    },
    claim: state.claim,
    close() {
      state.close()
      clearInterval(timer)
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
      storage.close()
    },
  }
}

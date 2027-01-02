import { randomUUID } from 'node:crypto'
import type { IncomingMessage } from 'node:http'
import type { Duplex } from 'node:stream'
import type { Login, Journal, JournalMessage } from '../domain/ports.ts'
import type { observations, Observer } from '../application/observations.ts'
import {
  operationsPacket,
  summary as summarySchema,
  type Monitor,
  type Packet,
} from '../../contracts/operations.ts'
import { accessLimitMs, recheckAccessMs } from '../domain/control.ts'
import { WebSocketServer, WebSocket } from 'ws'
import { report } from '../../contracts/operations.ts'

type Subscriber = Observer & { ws: WebSocket; started: boolean; recordingKey?: string; tick: () => void }

export function operations(
  login: Login,
  state: ReturnType<typeof observations>,
  storage: Journal,
  recordings = false,
) {
  const { snapshot, samples, poll, observerKey } = state
  let summary: Monitor['summary'] = null,
    refreshing = false
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 2048, perMessageDeflate: false })
  const subscribers = new Set<Subscriber>()
  function send(ws: WebSocket, packet: Packet) {
    if (ws.readyState !== WebSocket.OPEN) return
    if (ws.bufferedAmount > 256000) return ws.terminate()
    ws.send(JSON.stringify(packet))
  }
  function monitor(client: Subscriber) {
    if (!subscribers.has(client)) return
    const { actor, role } = client.account
    send(client.ws, {
      type: 'monitor',
      actor,
      role,
      health: snapshot(),
      observerKey: observerKey(client),
      recordingKey: client.recordingKey,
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
      summary = summarySchema.parse(await storage.run({ type: 'summary' }))
    } catch {
      summary = null
    } finally {
      refreshing = false
    }
  }

  function connect(ws: WebSocket) {
    let client: Subscriber | undefined
    let busy = false,
      checking = false
    const deadline = setTimeout(() => ws.terminate(), 4000)
    ws.on('error', () => ws.terminate())
    ws.once('close', () => {
      clearTimeout(deadline)
      if (client) subscribers.delete(client)
      if (!subscribers.size) state.pause()
    })
    ws.on('message', async (raw, binary) => {
      if (binary || busy) return ws.close(1008)
      busy = true
      try {
        const message = JSON.parse(raw.toString())
        if (!client) {
          const account = await login(message)
          if (ws.readyState !== WebSocket.OPEN) return
          clearTimeout(deadline)
          client = {
            ws,
            account,
            verified: performance.now(),
            tick,
            started: false,
            recordingKey: recordings && account.canControl ? randomUUID() : undefined,
          }
          subscribers.add(client)
          void poll()
          await refresh()
          client.started = true
          monitor(client)
          return
        }
        const request = report.parse(message)
        let command: JournalMessage
        if (request.type === 'review') {
          if (!client.account.canControl) return send(ws, { type: 'error', message: '처리 권한이 없습니다.' })
          await client.account.verify()
          if (!subscribers.has(client) || ws.readyState !== WebSocket.OPEN) return
          command = { ...request, actor: client.account.actor, observedAt: state.observedAt() }
        } else command = request
        const result = await storage.run(command)
        if (request.type === 'review') await refresh()
        if (subscribers.has(client)) send(ws, operationsPacket.parse({ type: request.type, result }))
      } catch {
        if (client && !storage.healthy) send(ws, { type: 'error', message: '기록 저장소를 확인하세요.' })
        else ws.close(1008)
      } finally {
        busy = false
      }
    })
    function tick() {
      if (!client?.started) return
      const age = performance.now() - client.verified
      if (age >= accessLimitMs) return ws.terminate()
      if (age >= recheckAccessMs && !checking) {
        checking = true
        client.account.verify().then(
          () => {
            checking = false
            if (client) client.verified = performance.now()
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
    upgrade(req: IncomingMessage, socket: Duplex, head: Buffer) {
      sockets.handleUpgrade(req, socket, head, connect)
    },
    get healthy() {
      return storage.healthy
    },
    canObserve(key?: string | string[]) {
      if (!key) return false
      for (const client of subscribers) {
        if (client.started && client.ws.readyState === WebSocket.OPEN && observerKey(client) === key)
          return true
      }
      return false
    },
    recordingsActor(key: string | string[] | undefined) {
      if (typeof key !== 'string') return null
      for (const client of subscribers) {
        if (
          client.started &&
          client.recordingKey === key &&
          client.ws.readyState === WebSocket.OPEN &&
          performance.now() - client.verified < accessLimitMs
        )
          return client.account.actor
      }
      return null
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

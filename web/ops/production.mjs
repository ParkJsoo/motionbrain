import { WebSocket, WebSocketServer } from 'ws'
import { call } from './dispatch.mjs'
import { board, packet, message } from './src/productionProtocol.ts'

export function productionChannel(socketPath, read = call) {
  const server = new WebSocketServer({ noServer: true, perMessageDeflate: false, maxPayload: 2048 })
  return {
    upgrade(req, socket, head) {
      if (server.clients.size >= 20) return socket.destroy()
      server.handleUpgrade(req, socket, head, ws => {
        let user, token, previous, timer, busy = false
        const limit = setTimeout(() => ws.close(1008), 10000)
        ws.on('error', () => ws.terminate())
        ws.on('close', () => {
          clearTimeout(timer)
          clearTimeout(limit)
          user = token = previous = undefined
        })
        function send(data) {
          if (ws.readyState !== WebSocket.OPEN) return
          if (ws.bufferedAmount > 1000000) return ws.terminate()
          ws.send(JSON.stringify(data))
        }
        function fail(error) {
          send({ type: 'error', status: error.status ?? 503 })
          ws.close(1008)
        }
        // One sequential reader per authenticated session. Never replay a write.
        async function poll() {
          try {
            const data = board.parse(await read(socketPath, token, '/v1/production', null, null, 1000000))
            if (ws.readyState !== WebSocket.OPEN) return
            const { run, epoch, cursor } = data
            if (previous && (run !== previous.run || epoch !== previous.epoch || cursor < previous.cursor)) {
              return ws.close(1008)
            }
            send(previous?.cursor === cursor ? { type: 'heartbeat', ...previous } : { type: 'snapshot', data })
            previous = { run, epoch, cursor }
            timer = setTimeout(poll, 350)
          } catch (err) { fail(err) }
        }
        ws.on('message', async (raw, binary) => {
          if (busy || binary || ws.readyState !== WebSocket.OPEN) return ws.close(1008)
          busy = true
          try {
            const msg = packet.parse(JSON.parse(raw.toString()))
            if (msg.type === 'login') {
              if (user) return ws.close(1008)
              const info = await call(socketPath, msg.token, '/v1/me')
              if (ws.readyState !== WebSocket.OPEN) return
              const reply = message.parse({ type: 'identity', user: info })
              user = reply.user
              token = msg.token
              clearTimeout(limit)
              send(reply)
              void poll()
              return
            }
            if (!previous || user.role === 'viewer' || (msg.body.action === 'abort' && user.role !== 'admin')
                || msg.body.run !== previous.run || msg.body.epoch !== previous.epoch) return ws.close(1008)
            const receipt = await call(socketPath, token, '/v1/production', msg.key, msg.body)
            send(message.parse({ type: 'receipt', key: msg.key, receipt }))
          } catch (err) {
            if (user && err.status === 409) send({ type: 'error', status: 409 })
            else fail(err)
          } finally { busy = false }
        })
      })
    },
    close() {
      for (const ws of server.clients) ws.terminate()
      server.close()
    },
  }
}

import { request } from 'node:http'
import { WebSocket, WebSocketServer } from 'ws'
import { controlPacket, reply } from './src/dispatchProtocol.ts'

export function call(socketPath, token, path, key, body, limit = 16384) {
  const headers = { Authorization: 'Bearer ' + token }
  const text = body && JSON.stringify(body)
  if (text) Object.assign(headers, {
    'Idempotency-Key': key, 'Content-Type': 'application/json', 'Content-Length': Buffer.byteLength(text),
  })
  return new Promise((resolve, reject) => {
    const req = request({ socketPath, path, method: text ? 'POST' : 'GET', headers,
      signal: AbortSignal.timeout(4000) }, res => {
      res.on('error', reject)
      if (res.statusCode !== 200) {
        res.resume()
        return reject(Object.assign(Error('배차 거부'), { status: res.statusCode }))
      }
      let raw = ''
      res.setEncoding('utf8')
      res.on('data', chunk => {
        raw += chunk
        if (raw.length > limit) res.destroy(Error('응답 초과'))
      })
      res.on('end', () => {
        try { resolve(JSON.parse(raw)) } catch { reject(Error('응답 미확인')) }
      })
    })
    req.on('error', reject)
    req.end(text)
  })
}

export function dispatchChannel(socketPath) {
  const sockets = new WebSocketServer({ noServer: true, perMessageDeflate: false, maxPayload: 16384 })
  return {
    upgrade(req, socket, head) {
      if (sockets.clients.size >= 20) return socket.destroy()
      sockets.handleUpgrade(req, socket, head, ws => {
        let user, token, busy = false
        const loginLimit = setTimeout(() => ws.close(1008), 10000)
        ws.on('close', () => { token = user = undefined; clearTimeout(loginLimit) })
        ws.on('error', () => ws.terminate())
        ws.on('message', async (raw, binary) => {
          if (busy || binary) return ws.close(1008)
          busy = true
          try {
            const msg = controlPacket.parse(JSON.parse(raw.toString()))
            let response
            if (msg.type === 'login') {
              if (user) return ws.close(1008)
              const info = await call(socketPath, msg.token, '/v1/me')
              response = reply.parse({ type: 'identity', user: info })
              user = response.user
              token = msg.token
              clearTimeout(loginLimit)
            } else {
              if (!user || user.role === 'viewer' || (msg.type === 'resolve' && user.role !== 'admin')) {
                return ws.close(1008)
              }
              const path = '/v1/fleet/missions' + (msg.type === 'register' ? '' : '/' + msg.mission + '/' + msg.type)
              const body = msg.type === 'register' ? { run_id: msg.run_id, scenario_id: msg.scenario_id } :
                msg.type === 'cancel' ? { version: msg.version } : { version: msg.version, reason: msg.reason }
              const receipt = await call(socketPath, token, path, msg.key, body)
              response = reply.parse({ type: 'receipt', key: msg.key, receipt })
            }
            if (ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(response))
          } catch (error) {
            if (ws.readyState === WebSocket.OPEN) {
              ws.send(JSON.stringify({ type: 'error', status: error.status ?? 503 }))
              if (!user || error.status === 401 || error.status === 403) ws.close(1008)
            }
          } finally { busy = false }
        })
      })
    },
    close() {
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

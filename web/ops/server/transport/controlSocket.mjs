import { WebSocket, WebSocketServer } from 'ws'
import { manualSession } from '../application/manualSession.mjs'

export function controlSocket(login, preview, ops) {
  let closing = false
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 512, perMessageDeflate: false })
  let owner = null
  let media = null

  function connect(ws) {
    const client = {
      get open() {
        return ws.readyState === WebSocket.OPEN
      },
      get bufferedAmount() {
        return ws.bufferedAmount
      },
      send(packet) {
        ws.send(JSON.stringify(packet))
      },
      close(code, reason) {
        ws.close(code, reason)
      },
    }
    const ownership = {
      owns: () => owner === ws,
      occupied: () => owner !== null,
      claimOwner() {
        owner = ws
      },
      releaseOwner() {
        owner = null
        if (closing) ops.close()
      },
      setMedia(value) {
        media = value
      },
    }
    const session = manualSession({ client, login, ops, preview, ownership })
    ws.on('close', () => session.disconnect())
    ws.on('error', () => session.disconnect())
    ws.on('message', (raw, binary) => {
      if (binary) return session.disconnect()
      try {
        void session.onMessage(JSON.parse(raw.toString()))
      } catch {
        session.disconnect()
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
      const item = media.cameras.nextFrame(view, req.headers['x-last-sequence'])
      if (!item) return res.writeHead(204).end()
      if (ownerFrame) res.setHeader('X-Frame-Key', item.frameKey)
      res
        .writeHead(200, {
          'Content-Type': 'image/jpeg',
          'X-Sequence': item.sequence,
          'X-Source-Ms': item.sourceMs,
          'X-Ingress-Ms': item.ingressMs,
        })
        .end(item.bytes)
    },
    upgrade(req, socket, head) {
      sockets.handleUpgrade(req, socket, head, connect)
    },
    close() {
      closing = true
      if (!owner) ops.close()
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

import { serveRecordings } from './recordings.ts'
import { detectionSession } from '../application/detection.ts'
import type { Detect } from '../domain/ports.ts'
import type { Camera } from '../../contracts/manual.ts'
import type { Login, Preview } from '../domain/ports.ts'
import type { Media, SessionOptions } from '../application/manualSession.ts'
import type { operations } from './operations.ts'
import type { IncomingMessage, ServerResponse } from 'node:http'
import type { Duplex } from 'node:stream'
import { WebSocket, WebSocketServer } from 'ws'
import { manualSession } from '../application/manualSession.ts'

export function controlSocket(
  login: Login,
  preview: Preview,
  ops: ReturnType<typeof operations>,
  detect?: Detect,
  recordings?: SessionOptions['recordings'],
) {
  let closing = false
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 512, perMessageDeflate: false })
  let owner: WebSocket | null = null
  let media: Media | null = null
  let detector: ReturnType<typeof detectionSession> | undefined

  function connect(ws: WebSocket) {
    const client: SessionOptions['client'] = {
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
    const ownership: SessionOptions['ownership'] = {
      owns: () => owner === ws,
      occupied: () => owner !== null,
      claimOwner() {
        owner = ws
      },
      releaseOwner() {
        owner = null
        if (closing) closeStores()
      },
      setMedia(value) {
        detector?.close()
        detector = value && detect ? detectionSession(detect) : undefined
        media = value
      },
    }
    const session = manualSession({ client, login, ops, preview, ownership, recordings })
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

  function closeStores() {
    ops.close()
    recordings?.archive.close()
  }

  return {
    operations: ops,
    recordings: recordings && serveRecordings(recordings.archive, ops.recordingsActor),
    frame(view: Camera | 'detection', req: IncomingMessage, res: ServerResponse) {
      res.setHeader('Cache-Control', 'no-store')
      res.setHeader('Cross-Origin-Resource-Policy', 'same-origin')
      if (!media?.alive() || req.headers['sec-fetch-site'] !== 'same-origin') return res.writeHead(403).end()
      const ownerFrame = req.headers['x-preview-session'] === media.mediaKey
      if (!ownerFrame && !ops.canObserve(req.headers['x-observe-session'])) return res.writeHead(403).end()
      if (view === 'detection') {
        const current = media
        if (!detector) return res.writeHead(204).end()
        void detector
          .read(req.headers['x-detection-id'])
          .then((packet) => {
            if (res.destroyed) return
            if (
              media !== current ||
              !current.alive() ||
              (!ownerFrame && !ops.canObserve(req.headers['x-observe-session']))
            )
              return res.writeHead(403).end()
            if (!packet || current.cameras.status !== 'started') return res.writeHead(204).end()
            res.writeHead(200, { 'Content-Type': 'application/json' }).end(JSON.stringify(packet))
          })
          .catch(() => res.destroy())
        return
      }
      const item = media.cameras.nextFrame(view, req.headers['x-last-sequence'])
      if (!item) return res.writeHead(204).end()
      if (view === 'external' && detector && req.headers['x-detect'] === '1') {
        const id = detector.start(item)
        if (id) res.setHeader('X-Detection-Id', id)
        else res.setHeader('X-Detection-Status', 'busy')
      }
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
    upgrade(req: IncomingMessage, socket: Duplex, head: Buffer) {
      sockets.handleUpgrade(req, socket, head, connect)
    },
    close() {
      closing = true
      if (!owner) closeStores()
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
    },
  }
}

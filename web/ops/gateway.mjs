// One read-only upstream per console, independent of the number of browser tabs.
import { createServer } from 'node:http'
import { readFileSync } from 'node:fs'
import { join } from 'node:path'
import { fileURLToPath, pathToFileURL } from 'node:url'
import sirv from 'sirv'
import { WebSocket, WebSocketServer } from 'ws'
import { simulator } from './simulator.mjs'
import { reportSchema } from './src/analysis.ts'
import { boardSchema } from './src/protocol.ts'

function portNumber(value) {
  if (!Number.isInteger(value) || value < 1 || value > 65535) throw Error('잘못된 포트')
  return value
}

export function viewer(directory, actor) {
  let account
  try {
    account = JSON.parse(readFileSync(join(directory, 'actors.json'), 'utf8'))[actor]
  } catch {
    throw Error('OPS_SECRETS 계정 설정을 확인하세요.')
  }
  if (account?.role !== 'viewer' || !/^[a-f0-9]{64}$/.test(account.token)) {
    throw Error('조회 전용 계정이 필요합니다.')
  }
  return account.token
}

export function recorder(directory) {
  let account
  try {
    account = JSON.parse(readFileSync(join(directory, 'actors.json'), 'utf8')).gateway
  } catch {
    throw Error('OPS_SECRETS 경로를 확인하세요.')
  }
  if (account?.role !== 'gateway' || !/^[a-f0-9]{64}$/.test(account.token)) {
    throw Error('명령 기록용 gateway 계정이 필요합니다.')
  }
  return account.token
}

export function gateway({ sorting, production, fleet, token, gatewayKey, apiPort = 18475, container = false, simulate = false, audited = false, dist = fileURLToPath(new URL('./dist', import.meta.url)) }) {
  if (sorting && (fleet || production || token || simulate || audited || container)) throw Error('분류 기록 전용 모드 필요')
  if ((fleet && production) || ((fleet || production) && (token || simulate || audited || container))) throw Error('기록 전용 모드 필요')
  const base = container ? 'http://api:8000/v1' : 'http://127.0.0.1:' + portNumber(apiPort) + '/v1'
  if (audited && !/^[a-f0-9]{64}$/.test(gatewayKey)) throw Error('기록 계정 누락')
  const virtual = audited ? simulator(base, gatewayKey) : simulate ? simulator() : null
  let manual
  const endpoint = base + '/monitor'
  const assets = sirv(dist, { etag: true, extensions: ['html'] })
  const publicFiles = new Set(['/', '/index.html', '/whole-arm-cycle.mp4', '/motionbrain-preview.gif'])
  const host = () => '127.0.0.1:' + server.address().port
  async function report(req, res) {
    res.setHeader('Cache-Control', 'no-store')
    res.setHeader('Cross-Origin-Resource-Policy', 'same-origin')
    res.setHeader('X-Content-Type-Options', 'nosniff')
    if (!token || req.method !== 'GET' || req.headers['x-ops-read'] !== 'analysis' ||
        req.headers['sec-fetch-site'] !== 'same-origin') return res.writeHead(403).end()
    const query = new URLSearchParams(req.url.slice('/analysis?'.length))
    for (const [key, value] of query) {
      if (query.getAll(key).length !== 1 ||
          !(key === 'job_id' && /^[a-f0-9]{8}(?:-[a-f0-9]{4}){3}-[a-f0-9]{12}$/.test(value) ||
            key === 'before' && /^[1-9][0-9]{0,18}$/.test(value))) return res.writeHead(400).end()
    }
    try {
      const response = await fetch(base + '/analysis?' + query, {
        headers: { Authorization: 'Bearer ' + token }, redirect: 'error', signal: AbortSignal.timeout(5500),
      })
      if (!response.ok) {
        await response.body?.cancel()
        return res.writeHead(503).end()
      }
      const data = reportSchema.parse(await response.json())
      if (data.job_id !== query.get('job_id')) throw Error('작업 불일치')
      res.writeHead(200, { 'Content-Type': 'application/json' }).end(JSON.stringify(data))
    } catch {
      res.writeHead(503).end()
    }
  }
  const server = createServer((req, res) => {
    if (req.headers.host !== host() || !['GET', 'HEAD'].includes(req.method)) {
      res.writeHead(403).end()
      return
    }
    const path = req.url.split('?')[0]
    if (container && path === '/readyz') {
      const options = { redirect: 'error', signal: AbortSignal.timeout(3500) }
      fetch(base + '/simulation/readyz', { ...options, headers: {
        Authorization: 'Bearer ' + token, 'X-Simulation-Gateway': gatewayKey,
      } }).then(async response => {
        await response.body?.cancel()
        res.writeHead(response.ok ? 200 : 503).end()
      }).catch(() => res.writeHead(503).end())
      return
    }
    if (sorting && path === '/sorting-report') {
      if (req.headers['sec-fetch-site'] !== 'same-origin' || req.headers['x-ops-read'] !== 'sorting') {
        return res.writeHead(403).end()
      }
      return res.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store',
        'Cross-Origin-Resource-Policy': 'same-origin' }).end(JSON.stringify(sorting))
    }
    if (path === '/capabilities') {
      res.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store',
        'Cross-Origin-Resource-Policy': 'same-origin' })
      res.end(JSON.stringify({ ...(manual && { manual: true }), ...(sorting && { sorting: true }), ...(production && { production: true }), ...(fleet && { fleet: true }), ...(fleet?.control && { dispatch: true }), live: Boolean(token), control: audited ? 'authorized' : simulate ? 'simulation' : null }))
      return
    }
    if (manual && (path === '/manual/external' || path === '/manual/gripper')) {
      if (req.method !== 'GET') return res.writeHead(405, { Allow: 'GET' }).end()
      return manual.frame(path.slice('/manual/'.length), req, res)
    }
    if (path === '/manual' && req.method === 'HEAD') {
      return res.writeHead(manual ? 204 : 404, { 'Cache-Control': 'no-store' }).end()
    }
    if (path === '/analysis') return void report(req, res)
    if (!publicFiles.has(path) && !/^\/assets\/index-[A-Za-z0-9_-]+\.(js|css)$/.test(path)) {
      res.writeHead(404).end()
      return
    }
    res.setHeader('Content-Security-Policy', "default-src 'self'; connect-src 'self' ws://" + host() +
      "; img-src 'self' data:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
    res.setHeader('Cross-Origin-Resource-Policy', 'same-origin')
    res.setHeader('X-Content-Type-Options', 'nosniff')
    if (req.headers.range) {
      const range = /^bytes=(\d{1,12})-(\d{0,12})$/.exec(req.headers.range)
      if (!range || (range[2] && Number(range[2]) < Number(range[1]))) {
        res.writeHead(416).end()
        return
      }
    }
    assets(req, res)
  })
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 256, perMessageDeflate: false })
  let timer, reading = false, cached, cursor, lastBeat = 0
  const subscribers = sockets.clients

  function send(ws, message) {
    if (ws.readyState !== WebSocket.OPEN) return
    if (ws.bufferedAmount > 1024 * 1024) return ws.terminate()
    ws.send(message)
  }

  async function poll() {
    if (reading || !subscribers.size) return
    reading = true
    try {
      const url = new URL(endpoint)
      if (cursor) url.searchParams.set('since', cursor)
      const response = await fetch(url, {
        headers: { Authorization: 'Bearer ' + token },
        redirect: 'error', signal: AbortSignal.timeout(1200),
      })
      if (response.status === 200) {
        const board = boardSchema.parse(await response.json())
        cursor = board.cursor
        cached = JSON.stringify({ type: 'snapshot', board })
      } else if (response.status !== 204 || !cached) {
        await response.body?.cancel()
        throw Error('조회 실패')
      }
      const beat = Date.now() - lastBeat >= 750
      if (beat) lastBeat = Date.now()
      for (const ws of subscribers) {
        if (ws.cursor !== cursor) {
          send(ws, cached)
          ws.cursor = cursor
        } else if (beat) send(ws, JSON.stringify({ type: 'current', cursor }))
      }
    } catch {
      cached = cursor = undefined
      const beat = Date.now() - lastBeat >= 750
      if (beat) lastBeat = Date.now()
      for (const ws of subscribers) {
        if (beat || ws.cursor !== null) send(ws, '{"type":"unavailable"}')
        ws.cursor = null
      }
    } finally {
      reading = false
      if (subscribers.size) timer = setTimeout(poll, cursor ? 75 : 400)
      else cached = cursor = undefined
    }
  }

  server.on('upgrade', (req, socket, head) => {
    socket.on('error', () => socket.destroy())
    if (manual && req.url === '/manual' && req.headers.host === host() && req.headers.origin === 'http://' + host()) {
      return manual.upgrade(req, socket, head)
    }
    const sim = req.url === (audited ? '/authorized' : '/simulation') && virtual
    const live = req.url === '/live' && token && subscribers.size < 50
    const replay = req.url === '/production' ? production : req.url === '/fleet' ? fleet : req.url === '/fleet-control' && fleet?.control
    if ((!sim && !live && !replay) || req.headers.host !== host() || req.headers.origin !== 'http://' + host()) {
      socket.end('HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n')
      return
    }
    if (replay) return replay.upgrade(req, socket, head)
    if (sim) return virtual.upgrade(req, socket, head)
    sockets.handleUpgrade(req, socket, head, ws => {
      ws.on('error', () => ws.terminate())
      ws.on('message', () => ws.close(1008, 'read only'))
      ws.on('close', () => {
        if (!subscribers.size) {
          clearTimeout(timer)
          if (!reading) cached = cursor = undefined
        }
      })
      if (subscribers.size === 1) poll()
    })
  })
  const ping = setInterval(() => {
    for (const ws of subscribers) {
      if (ws.waiting) ws.terminate()
      else {
        ws.waiting = true
        ws.once('pong', () => { ws.waiting = false })
        ws.ping()
      }
    }
  }, 5000)
  ping.unref()
  server.on('close', () => clearInterval(ping))
  return {
    server,
    enableManual(channel) {
      if (manual || server.listening || container || !token || !audited) throw Error('로컬 통합 콘솔이 필요합니다.')
      manual = channel
    },
    liveCount: () => subscribers.size,
    close() {
      production?.close()
      fleet?.close()
      virtual?.close()
      for (const ws of subscribers) ws.terminate()
      manual?.close()
      sockets.close()
      server.close()
    },
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const integrated = process.argv.includes('--console')
  const container = integrated && process.argv.includes('--container') && process.env.OPS_SECRETS === '/run/secrets'
  const audited = integrated || process.argv.includes('--audited')
  const simulate = audited || process.argv.includes('--simulation')
  const port = portNumber(Number(integrated ? process.env.CONSOLE_PORT ?? 18479 :
    simulate ? process.env.SIM_PORT ?? (audited ? 18478 : 18477) : process.env.LIVE_PORT ?? 18476))
  const apiPort = simulate && !audited ? undefined : portNumber(Number(process.env.OPS_PORT ?? 18475))
  const relay = gateway({
    simulate, audited, container,
    gatewayKey: audited ? recorder(process.env.OPS_SECRETS) : undefined,
    token: simulate && !integrated ? undefined : viewer(process.env.OPS_SECRETS, process.env.OPS_VIEWER ?? 'viewer'),
    apiPort,
  })
  if (process.argv.includes('--manual')) {
    if (!integrated || process.argv.includes('--container')) throw Error('로컬 통합 콘솔이 필요합니다.')
    const { localManual } = await import('./manual.mjs')
    relay.enableManual(localManual(process.env.OPS_SECRETS, apiPort))
  }
  relay.server.listen(port, container ? '0.0.0.0' : '127.0.0.1', () => console.log('http://127.0.0.1:' + port + (process.argv.includes('--manual') ? '/#manual' : integrated || !simulate ? '/#live' : audited ? '/#authorized' : '/#simulation')))
  if (container) {
    // Internal Compose network only. Never include session or job identifiers.
    const metrics = createServer(async (req, res) => {
      if (req.url !== '/metrics' || req.method !== 'GET') return res.writeHead(404).end()
      const ready = await fetch('http://127.0.0.1:' + port + '/readyz',
        { signal: AbortSignal.timeout(4000) }).then(r => r.ok, () => false)
      res.writeHead(200, { 'Content-Type': 'text/plain; version=0.0.4' })
      res.end('# TYPE mb_ops_console_ready gauge\nmb_ops_console_ready ' + Number(ready) +
        '\n# TYPE mb_ops_live_clients gauge\nmb_ops_live_clients ' + relay.liveCount() + '\n')
    })
    metrics.listen(9091, '0.0.0.0')
    relay.server.on('close', () => metrics.close())
  }
  process.once('SIGTERM', relay.close)
  process.once('SIGINT', relay.close)
}

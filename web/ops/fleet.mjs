import { spawn } from 'node:child_process'
import { existsSync, mkdtempSync, rmSync } from 'node:fs'
import { get } from 'node:http'
import { tmpdir } from 'node:os'
import { join, resolve } from 'node:path'
import { fileURLToPath, pathToFileURL } from 'node:url'
import { WebSocket, WebSocketServer } from 'ws'
import { productionChannel } from './production.mjs'
import { dispatchChannel } from './dispatch.mjs'
import { officeView } from './src/dispatchProtocol.ts'
import { gateway } from './gateway.mjs'
import { advance, fleetFrame } from './src/fleetProtocol.ts'

function snapshot(socketPath, known) {
  return new Promise((resolve, reject) => {
    get({ socketPath, path: '/v1/fleet/snapshot' + (known ? '?known=' + known : ''),
      signal: AbortSignal.timeout(1500) }, res => {
      const chunks = []
      let length = 0
      res.on('error', reject)
      if (res.statusCode !== 200) return res.destroy(Error('조회 실패'))
      res.on('data', chunk => {
        length += chunk.length
        if (length > 1_000_000) res.destroy(Error('스냅샷 크기 초과'))
        else chunks.push(chunk)
      })
      res.on('end', () => {
        try { resolve(JSON.parse(Buffer.concat(chunks).toString())) } catch (error) { reject(error) }
      })
    }).on('error', reject)
  })
}

export function parseOffice(data) {
  const parsed = officeView.safeParse(data)
  if (parsed.success) return parsed.data
  return officeView.parse({ ...data, frame: null, fresh: false, observation_error: true })
}

export function fleetRelay(read, control) {
  const server = new WebSocketServer({ noServer: true, maxPayload: 256, perMessageDeflate: false })
  let timer, active = false, cached
  async function poll() {
    if (active || !server.clients.size) return
    active = true
    try {
      const data = await read(cached?.instance)
      cached = control ? parseOffice(data) : advance(cached, fleetFrame.parse(data))
    } catch {
      cached = undefined
    } finally {
      active = false
    }
    const { recording, ...tick } = cached ?? {}
    let full
    for (const ws of server.clients) {
      if (ws.readyState !== WebSocket.OPEN) continue
      if (ws.bufferedAmount > 1_000_000) { ws.terminate(); continue }
      if (!cached) ws.send('{"unavailable":true}')
      else if (control || ws.instance !== cached.instance) ws.send(full ??= JSON.stringify(cached))
      else ws.send(JSON.stringify(tick))
      ws.instance = cached?.instance
    }
    if (server.clients.size) timer = setTimeout(poll, cached ? (control ? 500 : 200) : 800)
  }
  return {
    control,
    upgrade(req, socket, head) {
      if (server.clients.size >= 50) return socket.destroy()
      server.handleUpgrade(req, socket, head, ws => {
        ws.on('error', () => ws.terminate())
        ws.on('message', () => ws.close(1008, 'read only'))
        ws.on('close', () => {
          if (!server.clients.size) clearTimeout(timer)
        })
        if (server.clients.size === 1) void poll()
      })
    },
    close() {
      control?.close()
      clearTimeout(timer)
      for (const ws of server.clients) ws.terminate()
      server.close()
    },
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const dispatch = process.argv[2] === '--dispatch'
  const production = process.argv[2] === '--production'
  const port = Number(process.env.FLEET_PORT ?? (production ? 18484 : dispatch ? 18483 : 18482))
  if (process.argv.length !== (dispatch || production ? 4 : 3) || !Number.isInteger(port) || port < 0 || port > 65535) {
    throw Error('실행 모드에 맞는 디렉터리와 FLEET_PORT 설정을 확인하세요.')
  }
  const dist = production && process.env.PRODUCTION_DIST ? resolve(process.env.PRODUCTION_DIST)
    : fileURLToPath(new URL('./dist', import.meta.url))
  if (!existsSync(join(dist, 'index.html'))) throw Error('npm run build를 먼저 실행하세요.')
  const temp = mkdtempSync(join(tmpdir(), 'mb-fleet-'))
  const socket = join(temp, 'api.sock')
  const relay = production ? gateway({ production: productionChannel(socket), dist })
    : gateway({ fleet: fleetRelay(known => snapshot(socket, known), dispatch ? dispatchChannel(socket) : null) })
  const api = spawn('python3', ['-B', '-m', production ? 'services.ops.production_worker' : dispatch ? 'services.ops.office_api' : 'services.ops.fleet', resolve(process.argv.at(-1)), '--uds', socket],
    { cwd: fileURLToPath(new URL('../../', import.meta.url)), stdio: 'inherit' })
  let stopping = false
  function stop() {
    if (stopping) return
    stopping = true
    relay.close()
    api.kill('SIGTERM')
  }
  process.once('SIGINT', stop)
  process.once('SIGTERM', stop)
  api.on('error', err => { console.error(err.message); process.exitCode = 1 })
  api.once('close', () => {
    if (!stopping) { process.exitCode = 1; stop() }
    rmSync(temp, { recursive: true, force: true })
  })
  relay.server.on('error', error => { console.error(error.message); process.exitCode = 1; stop() })
  relay.server.listen(port, '127.0.0.1', () =>
    console.log('http://127.0.0.1:' + relay.server.address().port + (production ? '/#production' : '/#fleet')))
}

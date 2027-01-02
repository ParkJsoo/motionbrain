import { readFileSync } from 'node:fs'
import { createServer } from 'node:http'
import { join } from 'node:path'
import { pathToFileURL } from 'node:url'
import { localManual } from './server/console.ts'

function consoleHost(port: number) {
  return port === 80 ? 'motionbrain.localhost' : 'motionbrain.localhost:' + port
}

function portNumber(value: number) {
  if (!Number.isInteger(value) || value < 1 || value > 65535) throw Error('잘못된 포트')
  return value
}

// Serve a single build for the lifetime of this process, even during a rebuild.
function assets(directory: string) {
  const files = new Map<string, { type: string; body: string | Buffer }>()
  const html = readFileSync(join(directory, 'index.html'), 'utf8')
  const page = { type: 'text/html; charset=utf-8', body: html }
  files.set('/', page)
  files.set('/index.html', page)
  for (const [, path, ext] of html.matchAll(/(?:src|href)="(\/assets\/index-[\w-]+\.(js|css))"/g)) {
    const type = ext === 'js' ? 'text/javascript' : 'text/css'
    files.set(path, { type, body: readFileSync(join(directory, path)) })
  }
  return files
}

export function gateway(
  manual: ReturnType<typeof localManual> | null,
  directory: string | null = join(import.meta.dirname, 'build'),
) {
  const files = directory ? assets(directory) : new Map<string, { type: string; body: string | Buffer }>()
  function host() {
    const address = server.address()
    if (!address || typeof address === 'string') return null
    return consoleHost(address.port)
  }
  const server = createServer((req, res) => {
    if (!req.url || !req.method || req.headers.host !== host()) {
      return res.writeHead(403).end()
    }
    res.setHeader('Cache-Control', 'no-store')
    res.setHeader(
      'Content-Security-Policy',
      "default-src 'self'; connect-src 'self' ws://" +
        host() +
        "; img-src 'self' blob:; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
    )
    res.setHeader('Cross-Origin-Resource-Policy', 'same-origin')
    res.setHeader('X-Content-Type-Options', 'nosniff')
    const path = req.url.split('?')[0]
    if (manual?.recordings && (path === '/recordings' || path.startsWith('/recordings/'))) {
      void manual.recordings(req, res, path)
      return
    }
    if (!['GET', 'HEAD'].includes(req.method)) return res.writeHead(403).end()
    if (
      manual &&
      (path === '/manual/external' || path === '/manual/gripper' || path === '/manual/detection')
    ) {
      if (req.method !== 'GET') return res.writeHead(405, { Allow: 'GET' }).end()
      if (path === '/manual/detection') return manual.frame('detection', req, res)
      return manual.frame(path === '/manual/external' ? 'external' : 'gripper', req, res)
    }
    if (path === '/manual' && req.method === 'HEAD') return res.writeHead(manual ? 204 : 503).end()
    const file = files.get(path)
    if (!file) return res.writeHead(404).end()
    res.writeHead(200, { 'Content-Type': file.type }).end(file.body)
  })
  server.on('upgrade', (req, socket, head) => {
    socket.on('error', () => socket.destroy())
    if (manual && req.headers.host === host() && req.headers.origin === 'http://' + host()) {
      if (req.url === '/manual') return manual.upgrade(req, socket, head)
      if (req.url === '/operations') return manual.operations.upgrade(req, socket, head)
    }
    socket.end('HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n')
  })
  return {
    server,
    close() {
      manual?.close()
      server.close()
    },
  }
}

if (process.argv[1] && import.meta.url === pathToFileURL(process.argv[1]).href) {
  const port = portNumber(Number(process.env.CONSOLE_PORT ?? 18479))
  const apiPort = portNumber(Number(process.env.OPS_PORT ?? 18475))
  const args = process.argv.slice(2)
  if (args.some((arg) => !['--console', '--manual'].includes(arg))) throw Error('지원하지 않는 실행 옵션')
  const manual = args.includes('--manual') ? localManual(process.env.OPS_SECRETS, apiPort) : null
  const relay = gateway(manual)
  relay.server.listen(port, '127.0.0.1', () => console.log('http://' + consoleHost(port) + '/'))
  process.once('SIGTERM', relay.close)
  process.once('SIGINT', relay.close)
}

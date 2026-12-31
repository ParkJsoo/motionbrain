import { randomUUID } from 'node:crypto'
import { Worker } from 'node:worker_threads'
import { WebSocketServer, WebSocket } from 'ws'
import { statusReadFailure, isCurrentObservation } from './contracts/incident.ts'
import { report } from './src/opsProtocol.ts'
import { authenticate } from './access.mjs'
import { failureReason, ReadTimeout } from './controller.mjs'

export function journal(path) {
  const worker = new Worker(new URL('./journal.mjs', import.meta.url), { workerData: path })
  const pending = new Map()
  let serial = 0, failed = false, ready = false, closing = false
  function fail() {
    if (!failed) console.error('관제 기록 저장 실패 · 저장 경로와 디스크를 확인하세요.')
    if (failed) return
    failed = true
    for (const { reject } of pending.values()) reject(Error('저장소 오류'))
    pending.clear()
  }
  const watch = setInterval(() => {
    const first = pending.values().next().value
    if (first && performance.now() - first.at > 2500) fail()
  }, 500)
  watch.unref()
  worker.on('error', fail)
  worker.on('exit', () => { if (!closing || pending.size) fail() })
  worker.on('message', ({ key, result, error, ready: started }) => {
    if (started) ready = true
    else if (error) fail()
    else {
      pending.get(key)?.resolve(result)
      pending.delete(key)
    }
  })
  return {
    get healthy() { return ready && !failed && !closing },
    run(message) {
      if (pending.size >= 512) fail()
      if (failed || closing) return Promise.reject(Error('저장소 오류'))
      return new Promise((resolve, reject) => {
        const key = ++serial
        pending.set(key, { resolve, reject, at: performance.now() })
        worker.postMessage({ key, message })
      })
    },
    close() {
      if (closing) return
      clearInterval(watch)
      closing = true
      worker.postMessage({ message: { type: 'close' } })
    },
  }
}

export function operations(base, controller, path) {
  const storage = journal(path)
  const sockets = new WebSocketServer({ noServer: true, maxPayload: 2048, perMessageDeflate: false })
  const subscribers = new Set()
  const samples = []
  let current = null, sample = null, issue = '', observing = false, closed = false
  let generation = 0, timedOut = false
  let summary = null, refreshing = false
  const snapshot = () => ({
    sample, issue, operator: current?.actor ?? null, phase: current?.phase ?? null,
    cameras: current?.feeds.metrics() ?? { external: null, gripper: null },
    videoFault: current?.feeds.failure ?? '',
  })
  function append(event, source) {
    const context = !source || source === current ? snapshot() : null
    const write = storage.run({ type: 'append', event: { at: Date.now(), ...event, context,
      actor: source?.actor ?? 'system', session: source?.id } })
    if (event.kind === 'intent') return write
    void write.catch(() => {})
  }
  function observe(reading, start) {
    const at = Date.now()
    sample = { at, reading, elapsed: Math.round(performance.now() - start) }
    samples.push(sample)
    if (samples.length > 60) samples.shift()
    if (issue) append({ kind: 'session', action: '상태 수신 재개', detail: reading.state }, current)
    issue = ''
    timedOut = false
  }
  async function poll() {
    if (current || observing || !subscribers.size) return
    observing = true
    const epoch = generation
    const start = performance.now()
    try {
      const reading = await controller.monitor(()=>!current && !closed && epoch===generation)
      if (!current && !closed && epoch === generation) observe(reading, start)
    } catch (error) {
      if (current || closed || epoch !== generation) return
      const reason = failureReason(error)
      const timeout = error instanceof ReadTimeout
      if (issue !== reason && !(timedOut && timeout)) {
        append({ kind:'fault', code:statusReadFailure, action:'상태 조회', detail:reason })
      }
      timedOut = timeout
      issue = reason
      sample = null
    } finally {
      observing = false
    }
  }

  function send(ws, packet) {
    if (ws.readyState !== WebSocket.OPEN) return
    if (ws.bufferedAmount > 256000) return ws.terminate()
    ws.send(JSON.stringify(packet))
  }
  // Read-only access is scoped to this subscriber and the current operator session.
  function observerKey(client) {
    if (!current || current.feeds.status !== 'started' || !client.account.canControl ||
        client.account.actor !== current.actor || performance.now() - client.verified >= 5000) return null
    if (client.source !== current.id) {
      client.source = current.id
      client.preview = randomUUID()
    }
    return client.preview
  }
  function monitor(client) {
    if (!subscribers.has(client)) return
    const { actor, role } = client.account
    send(client.ws, { type: 'monitor', actor, role, health: snapshot(), observerKey: observerKey(client), samples, now: Date.now(),
      storage: storage.healthy, summary: storage.healthy ? summary : null })
  }
  async function refresh() {
    if (refreshing || !subscribers.size || !storage.healthy) return
    refreshing = true
    try { summary = await storage.run({ type: 'summary' }) }
    catch { summary = null }
    finally { refreshing = false }
  }

  function connect(ws) {
    const client = { ws }
    let busy = false, checking = false
    const deadline = setTimeout(() => ws.terminate(), 4000)
    ws.on('error', () => ws.terminate())
    ws.once('close', () => {
      clearTimeout(deadline)
      subscribers.delete(client)
      if (!subscribers.size && !current) {
        generation++
        controller.cancelReads()
        sample = null
      }
    })
    ws.on('message', async (raw, binary) => {
      if (binary || busy) return ws.close(1008)
      busy = true
      try {
        const message = JSON.parse(raw.toString())
        if (!client.account) {
          client.account = await authenticate(base, message)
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
        if (request.type === 'review') {
          if (!client.account.canControl) return send(ws, { type: 'error', message: '처리 권한이 없습니다.' })
          await client.account.verify()
          if (!subscribers.has(client) || ws.readyState !== WebSocket.OPEN) return
          request.actor = client.account.actor
          request.observedAt = !issue && sample && isCurrentObservation(Date.now(), sample.at) ? sample.at : null
        }
        const result = await storage.run(request)
        if (request.type === 'review') await refresh()
        if (subscribers.has(client)) send(ws, { type: request.type, result })
      } catch {
        if (client.account && !storage.healthy) send(ws, { type: 'error', message: '기록 저장소를 확인하세요.' })
        else ws.close(1008)
      } finally { busy = false }
    })
    client.tick = () => {
      if (!client.started) return
      const age = performance.now() - client.verified
      if (age >= 5000) return ws.terminate()
      if (age >= 3000 && !checking) {
        checking = true
        client.account.verify().then(() => {
          checking = false
          client.verified = performance.now()
        }, () => ws.terminate())
      }
      monitor(client)
    }
  }

  let tick = 0
  const timer = setInterval(() => {
    // Keep the camera age meaningful between full reports without doing more device I/O.
    if (++tick % 4 !== 0) {
      if (current?.feeds.status === 'started') {
        for (const client of subscribers) {
          if (client.started && performance.now() - client.verified < 5000) {
            send(client.ws, { type: 'metrics', now: Date.now(), health: snapshot(), observerKey: observerKey(client) })
          }
        }
      }
      return
    }
    void poll()
    void refresh()
    for (const client of subscribers) client.tick()
  }, 250)

  return {
    upgrade(req, socket, head) { sockets.handleUpgrade(req, socket, head, connect) },
    get healthy() { return storage.healthy },
    canObserve(key) {
      if (!key) return false
      for (const client of subscribers) {
        if (client.started && client.ws.readyState === WebSocket.OPEN && observerKey(client) === key) return true
      }
      return false
    },
    claim(actor, feeds) {
      const source = { actor, feeds, id: randomUUID(), phase: null }
      generation++
      controller.cancelReads()
      current = source
      sample = null
      append({ kind: 'session', action: '조작권 획득', detail: '제어기 확인 시작' }, source)
      return {
        device: controller.scoped(event => append(event, source)),
        phase(value) { source.phase = value },
        unavailable(reason, timeout) {
          if (current!==source) return
          issue = reason
          timedOut = timeout
          sample = null
        },
        sample(reading, start) { if (current === source) observe(reading, start) },
        release() {
          if (current !== source) return
          append({ kind: 'session', action: '조작 연결 종료', detail: '조작권 반납' }, source)
          current = null
          sample = null
        },
      }
    },
    close() {
      closed = true
      controller.cancelReads()
      clearInterval(timer)
      for (const ws of sockets.clients) ws.terminate()
      sockets.close()
      storage.close()
    },
  }
}

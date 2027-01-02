import type { AppliedOutput } from '../contracts/recordings.ts'
import { recordingArchive } from '../server/infrastructure/recordingArchive.ts'
import type { Detect, PreviewFrame } from '../server/domain/ports.ts'
import type { TestContext } from 'node:test'
import type { Server, IncomingMessage } from 'node:http'
import type { Preview } from '../server/domain/ports.ts'
import type { Camera } from '../contracts/manual.ts'
import assert from 'node:assert/strict'
import { once } from 'node:events'
import { createServer, request } from 'node:http'
import { buffer } from 'node:stream/consumers'
import { WebSocket } from 'ws'
import { setTimeout as delay } from 'node:timers/promises'
import { controller, outputReader } from '../server/infrastructure/controller.ts'
import { gateway } from '../gateway.ts'
import { manualChannel } from '../server/console.ts'

export interface Fixture {
  light?: boolean
  calls: Record<string, string>[]
  reads: string[]
  cancelled: string[]
  role: string
  stopMismatch: boolean
  bootId: string
  peers: { ws: WebSocket; loading?: Promise<unknown> | null; error?: unknown }[]
  actionGate?: Promise<void>
  statusGate?: Promise<void> | null
  lightGate?: Promise<void>
  releaseGate?: Promise<void>
  waitLease?: Promise<void>
  slowRead?: string | null
  slowBody?: boolean
  slowMs?: number
  stall?: string | null
  readDelay?: Record<string, number> | null
  legacy?: boolean
  revoked?: boolean
  competingArm?: boolean
  lostDisarm?: boolean
  delayDisarm?: number
  delayMove?: number
  lightMismatch?: boolean
  slowReleaseCheck?: boolean
  slowReleasePost?: boolean
  lateRenewal?: (id: number) => object
  rejectRenewal?: (id: number) => void
  drop?: string
  badLease?: boolean
  failCamera?(reason: string): void
  outputDrop?: number
  outputGate?: Promise<void>
  freeze?: Camera
  externalSize?: PreviewFrame['size']
  frames?: Partial<Record<Camera, string>>
  origin: string
  url: string
  connect(path: string, origin?: string, authority?: string): WebSocket
  request(
    path: string,
    options?: { method?: string; headers?: Record<string, string>; payload?: string },
  ): Promise<IncomingMessage & { body: Buffer }>
}

export const token = 'a'.repeat(64)
const bootId = 'b'.repeat(32)
const credential = 'fixture-device-key'

export async function listen(t: TestContext, server: Server) {
  server.listen(0, '127.0.0.1')
  await once(server, 'listening')
  t.after(() => {
    server.close()
    server.closeAllConnections()
  })
  const address = server.address()
  assert.ok(address && typeof address !== 'string')
  return address.port
}

export async function setup(
  t: TestContext,
  {
    browser = false,
    path = ':memory:',
    detect,
    recordings,
  }: {
    browser?: boolean
    path?: string
    detect?: Detect
    recordings?: string
  } = {},
) {
  const data: Fixture = {
    origin: '',
    url: '',
    connect() {
      throw Error('pending')
    },
    request() {
      throw Error('pending')
    },
    light: false,
    calls: [],
    reads: [],
    cancelled: [],
    role: 'operator',
    stopMismatch: false,
    bootId,
    peers: [],
  }
  t.after(async () => {
    for (const peer of data.peers) {
      peer.ws.terminate()
      await peer.loading
      assert.ifError(peer.error)
    }
  })
  const apiPort = await listen(
    t,
    createServer((req, res) => {
      assert.equal(req.url, '/v1/me')
      assert.equal(req.headers.authorization, 'Bearer ' + token)
      res.end(JSON.stringify({ actor: 'local', role: data.role }))
    }),
  )
  const motors = Array.from({ length: 5 }, (_, i) => ({ motor: i + 1, active: false, generation: 1 }))
  const joints = ['gripper', 'wrist', 'elbow', 'shoulder', 'base']
  const driver: AppliedOutput[] = []
  const bootTime = Date.now() - 5000
  function output(motor: number, pwm: number, reason: AppliedOutput['reason'] = 'driver_write') {
    if (!recordings) return
    driver.push({
      sequence: driver.length + 1,
      atMs: Date.now() - bootTime,
      actionOrdinal: 0,
      motor,
      pwm,
      reason,
    })
  }
  for (let motor = 1; motor <= 5; motor++) output(motor, 0)
  let session = '',
    seq = 0
  const port = await listen(
    t,
    createServer(async (req, res) => {
      const send = (value: unknown) => res.end(JSON.stringify(value))
      if (req.method === 'GET') {
        const url = req.url
        assert.ok(url)
        data.reads.push(url)
        res.once('close', () => {
          if (!res.writableEnded) data.cancelled.push(url)
        })
        if (data.readDelay?.[url]) await delay(data.readDelay[url])
        if (req.url === '/actions' && data.actionGate) await data.actionGate
        if (data.slowRead === req.url || data.stall === req.url) {
          data.slowRead = null
          if (data.slowBody) res.flushHeaders()
          await delay(data.slowMs ?? 820)
        }
        if (url.startsWith('/action_outputs?')) {
          if (data.outputGate) await data.outputGate
          const after = Number(new URL(url, 'http://localhost').searchParams.get('after'))
          const last = driver.length
          const dropped = data.outputDrop ?? 0
          const entries = driver.slice(dropped).filter((edge) => edge.sequence > after)
          return send({
            bootId: data.bootId,
            clockDomain: 'controller_boot_millis',
            evidence: 'driver_write',
            oldestSequence: last ? dropped + 1 : 0,
            latestSequence: last,
            dropped,
            gap: after > last || (after !== 0 && after < dropped),
            hasMore: entries.length > 8,
            entries: entries.slice(0, 8),
          })
        }
        if (req.url === '/actions')
          return send({
            schemaVersion: 'motionbrain.bounded_action.v1',
            profile: 'dual_view_sequence_v2',
            enabled: true,
            fullScalePwm: 255,
            bootId,
            active: false,
            sequenceLocked: false,
            stopOverrun: false,
          })
        if (req.url === '/manual_leases') {
          if (data.waitLease) await data.waitLease
          return send({
            schemaVersion: 'motionbrain.manual_control_leases.v1',
            bootId: data.bootId,
            ttlMs: 750,
            opsManual: data.legacy ? undefined : 1,
            opsAtMs: recordings ? Date.now() - bootTime : 100,
            opsArmed: !!session,
            opsRevoked: !session || !!data.revoked,
            motors,
          })
        }
        assert.equal(req.url, '/status')
        if (data.statusGate) await data.statusGate
        return send({
          schemaVersion: 'phase3.v1',
          messageType: 'status',
          state: session ? 'ARMED' : 'IDLE',
          light: data.light,
          motorEnabled: motors.some((m) => m.active),
          driverDiagnostics: { firstFault: null },
          sensor: { blocked: false, faultLatched: false, simulated: false },
          teleop: { deadman: false, controlActive: false },
          shoulderAngle: { sensorReady: true, sensorFresh: true, angleDeg: 210 },
          motors: Object.fromEntries(
            motors.map((m) => [
              'M' + m.motor,
              {
                speed: m.active ? 55 : 0,
                enabled: m.active,
                pwmDutyRaw: m.active || data.stopMismatch ? 55 : 0,
                pwmRouted: true,
                directionBits: m.active ? 1 : 0,
              },
            ]),
          ),
        })
      }
      assert.equal(req.method, 'POST')
      assert.equal(req.headers['x-motionbrain-token'], credential)
      assert.equal(req.headers['x-motionbrain'], '1')
      let body = ''
      for await (const chunk of req) body += chunk
      const p = Object.fromEntries(new URLSearchParams(body))
      data.calls.push(p)
      const result = {
        messageType: 'command_result',
        schemaVersion: 'phase3.v1',
        commandId: data.calls.length,
        success: true,
      }
      if (req.url === '/command') {
        if (p.cmd === 'arm') {
          assert.equal(p.expectedBootId, bootId)
          assert.equal(Number(p.expectedGeneration), motors[0].generation)
          if (!recordings) assert.equal(p.opsAtMs, '100')
          assert.match(p.opsSession, /^[a-f0-9]{32}$/)
          if (data.competingArm) {
            session = 'other'
            return res.writeHead(409).end()
          }
          session = p.opsSession
        } else {
          assert.ok(['stop', 'disarm'].includes(p.cmd))
          if (p.cmd === 'disarm') {
            assert.equal(p.expectedBootId, bootId)
            if (data.delayDisarm) await delay(data.delayDisarm)
            if (p.opsSession !== session) return res.writeHead(409).end()
            if (data.lostDisarm) return res.destroy()
          }
          session = ''
        }
        for (const m of motors) {
          if (m.active) output(m.motor, 0, 'forced_off')
          m.active = false
          m.generation++
        }
        return send({ ...result, state: session ? 'ARMED' : 'IDLE' })
      }
      if (req.url === '/light') {
        assert.deepEqual(Object.keys(p), ['action'])
        assert.ok(['on', 'off'].includes(p.action))
        if (data.lightGate) await data.lightGate
        const light = p.action === 'on'
        if (!data.lightMismatch) data.light = light
        return send({ ...result, light, state: session ? 'ARMED' : 'IDLE' })
      }
      assert.equal(req.url, '/joint')
      const m = motors[joints.indexOf(p.joint)]
      if (p.action === 'stop') {
        if (m.active) output(m.motor, 0)
        assert.equal(p.expectedBootId, bootId)
        assert.equal(p.opsSession, session)
        m.active = false
        m.generation++
        if (data.slowReleaseCheck) data.slowRead = '/status'
        if (data.lateRenewal) {
          assert.ok(data.rejectRenewal)
          data.rejectRenewal(result.commandId)
        }
        if (data.slowReleasePost) await delay(420)
        if (data.releaseGate) await data.releaseGate
        return send(result)
      }
      assert.equal(p.opsSession, session)
      if (!recordings) assert.equal(p.opsAtMs, '100')
      assert.ok(session && Number(p.percent) > 0 && Number(p.percent) <= 100)
      if (p.lease === 'start') {
        assert.equal(p.expectedBootId, bootId)
        assert.equal(Number(p.expectedGeneration), m.generation)
        assert.ok(!motors.some((other) => other.active))
        m.active = true
        output(m.motor, 55)
        m.generation++
        seq = 0
      } else {
        assert.equal(p.lease, 'renew')
        if (data.lateRenewal) {
          const id = await new Promise<number>((resolve) => {
            data.rejectRenewal = resolve
          })
          res.writeHead(409)
          return send({
            schemaVersion: 'phase3.v1',
            messageType: 'error',
            success: false,
            error: 'manual_lease_inactive_or_expired',
            state: 'ARMED',
            sensorBlocked: false,
            faultLatched: false,
            lastCommand: {
              id,
              seen: true,
              type: 'joint stop',
              source: 'web',
              success: true,
              message: p.joint + ' stop',
            },
            ...data.lateRenewal(id),
          })
        }
        assert.ok(m.active)
        assert.equal(Number(p.leaseSeq), ++seq)
      }
      const generation = m.generation
      const id = bootId + '-' + m.motor + '-' + generation.toString(16).padStart(8, '0')
      if (seq) assert.equal(p.leaseId, id)
      if (p.lease === data.drop) return res.destroy()
      if (data.delayMove) await delay(data.delayMove)
      send({
        ...result,
        manualLeaseMs: 750,
        leaseBootId: bootId,
        leaseId: data.badLease ? 'wrong' : id,
        leaseGeneration: generation,
      })
    }),
  )
  const device = controller({ host: '127.0.0.1:' + port, token: credential, bootId })
  const jpeg =
    '/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/2wBDAQkJCQwLDBgNDRgyIRwhMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjL/wAARCAAGAAgDASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAb/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFQEBAQAAAAAAAAAAAAAAAAAABQb/xAAUEQEAAAAAAAAAAAAAAAAAAAAA/9oADAMBAAIRAxEAPwCeALJ9/9k='
  const preview: Preview = (receive, fail) => {
    const sequences: Partial<Record<Camera, number>> = {}
    data.failCamera = fail
    function produce() {
      for (const view of ['external', 'gripper'] as const) {
        if (data.freeze === view) continue
        const sequence = (sequences[view] ?? -1) + 1
        sequences[view] = sequence
        receive({
          view,
          sequence,
          sourceMs: Date.now() - 30,
          ingressMs: 20,
          size: view === 'external' ? data.externalSize : undefined,
          jpeg: data.frames?.[view] ?? jpeg,
        })
      }
    }
    produce()
    const timer = setInterval(produce, 180)
    return () => clearInterval(timer)
  }
  const archive = recordings ? recordingArchive(recordings) : undefined
  const channel = manualChannel(
    'http://127.0.0.1:' + apiPort + '/v1',
    device,
    preview,
    path,
    detect,
    archive ? { archive, read: outputReader('127.0.0.1:' + port, bootId) } : undefined,
  )

  const relay = gateway(channel, browser ? undefined : null)
  const relayPort = await listen(t, relay.server)
  t.after(() => relay.close())
  const address = '127.0.0.1:' + relayPort
  const host = 'motionbrain.localhost:' + relayPort
  data.origin = 'http://' + host
  data.url = 'ws://' + host + '/manual'
  // Node uses the system resolver, which may not resolve subdomains of localhost.
  data.connect = (path, origin = data.origin, authority = host) =>
    new WebSocket('ws://' + address + path, { origin, headers: { host: authority } })
  data.request = async (path, { method = 'GET', headers, payload } = {}) => {
    const content =
      payload === undefined
        ? {}
        : { 'Content-Length': Buffer.byteLength(payload), 'Content-Type': 'application/json' }
    const req = request('http://' + address + path, { method, headers: { host, ...content, ...headers } })
    const response = once(req, 'response')
    req.end(payload)
    const [res] = await response
    return Object.assign(res, { body: await buffer(res) })
  }
  return data
}

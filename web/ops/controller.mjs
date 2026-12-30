// Only the local gateway sees the device credential, boot identity and lease IDs.
import { readFileSync } from 'node:fs'
import { isIPv4 } from 'node:net'
import { join } from 'node:path'
import { z } from 'zod'

const uint = z.int().min(0).max(0xffffffff)
const boot = z.string().regex(/^[0-9a-f]{32}$/)
const config = z.strictObject({
  host: z.string().refine(ip => isIPv4(ip) && /^(10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.)/.test(ip)),
  token: z.string().regex(/^[!-~]{1,64}$/),
  bootId: boot,
})

export function manualSettings(directory) {
  try {
    return config.parse(JSON.parse(readFileSync(join(directory, 'manual.json'), 'utf8')))
  } catch {
    throw Error('OPS_SECRETS/manual.json 설정을 확인하세요.')
  }
}

const capability = z.object({
  schemaVersion: z.literal('motionbrain.bounded_action.v1'), profile: z.literal('dual_view_sequence_v2'),
  enabled: z.literal(true), fullScalePwm: z.literal(255), bootId: boot,
  active: z.literal(false), sequenceLocked: z.literal(false), stopOverrun: z.literal(false),
})
const snapshot = z.object({
  schemaVersion: z.literal('motionbrain.manual_control_leases.v1'), bootId: boot, ttlMs: z.literal(750),
  opsManual: z.literal(1), opsAtMs: uint, opsArmed: z.boolean(), opsRevoked: z.boolean(),
  motors: z.array(z.object({ motor: z.int(), generation: uint.positive(), active: z.boolean() })).length(5),
})
const motor = z.object({
  speed: z.int().min(-255).max(255), enabled: z.boolean(),
  pwmDutyRaw: uint, pwmRouted: z.literal(true), directionBits: uint,
})
const status = z.object({
  schemaVersion: z.literal('phase3.v1'), messageType: z.literal('status'),
  state: z.enum(['IDLE', 'ARMED']), motorEnabled: z.boolean(),
  driverDiagnostics: z.object({ firstFault: z.null() }),
  sensor: z.object({ blocked: z.literal(false), faultLatched: z.literal(false), simulated: z.literal(false) }),
  teleop: z.object({ deadman: z.literal(false), controlActive: z.literal(false) }),
  shoulderAngle: z.object({ sensorReady: z.boolean(), sensorFresh: z.boolean(), angleDeg: z.number() }),
  motors: z.object({ M1: motor, M2: motor, M3: motor, M4: motor, M5: motor }),
})
const receipt = z.object({
  schemaVersion: z.literal('phase3.v1'), messageType: z.literal('command_result'),
  commandId: uint, success: z.literal(true),
})
const accepted = receipt.extend({
  manualLeaseMs: z.literal(750), leaseBootId: boot, leaseGeneration: uint, leaseId: z.string(),
})

function check(ok) {
  if (!ok) throw Error('제어기 응답 불일치')
}

export function controller({ host, token, bootId }) {
  async function request(path, body) {
    const options = {
      redirect: 'error', signal: AbortSignal.timeout(300),
      headers: { Connection: 'close' },
    }
    if (body) {
      options.method = 'POST'
      options.body = new URLSearchParams(body)
      options.headers['X-MotionBrain'] = '1'
      options.headers['X-MotionBrain-Token'] = token
    }
    const response = await fetch('http://' + host + path, options)
    if (response.status !== 200) {
      await response.body?.cancel()
      throw Error('제어기 요청 거부')
    }
    return response.json()
  }

  async function leases() {
    const current = snapshot.parse(await request('/manual_leases'))
    check(current.bootId === bootId && current.motors.every((m, i) => m.motor === i + 1))
    return current
  }

  async function read(armed, moving = 0) {
    const data = status.parse(await request('/status'))
    check(data.state === (armed ? 'ARMED' : 'IDLE'))
    const motors = Object.values(data.motors)
    const off = m => !m.enabled && !m.speed && !m.directionBits && !m.pwmDutyRaw
    check(motors.every((m, i) => moving === i + 1 || off(m)))
    if (!moving) check(!data.motorEnabled)
    const angle = data.shoulderAngle
    return {
      state: data.state, off: !data.motorEnabled && motors.every(off),
      pwm: motors.map(m => m.speed),
      angle: angle.sensorReady && angle.sensorFresh ? angle.angleDeg : null,
    }
  }

  async function idle(armed) {
    const state = await read(armed)
    const current = await leases()
    check(current.opsArmed === armed && (!armed || !current.opsRevoked) && current.motors.every(m => !m.active))
    return { state, current }
  }

  return {
    async ready() {
      const data = capability.parse(await request('/actions'))
      check(data.bootId === bootId)
      return (await idle(false)).state
    },
    async connect() {
      // After a lost DISARM an authenticated operator can still issue STOP.
      if ((await leases()).opsArmed) return null
      return this.ready()
    },
    async arm(begin) {
      const { current } = await idle(false)
      const opsSession = begin()
      check(opsSession)
      const response = await request('/command', {
        cmd: 'arm', opsSession, opsAtMs: current.opsAtMs,
        expectedBootId: bootId, expectedGeneration: current.motors[0].generation,
      })
      receipt.extend({ state: z.literal('ARMED') }).parse(response)
      return (await idle(true)).state
    },
    async move(opsSession, gesture, valid) {
      const { axis, joint, action, lease } = gesture
      const current = await leases()
      const row = current.motors[axis - 1]
      check(current.opsArmed && !current.opsRevoked && current.motors.every(m => m.active === (!!lease && m.motor === axis)))
      const generation = lease ? lease.generation : row.generation + 1
      if (lease) check(row.generation === generation)
      const leaseId = bootId + '-' + axis + '-' + generation.toString(16).padStart(8, '0')
      const fields = lease ? { lease: 'renew', leaseId, leaseSeq: lease.seq + 1 }
        : { lease: 'start', expectedBootId: bootId, expectedGeneration: row.generation }
      check(valid())
      gesture.receipt = request('/joint', {
        joint, action, percent: gesture.percent, opsSession, opsAtMs: current.opsAtMs, ...fields,
      }).then(raw => {
        const result = accepted.parse(raw)
        check(result.leaseBootId === bootId && result.leaseId === leaseId && result.leaseGeneration === generation)
      })
      await gesture.receipt
      gesture.lease = { generation, seq: lease ? lease.seq + 1 : 0 }
      return read(true, axis)
    },
    async release(joint, opsSession) {
      receipt.parse(await request('/joint', { joint, action: 'stop', expectedBootId: bootId, opsSession }))
      return (await idle(true)).state
    },
    async end(cmd, opsSession) {
      const response = await request('/command', cmd === 'stop' ? { cmd } : { cmd, expectedBootId: bootId, opsSession })
      receipt.extend({ state: z.literal('IDLE') }).parse(response)
      return (await idle(false)).state
    },
    async checkArmed() {
      return (await idle(true)).state
    },
  }
}

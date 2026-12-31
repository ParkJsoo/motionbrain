// Only the local gateway sees the device credential, boot identity and lease IDs.
import { randomUUID } from 'node:crypto'
import { readFileSync } from 'node:fs'
import { request as httpRequest } from 'node:http'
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
  state: z.enum(['IDLE', 'ARMED']), motorEnabled: z.boolean(), light: z.boolean().optional(),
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

const stoppedRenewal = z.object({
  schemaVersion: z.literal('phase3.v1'), messageType: z.literal('error'), success: z.literal(false),
  error: z.literal('manual_lease_inactive_or_expired'), state: z.literal('ARMED'),
  sensorBlocked: z.literal(false), faultLatched: z.literal(false),
  lastCommand: z.object({ seen:z.literal(true), type:z.literal('joint stop'), source:z.literal('web'),
    success:z.literal(true), id:uint.positive(), message:z.string() }),
})

export class ControllerError extends Error {}
class RenewalAfterStop extends ControllerError {
  constructor(id) {
    super('제어기 HTTP 409 · 해제 #' + id + ' 이후 유지 거절')
    this.stopId = id
  }
}
export class ReadTimeout extends ControllerError {}
export class NotSent extends ControllerError {}

// Passive reads share one cycle deadline. A missing policy always selects
// the control limit. Every POST uses that limit.
const controlMs = 300
// The two original release reads had a combined 600 ms limit. Verify lease
// revocation first, then bracket the output sample within that same limit.
const released = { name:'해제 후 출력 대조', requestMs:400, cycleMs:600 }
const overview = { name: '운영 현황', requestMs: 650, cycleMs: 1000 }
const standby = { name: '조작 대기', requestMs: 500, cycleMs: 750 }
function budget(policy) {
  return { ...policy, until: performance.now() + policy.cycleMs }
}

// One request, one socket. The ESP32 closes each response. Never replay a POST.
function exchange(host, path, fields, token, limits, cancel) {
  const body = fields && new URLSearchParams(fields).toString()
  const method = body ? 'POST' : 'GET'
  const headers = { Connection:'close' }
  if (body) Object.assign(headers, {
    'Content-Type':'application/x-www-form-urlencoded',
    'Content-Length':Buffer.byteLength(body), 'X-MotionBrain':'1', 'X-MotionBrain-Token':token,
  })
  const start = performance.now()
  const remaining = limits ? Math.floor(limits.until - start) : controlMs
  const deadlineMs = Math.min(limits?.requestMs ?? controlMs, remaining)
  const purpose = limits ? limits.name + (remaining < limits.requestMs ? ' 전체 ' + limits.cycleMs + 'ms' : '') : '조작·출력 확인'
  if (deadlineMs <= 0) throw new ReadTimeout('제어기 응답 시간 초과 · ' + purpose + ' · ' + path + ' 미요청')
  let connected, head, bytes=0
  function timeout() {
    const phase = connected == null ? 'TCP 연결 대기' : head == null ?
      '헤더 대기 · 연결 ' + connected + 'ms' : '본문 수신 · 헤더 ' + head + 'ms · ' + bytes + 'B'
    const Failure = body ? ControllerError : ReadTimeout
    return new Failure('제어기 응답 시간 초과 · ' + method + ' ' + path + ' · ' + deadlineMs + 'ms · ' + phase + ' · ' + purpose)
  }
  return new Promise((resolve,reject)=>{
    const deadline = AbortSignal.timeout(deadlineMs)
    const signal = cancel ? AbortSignal.any([deadline, cancel]) : deadline
    const fail = error => reject(deadline.aborted ? timeout() : error)
    const req = httpRequest('http://'+host+path, { method, headers, signal, agent:false }, res=>{
      head = Math.round(performance.now()-start)
      res.once('error', fail)
      const renewalConflict = res.statusCode===409 && path==='/joint' && fields?.lease==='renew'
      if (res.statusCode!==200 && !renewalConflict) {
        reject(new ControllerError('제어기 HTTP ' + res.statusCode))
        res.destroy()
        return
      }
      const parts=[]
      res.on('data',chunk=>{
        bytes+=chunk.length
        if (bytes>65536) return res.destroy(new ControllerError('제어기 응답 크기 초과'))
        parts.push(chunk)
      })
      res.once('end',()=>{
        if (!res.complete) return reject(new ControllerError('제어기 응답 잘림'))
        if (signal.aborted || performance.now()-start>=deadlineMs) return reject(timeout())
        try {
          const data = JSON.parse(Buffer.concat(parts).toString('utf8'))
          if (!renewalConflict) return resolve(data)
          const conflict = stoppedRenewal.safeParse(data)
          if (conflict.success && conflict.data.lastCommand.message === fields.joint + ' stop') {
            return reject(new RenewalAfterStop(conflict.data.lastCommand.id))
          }
          reject(new ControllerError('제어기 HTTP 409'))
        } catch (error) {
          reject(renewalConflict ? new ControllerError('제어기 HTTP 409') : error)
        }
      })
    })
    req.once('error',fail)
    req.once('socket',socket=>socket.once('connect',()=>{ connected=Math.round(performance.now()-start) }))
    req.end(body)
  })
}

function check(ok, message = '제어기 응답 불일치') {
  if (!ok) throw new ControllerError(message)
}

export function failureReason(error) {
  if (error instanceof ControllerError) return error.message
  if (error instanceof z.ZodError) {
    const path = error.issues[0]?.path.join('.')
    return '제어기 응답 검증 실패' + (path ? ' · ' + path : '')
  }
  return '제어기 통신 또는 응답 해석 실패'
}

export function controller(settings, shared = { history: [], serial: 0 }, observe) {
  const { host, token, bootId } = settings
  const { history } = shared
  const recorded = new WeakSet()
  function record(kind, action, detail, metadata) {
    const entry = { id: ++shared.serial, at: Date.now(), kind, action, detail }
    history.unshift(entry)
    observe?.({ ...entry, ...metadata })
    history.length = Math.min(history.length, 100)
  }
  // Persist intent before granting new output. A stop never waits for storage.
  async function prepare(action) {
    const request = randomUUID()
    try {
      await observe({ kind: 'intent', action, detail: '전송 준비 · 실행 여부 미확인', request })
    } catch {
      throw new ControllerError('기록 저장 실패 · 미전송')
    }
    return request
  }
  function permit(valid, action, request) {
    if (!valid) {
      const error = new NotSent('전송 조건 만료 · 미전송')
      record('fault', action, error.message, { request })
      recorded.add(error)
      throw error
    }
  }
  async function command(action, path, body, schema, verify, requestId = randomUUID()) {
    const start = performance.now()
    const resultInfo = () => ({ request: requestId, duration: Math.round(performance.now() - start) })
    record('sent', action, '전송 요청', { request: requestId })
    try {
      const result = schema.parse(await exchange(host, path, body, token))
      verify?.(result)
      record('accepted', action, '응답 #' + result.commandId, resultInfo())
      return result.commandId
    } catch (error) {
      if (error instanceof RenewalAfterStop) {
        record('session', action, error.message, resultInfo())
        throw error
      }
      record('fault', action, failureReason(error), resultInfo())
      recorded.add(error)
      throw error
    }
  }
  // Each owner has its own read channel. STOP and release never wait for a
  // superseded GET, and cancellation cannot touch a command or its receipt.
  let reads = new AbortController()
  const request = (path, limits) => exchange(host, path, null, null, limits, reads.signal)

  async function leases(limits) {
    const current = snapshot.parse(await request('/manual_leases', limits))
    check(current.bootId === bootId, '제어기 부팅 ID 변경')
    check(current.motors.every((m, i) => m.motor === i + 1), '축 순서 불일치')
    return current
  }

  async function read(armed, moving = 0, limits) {
    const data = status.parse(await request('/status', limits))
    check(data.state === (armed ? 'ARMED' : 'IDLE'), '제어기 상태 불일치 · ' + data.state)
    const motors = Object.values(data.motors)
    const off = m => !m.enabled && !m.speed && !m.directionBits && !m.pwmDutyRaw
    check(motors.every((m, i) => moving === i + 1 || off(m)), '정지 대상 축의 출력 OFF 미확인')
    if (!moving) check(!data.motorEnabled, '모터 활성 상태 유지')
    const angle = data.shoulderAngle
    return {
      state: data.state, light: data.light ?? null, off: !data.motorEnabled && motors.every(off),
      pwm: motors.map(m => m.speed),
      angle: angle.sensorReady && angle.sensorFresh ? angle.angleDeg : null,
    }
  }

  async function inactive(armed, limits) {
    const current = await leases(limits)
    check(current.opsArmed === armed && (!armed || !current.opsRevoked) && current.motors.every(m => !m.active))
    return current
  }

  async function idle(armed, valid, limits) {
    if (valid) check(valid(), '이전 상태 조회 종료')
    const state = await read(armed, 0, limits)
    // A newer stop or owner supersedes this observation. Do not start its next GET.
    if (valid) check(valid(), '이전 상태 조회 종료')
    return { state, current: await inactive(armed, limits) }
  }

  async function ready(valid, limits) {
    const data = capability.parse(await request('/actions', limits))
    check(data.bootId === bootId, '제어기 부팅 ID 변경')
    return (await idle(false, valid, limits)).state
  }

  return {
    history, record,
    cancelReads() {
      reads.abort()
      reads = new AbortController()
    },
    fault(action, error, code) {
      if (recorded.has(error)) return
      if (error instanceof Error) recorded.add(error)
      record('fault', action, failureReason(error), { code })
    },
    scoped: observer => controller(settings, shared, observer),
    monitor: valid => ready(valid, budget(overview)),
    standby: valid => ready(valid, budget(standby)),
    ready: valid => ready(valid),
    async connect(valid) {
      // After a lost DISARM an authenticated operator can still issue STOP.
      const limits = budget(overview)
      if ((await leases(limits)).opsArmed) return null
      check(valid(), '종료된 연결의 상태 조회 중단')
      return ready(valid, limits)
    },
    async light(on, armed, valid, canSend) {
      const label = on ? '라이트 켜기' : '라이트 끄기'
      const requestId = await prepare(label)
      permit(canSend(), label, requestId)
      await command(label, '/light', { action:on ? 'on' : 'off' },
        receipt.extend({ state:z.literal(armed ? 'ARMED' : 'IDLE'), light:z.literal(on) }), null, requestId)
      const { state } = await idle(armed, valid)
      check(state.light === on, '라이트 상태 불일치')
      record('verified', label, on ? '켜짐 확인' : '꺼짐 확인', { request:requestId })
      return state
    },
    async arm(begin, valid) {
      const { current } = await idle(false, valid)
      const requestId = await prepare('ARM')
      const opsSession = begin()
      permit(opsSession, 'ARM', requestId)
      await command('ARM', '/command', {
        cmd: 'arm', opsSession, opsAtMs: current.opsAtMs,
        expectedBootId: bootId, expectedGeneration: current.motors[0].generation,
      }, receipt.extend({ state: z.literal('ARMED') }), null, requestId)
      return (await idle(true, valid)).state
    },
    async move(opsSession, gesture, valid, currentTask) {
      const { axis, joint, action, lease } = gesture
      const current = await leases()
      const row = current.motors[axis - 1]
      check(current.opsArmed && !current.opsRevoked, '수동 조작권 해제')
      check(current.motors.every(m => m.active === (!!lease && m.motor === axis)), '활성 축 불일치')
      const generation = lease ? lease.generation : row.generation + 1
      if (lease) check(row.generation === generation)
      const leaseId = bootId + '-' + axis + '-' + generation.toString(16).padStart(8, '0')
      const fields = lease ? { lease: 'renew', leaseId, leaseSeq: lease.seq + 1 }
        : { lease: 'start', expectedBootId: bootId, expectedGeneration: row.generation }
      check(valid(), '출력 전송 조건 만료')
      const label = gesture.label + ' ' + gesture.percent + '%' + (lease ? ' 유지' : '')
      const requestId = await prepare(label)
      permit(valid(), label, requestId)
      gesture.receipt = command(label, '/joint', {
        joint, action, percent: gesture.percent, opsSession, opsAtMs: current.opsAtMs, ...fields,
      }, accepted, result => {
        check(result.leaseBootId === bootId && result.leaseId === leaseId && result.leaseGeneration === generation, '조작권 응답 불일치')
      }, requestId)
      await gesture.receipt
      check(currentTask(), '해제된 조작의 상태 조회 종료')
      gesture.lease = { generation, seq: lease ? lease.seq + 1 : 0 }
      return read(true, axis)
    },
    async release(joint, opsSession, label, valid, movement, requestId) {
      // Never wait for a pending renewal before sending the release.
      const stopId = await command(label + ' 해제', '/joint', { joint, action: 'stop', expectedBootId: bootId, opsSession }, receipt, null, requestId)
      check(valid(), '이전 해제 조회 종료')
      const limits = budget(released)
      const strict = { ...limits, requestMs:controlMs }
      const before = await inactive(true, strict)
      check(valid(), '이전 해제 조회 종료')
      const state = await read(true, 0, limits)
      check(valid(), '이전 해제 조회 종료')
      const after = await inactive(true, strict)
      check(before.motors.every((m,i)=>m.generation===after.motors[i].generation), '해제 확인 중 축 세대 변경')
      try { await movement } catch (error) {
        if (!(error instanceof RenewalAfterStop) || error.stopId !== stopId) throw error
      }
      return state
    },
    async end(cmd, opsSession, valid, requestId) {
      const body = cmd === 'stop' ? { cmd } : { cmd, expectedBootId: bootId, opsSession }
      await command(cmd.toUpperCase(), '/command', body, receipt.extend({ state: z.literal('IDLE') }), null, requestId)
      return (await idle(false, valid)).state
    },
    async checkArmed(valid) {
      return (await idle(true, valid)).state
    },
  }
}

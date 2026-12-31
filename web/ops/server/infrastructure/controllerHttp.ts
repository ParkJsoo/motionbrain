import { request as httpRequest } from 'node:http'
import { z } from 'zod'
import { ControllerError, RenewalAfterStop, ReadTimeout } from '../domain/controllerError.ts'

export type Fields = Record<string, string | number | boolean | null | undefined>
export type Limits = { name: string; requestMs: number; cycleMs: number; until: number }

const uint = z.int().min(0).max(0xffffffff)
const stoppedRenewal = z.object({
  schemaVersion: z.literal('phase3.v1'),
  messageType: z.literal('error'),
  success: z.literal(false),
  error: z.literal('manual_lease_inactive_or_expired'),
  state: z.literal('ARMED'),
  sensorBlocked: z.literal(false),
  faultLatched: z.literal(false),
  lastCommand: z.object({
    seen: z.literal(true),
    type: z.literal('joint stop'),
    source: z.literal('web'),
    success: z.literal(true),
    id: uint.positive(),
    message: z.string(),
  }),
})

export const controlMs = 300

// One request, one socket. The ESP32 closes each response. Never replay a POST.
export function exchange(
  host: string,
  path: string,
  fields: Fields | null,
  token: string | null,
  limits?: Limits,
  cancel?: AbortSignal,
): Promise<unknown> {
  const body =
    fields &&
    new URLSearchParams(Object.entries(fields).map(([key, value]) => [key, String(value)])).toString()
  const method = body ? 'POST' : 'GET'
  const headers = { Connection: 'close' }
  if (body)
    Object.assign(headers, {
      'Content-Type': 'application/x-www-form-urlencoded',
      'Content-Length': Buffer.byteLength(body),
      'X-MotionBrain': '1',
      'X-MotionBrain-Token': token,
    })
  const start = performance.now()
  const remaining = limits ? Math.floor(limits.until - start) : controlMs
  const deadlineMs = Math.min(limits?.requestMs ?? controlMs, remaining)
  const purpose = limits
    ? limits.name + (remaining < limits.requestMs ? ' 전체 ' + limits.cycleMs + 'ms' : '')
    : '조작·출력 확인'
  if (deadlineMs <= 0) throw new ReadTimeout('제어기 응답 시간 초과 · ' + purpose + ' · ' + path + ' 미요청')
  let connected: number | undefined,
    head: number | undefined,
    bytes = 0
  function timeout() {
    const phase =
      connected == null
        ? 'TCP 연결 대기'
        : head == null
          ? '헤더 대기 · 연결 ' + connected + 'ms'
          : '본문 수신 · 헤더 ' + head + 'ms · ' + bytes + 'B'
    const Failure = body ? ControllerError : ReadTimeout
    return new Failure(
      '제어기 응답 시간 초과 · ' +
        method +
        ' ' +
        path +
        ' · ' +
        deadlineMs +
        'ms · ' +
        phase +
        ' · ' +
        purpose,
    )
  }
  return new Promise((resolve, reject) => {
    const deadline = AbortSignal.timeout(deadlineMs)
    const signal = cancel ? AbortSignal.any([deadline, cancel]) : deadline
    const fail = (error: unknown) => reject(deadline.aborted ? timeout() : error)
    const req = httpRequest('http://' + host + path, { method, headers, signal, agent: false }, (res) => {
      head = Math.round(performance.now() - start)
      res.once('error', fail)
      const renewalConflict = res.statusCode === 409 && path === '/joint' && fields?.lease === 'renew'
      if (res.statusCode !== 200 && !renewalConflict) {
        reject(new ControllerError('제어기 HTTP ' + res.statusCode))
        res.destroy()
        return
      }
      const parts: Buffer[] = []
      res.on('data', (chunk) => {
        bytes += chunk.length
        if (bytes > 65536) return res.destroy(new ControllerError('제어기 응답 크기 초과'))
        parts.push(chunk)
      })
      res.once('end', () => {
        if (!res.complete) return reject(new ControllerError('제어기 응답 잘림'))
        if (signal.aborted || performance.now() - start >= deadlineMs) return reject(timeout())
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
    req.once('error', fail)
    req.once('socket', (socket) =>
      socket.once('connect', () => {
        connected = Math.round(performance.now() - start)
      }),
    )
    req.end(body)
  })
}

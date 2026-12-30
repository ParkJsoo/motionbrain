import { randomUUID } from 'node:crypto'
import { spawn } from 'node:child_process'
import { createInterface } from 'node:readline'
import { resolve } from 'node:path'
import { z } from 'zod'
import { cameraNames, cameraLimitMs } from './src/manualProtocol.ts'

const failures = {
  timeout: '응답 시간 초과',
  camera_boot_binding_changed: '부팅 ID 변경',
  camera_frame_reused_or_regressed: '이전 프레임 반복 또는 역행',
  preview_identity_changed: '장치 또는 촬영 설정 변경',
  preview_frame_stale: '원본 영상 지연',
  preview_sequence_changed: '프레임 순번 불일치',
  gripper_uart_identity_mismatch: 'USB 장치 또는 부팅 ID 불일치',
  gripper_uart_frame_integrity: 'USB 프레임 무결성 오류',
}

const frame = z.strictObject({
  sequence: z.int().nonnegative(), sourceMs: z.int().positive(),
  ingressMs: z.int().nonnegative(), view: z.enum(['external', 'gripper']),
  jpeg: z.string().max(800000).base64(),
})

export function startPreview(onFrame, onFailure) {
  const config = process.env.OPS_CAMERAS
  if (!config) {
    onFailure('영상 설정 누락 · OPS_CAMERAS 경로를 확인하세요.')
    return
  }
  const child = spawn(process.env.OPS_PYTHON || 'python3', ['-B', 'web/ops/manual_preview.py', resolve(config)], {
    cwd: resolve(import.meta.dirname, '../..'), stdio: ['ignore', 'pipe', 'ignore'],
    env: { PATH: process.env.PATH, HOME: process.env.HOME, LANG: process.env.LANG },
  })
  child.on('error', () => onFailure('영상 프로세스 실행 실패 · Python 환경을 확인하세요.'))
  child.on('close', () => onFailure('영상 프로세스 종료 · 설정과 카메라 점유를 확인하세요.'))
  const lines = createInterface({ input: child.stdout })
  lines.on('line', line => {
    try {
      const data = JSON.parse(line)
      if (data.failure) {
        const cause = failures[data.failure] ?? '연결 또는 프레임 검증 실패'
        return onFailure(cameraNames[data.view] + ' · ' + cause)
      }
      onFrame(frame.parse(data))
    } catch {
      onFailure('카메라 데이터 형식 오류')
    }
  })
  return () => {
    child.kill('SIGTERM')
    const timer = setTimeout(() => child.kill('SIGKILL'), 5000)
    child.once('close', () => clearTimeout(timer))
    timer.unref()
  }
}

// The browser must acknowledge two decoded frames. Keep only timestamps
// for older sequences, never an image backlog on the control socket.
export function cameraSession(start, fault) {
  const feeds = new Map()
  let stop, failed = '', startupDeadline = 0, closed = false
  function fail(reason) {
    if (closed || failed) return
    failed = reason
    feeds.clear()
    stop?.()
    fault(reason)
  }

  function receive({ view, sequence, sourceMs, ingressMs, jpeg }) {
    if (closed || failed) return
    const previous = feeds.get(view)
    const age = Date.now() - sourceMs
    if (sequence !== (previous?.sequence ?? -1) + 1 || sourceMs <= (previous?.sourceMs ?? 0) ||
        age < 0 || age >= cameraLimitMs) return fail(cameraNames[view] + ' · 영상 지연 또는 시각 역행')
    const times = previous?.times ?? new Map()
    const frameKey = randomUUID()
    times.set(frameKey, { sourceMs, deadline: performance.now() + cameraLimitMs - age })
    if (times.size > 12) times.delete(times.keys().next().value)
    feeds.set(view, { frameKey, sequence, sourceMs, ingressMs, times, bytes: Buffer.from(jpeg, 'base64') })
  }

  return {
    begin() {
      if (startupDeadline || closed) return
      startupDeadline = performance.now() + 10000
      stop = start(receive, fail)
    },
    checkSource() {
      if (!startupDeadline || failed || closed) return
      for (const view of ['external', 'gripper']) {
        const latest = feeds.get(view)
        if (!latest && performance.now() >= startupDeadline) return fail(cameraNames[view] + ' · 첫 영상 시간 초과')
        if (latest && performance.now() >= latest.times.get(latest.frameKey).deadline) {
          return fail(cameraNames[view] + ' · 영상 갱신 중단')
        }
      }
    },
    get status() { return failed ? 'failed' : startupDeadline ? 'started' : 'off' },
    metrics() {
      function last(view) {
        const item = feeds.get(view)
        return item ? { at: item.sourceMs, sequence: item.sequence, ingress: item.ingressMs } : null
      }
      return { external: last('external'), gripper: last('gripper') }
    },
    get failure() { return failed },
    missing(displayed) {
      for (const view of ['external', 'gripper']) {
        const sample = feeds.get(view)?.times.get(displayed?.[view])
        const age = sample && Date.now() - sample.sourceMs
        if (!sample || performance.now() >= sample.deadline || age < 0 || age >= cameraLimitMs) {
          return cameraNames[view] + ' · 최신 영상 표시 미확인'
        }
      }
      return ''
    },
    serve(view, lastSequence, res, ownerFrame) {
      const item = feeds.get(view)
      if (!item || performance.now() >= item.times.get(item.frameKey).deadline ||
          Date.now() - item.sourceMs >= cameraLimitMs) return res.writeHead(204).end()
      if (lastSequence === String(item.sequence)) return res.writeHead(204).end()
      if (ownerFrame) res.setHeader('X-Frame-Key', item.frameKey)
      res.writeHead(200, {
        'Content-Type': 'image/jpeg', 'X-Sequence': item.sequence,
        'X-Source-Ms': item.sourceMs, 'X-Ingress-Ms': item.ingressMs,
      }).end(item.bytes)
    },
    close() {
      closed = true
      feeds.clear()
      if (!failed) stop?.()
    },
  }
}

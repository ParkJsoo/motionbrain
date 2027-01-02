import type { Preview, PreviewFrame } from '../domain/ports.ts'
import type { Camera, Displayed, ManualView } from '../../contracts/manual.ts'
import { randomUUID } from 'node:crypto'
import { cameraNames, cameraLimitMs } from '../../contracts/manual.ts'

// The browser must acknowledge two decoded frames. Keep only timestamps
// for older sequences, never an image backlog on the control socket.
export function cameraSession(start: Preview, fault: (reason: string) => void) {
  const feeds = new Map<
    Camera,
    {
      size?: PreviewFrame['size']
      frameKey: string
      sequence: number
      sourceMs: number
      ingressMs: number
      times: Map<string, { sourceMs: number; deadline: number }>
      bytes: Buffer
    }
  >()
  let stop: ReturnType<Preview>,
    failed = '',
    startupDeadline = 0,
    closed = false
  function fail(reason: string) {
    if (closed || failed) return
    failed = reason
    feeds.clear()
    stop?.()
    fault(reason)
  }

  function receive({ view, sequence, sourceMs, ingressMs, jpeg, size }: PreviewFrame) {
    if (closed || failed) return
    const previous = feeds.get(view)
    const age = Date.now() - sourceMs
    if (
      sequence !== (previous?.sequence ?? -1) + 1 ||
      sourceMs <= (previous?.sourceMs ?? 0) ||
      age < 0 ||
      age >= cameraLimitMs
    )
      return fail(cameraNames[view] + ' · 영상 지연 또는 시각 역행')
    const times = previous?.times ?? new Map<string, { sourceMs: number; deadline: number }>()
    const frameKey = randomUUID()
    times.set(frameKey, { sourceMs, deadline: performance.now() + cameraLimitMs - age })
    if (times.size > 12) {
      const first = times.keys().next()
      if (!first.done) times.delete(first.value)
    }
    feeds.set(view, {
      size,
      frameKey,
      sequence,
      sourceMs,
      ingressMs,
      times,
      bytes: Buffer.from(jpeg, 'base64'),
    })
  }

  return {
    begin() {
      if (startupDeadline || closed) return
      startupDeadline = performance.now() + 10000
      stop = start(receive, fail)
    },
    checkSource() {
      if (!startupDeadline || failed || closed) return
      for (const view of ['external', 'gripper'] as const) {
        const latest = feeds.get(view)
        if (!latest && performance.now() >= startupDeadline)
          return fail(cameraNames[view] + ' · 첫 영상 시간 초과')
        if (latest && performance.now() >= (latest.times.get(latest.frameKey)?.deadline ?? 0)) {
          return fail(cameraNames[view] + ' · 영상 갱신 중단')
        }
      }
    },
    get status(): ManualView['cameras'] {
      return failed ? 'failed' : startupDeadline ? 'started' : 'off'
    },
    metrics() {
      function last(view: Camera) {
        const item = feeds.get(view)
        return item ? { at: item.sourceMs, sequence: item.sequence, ingress: item.ingressMs } : null
      }
      return { external: last('external'), gripper: last('gripper') }
    },
    get failure() {
      return failed
    },
    missing(displayed: Displayed | null) {
      for (const view of ['external', 'gripper'] as const) {
        const current = feeds.get(view)
        const sample = current?.times.get(displayed?.[view] ?? '')
        const age = sample ? Date.now() - sample.sourceMs : Infinity
        if (!sample || performance.now() >= sample.deadline || age < 0 || age >= cameraLimitMs) {
          const latest = current ? Date.now() - current.sourceMs + 'ms' : '없음'
          const shown = sample ? age + 'ms' : displayed?.[view] ? '확인 불가' : '없음'
          return cameraNames[view] + ' · 최신 영상 표시 미확인 · 원본 ' + latest + ' · 표시 ' + shown
        }
      }
      return ''
    },
    nextFrame(view: Camera, lastSequence?: string | string[]) {
      const item = feeds.get(view)
      const deadline = item?.times.get(item.frameKey)?.deadline
      if (
        !item ||
        !deadline ||
        performance.now() >= deadline ||
        Date.now() < item.sourceMs ||
        Date.now() - item.sourceMs >= cameraLimitMs
      )
        return null
      if (lastSequence === String(item.sequence)) return null
      const { frameKey, sequence, sourceMs, ingressMs, bytes } = item
      return { deadline, frameKey, sequence, sourceMs, ingressMs, bytes, size: item.size }
    },
    close() {
      closed = true
      feeds.clear()
      if (!failed) stop?.()
    },
  }
}

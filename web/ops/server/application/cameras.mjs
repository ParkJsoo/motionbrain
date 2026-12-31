import { randomUUID } from 'node:crypto'
import { cameraNames, cameraLimitMs } from '../../contracts/manual.ts'

// The browser must acknowledge two decoded frames. Keep only timestamps
// for older sequences, never an image backlog on the control socket.
export function cameraSession(start, fault) {
  const feeds = new Map()
  let stop,
    failed = '',
    startupDeadline = 0,
    closed = false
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
    if (
      sequence !== (previous?.sequence ?? -1) + 1 ||
      sourceMs <= (previous?.sourceMs ?? 0) ||
      age < 0 ||
      age >= cameraLimitMs
    )
      return fail(cameraNames[view] + ' · 영상 지연 또는 시각 역행')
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
        if (!latest && performance.now() >= startupDeadline)
          return fail(cameraNames[view] + ' · 첫 영상 시간 초과')
        if (latest && performance.now() >= latest.times.get(latest.frameKey).deadline) {
          return fail(cameraNames[view] + ' · 영상 갱신 중단')
        }
      }
    },
    get status() {
      return failed ? 'failed' : startupDeadline ? 'started' : 'off'
    },
    metrics() {
      function last(view) {
        const item = feeds.get(view)
        return item ? { at: item.sourceMs, sequence: item.sequence, ingress: item.ingressMs } : null
      }
      return { external: last('external'), gripper: last('gripper') }
    },
    get failure() {
      return failed
    },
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
    nextFrame(view, lastSequence) {
      const item = feeds.get(view)
      if (
        !item ||
        performance.now() >= item.times.get(item.frameKey).deadline ||
        Date.now() - item.sourceMs >= cameraLimitMs
      )
        return null
      if (lastSequence === String(item.sequence)) return null
      const { frameKey, sequence, sourceMs, ingressMs, bytes } = item
      return { frameKey, sequence, sourceMs, ingressMs, bytes }
    },
    close() {
      closed = true
      feeds.clear()
      if (!failed) stop?.()
    },
  }
}

import { randomUUID } from 'node:crypto'
import { cameraLimitMs } from '../../contracts/manual.ts'
import type { DetectionState } from '../../contracts/detection.ts'
import type { Detect, DetectionFrame as Frame } from '../domain/ports.ts'

// One session, one outstanding inference. Multiple viewers share a result, never the control ticket.
export function detectionSession(detect: Detect) {
  const lifetime = new AbortController()
  let running = false
  let latest:
    | { expires: number; id: string; sequence: number; sourceMs: number; state: Promise<DetectionState> }
    | undefined
  async function run(id: string, frame: Frame): Promise<DetectionState> {
    if (!frame.size) return { status: 'unsupported' }
    const age = Date.now() - frame.sourceMs
    if (age < 0 || age >= cameraLimitMs || lifetime.signal.aborted) return { status: 'expired' }
    const now = performance.now()
    const deadline = Math.min(now + 450, frame.deadline, now + cameraLimitMs - age)
    if (now >= deadline) return { status: 'expired' }
    running = true
    const timeout = AbortSignal.timeout(Math.floor(deadline - now))
    const signal = AbortSignal.any([lifetime.signal, timeout])
    try {
      const state = await detect(id, frame, signal)
      return signal.aborted || performance.now() >= deadline ? { status: 'expired' } : state
    } catch {
      return { status: signal.aborted ? 'expired' : 'unavailable' }
    } finally {
      running = false
    }
  }
  return {
    start(frame: Frame) {
      if (latest?.sequence === frame.sequence) return latest.id
      if (running) return null
      const id = randomUUID()
      latest = {
        expires: frame.deadline,
        id,
        sequence: frame.sequence,
        sourceMs: frame.sourceMs,
        state: run(id, frame),
      }
      return id
    },
    async read(id: unknown) {
      const job = latest
      if (!job || job.id !== id) return null
      const state = await job.state
      const age = Date.now() - job.sourceMs
      if (
        performance.now() >= job.expires ||
        job !== latest ||
        lifetime.signal.aborted ||
        age < 0 ||
        age >= cameraLimitMs
      )
        return null
      return { id: job.id, sequence: job.sequence, sourceMs: job.sourceMs, state }
    },
    close() {
      latest = undefined
      lifetime.abort()
    },
  }
}

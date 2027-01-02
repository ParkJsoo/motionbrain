import type { ClockSample, CommandEvent } from '../../contracts/recordings.ts'
import type { Account, Controller, Journal, NewEvent, Phase, Reading } from '../domain/ports.ts'
import type { Sample } from '../../contracts/operations.ts'
import type { cameraSession } from './cameras.ts'
import { accessLimitMs } from '../domain/control.ts'
import { randomUUID } from 'node:crypto'
import { statusReadFailure, isCurrentObservation } from '../../contracts/incident.ts'
import { failureReason, ReadTimeout } from '../domain/controllerError.ts'

type Source = { actor: string; feeds: ReturnType<typeof cameraSession>; id: string; phase: Phase | null }
export type Observer = { account: Account; verified: number; source?: string; preview?: string }

export function observations(
  controller: Pick<Controller, 'monitor' | 'cancelReads' | 'scoped'>,
  storage: Pick<Journal, 'run'>,
) {
  const samples: Sample[] = []
  let current: Source | null = null,
    sample: Sample | null = null,
    issue = '',
    observing = false,
    closed = false
  let generation = 0,
    timedOut = false
  const snapshot = () => ({
    sample,
    issue,
    operator: current?.actor ?? null,
    phase: current?.phase ?? null,
    cameras: current?.feeds.metrics() ?? { external: null, gripper: null },
    videoFault: current?.feeds.failure ?? '',
  })
  function append(event: NewEvent, source?: Source | null) {
    const context = !source || source === current ? snapshot() : null
    const write = storage.run({
      type: 'append',
      event: { at: Date.now(), ...event, context, actor: source?.actor ?? 'system', session: source?.id },
    })
    if (event.kind === 'intent') return write
    void write.catch(() => {})
  }
  function observe(reading: Reading, start: number) {
    const at = Date.now()
    sample = { at, reading, elapsed: Math.round(performance.now() - start) }
    samples.push(sample)
    if (samples.length > 60) samples.shift()
    if (issue) append({ kind: 'session', action: '상태 수신 재개', detail: reading.state }, current)
    issue = ''
    timedOut = false
  }
  async function poll() {
    if (closed || current || observing) return
    observing = true
    const epoch = generation
    const start = performance.now()
    try {
      const reading = await controller.monitor(() => !current && !closed && epoch === generation)
      if (!current && !closed && epoch === generation) observe(reading, start)
    } catch (error) {
      if (current || closed || epoch !== generation) return
      const reason = failureReason(error)
      const timeout = error instanceof ReadTimeout
      if (issue !== reason && !(timedOut && timeout)) {
        append({ kind: 'fault', code: statusReadFailure, action: '상태 조회', detail: reason })
      }
      timedOut = timeout
      issue = reason
      sample = null
    } finally {
      observing = false
    }
  }

  // Read-only access is scoped to this subscriber and the current operator session.
  function observerKey(client: Observer) {
    if (
      !current ||
      current.feeds.status !== 'started' ||
      !client.account.canControl ||
      client.account.actor !== current.actor ||
      performance.now() - client.verified >= accessLimitMs
    )
      return null
    if (client.source !== current.id) {
      client.source = current.id
      client.preview = randomUUID()
    }
    return client.preview ?? null
  }
  return {
    snapshot,
    poll,
    observerKey,
    samples,
    get streaming() {
      return current?.feeds.status === 'started'
    },
    observedAt() {
      return !issue && sample && isCurrentObservation(Date.now(), sample.at) ? sample.at : null
    },
    pause() {
      if (current) return
      generation++
      controller.cancelReads()
      sample = null
    },
    claim(
      actor: string,
      feeds: Source['feeds'],
      trace?: { command(event: CommandEvent): void; clock(sample: ClockSample): void },
    ) {
      const source: Source = { actor, feeds, id: randomUUID(), phase: null }
      generation++
      controller.cancelReads()
      current = source
      sample = null
      append({ kind: 'session', action: '조작권 획득', detail: '제어기 확인 시작' }, source)
      return {
        device: controller.scoped((event) => {
          trace?.command({ ...event, at: Date.now() })
          return append(event, source)
        }, trace?.clock),
        phase(value: Phase) {
          source.phase = value
        },
        unavailable(reason: string, timeout: boolean) {
          if (current !== source) return
          issue = reason
          timedOut = timeout
          sample = null
        },
        sample(reading: Reading, start: number) {
          if (current === source) observe(reading, start)
        },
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
    },
  }
}

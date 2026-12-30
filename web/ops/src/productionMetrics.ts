import type { Board } from './productionProtocol'
import type { Trace } from './cell'

type Entry = Board['events'][number]

function mean(values: number[]) {
  return values.length ? values.reduce((a, b) => a + b, 0) / values.length : null
}

// A new simulation clock starts for each assigned step. Never subtract across jobs.
function cycle(event: Entry) {
  const t = event.detail.transitions
  if (!t || !(t.prepare < t.inspect && t.inspect < t.return && t.return < t.complete)) return null
  const ms = t.complete - t.prepare
  return ms <= (event.detail.duration_ms ?? 0) ? ms : null
}

export function productionMetrics({ orders, steps, events }: Board) {
  const done = orders.filter(o => o.status === 'completed').length
  const closed = orders.filter(o => ['completed', 'cancelled', 'aborted'].includes(o.status)).length
  const stamps = events.map(e => Date.parse(e.recorded_at))
  const ordered = stamps.every((v, i) => Number.isFinite(v) && (!i || v >= stamps[i - 1]))
  const span = ordered && stamps.length ? stamps.at(-1)! - stamps[0] : 0
  const byJob = new Map<string, Entry[]>()
  const blocks = []
  for (const event of events) {
    if (!event.job_id) continue
    const history = byJob.get(event.job_id) ?? []
    if (event.status === 'unresolved') {
      blocks.push({ event, first: history.find(e => e.status === 'cancelling') ?? event })
    }
    history.push(event)
    byJob.set(event.job_id, history)
  }

  const breakdown = (arm?: string) => {
    const assigned = steps.filter(s => s.job_id && (!arm || s.arm === arm))
    const cycles: number[] = [], waits: number[] = [], leases: number[] = []
    let verified = 0, released = 0
    for (const step of assigned) {
      const history = byJob.get(step.job_id!) ?? []
      const start = history.find(e => e.status === 'assigned')
      const end = history.at(-1)
      if (step.state === 'succeeded') {
        verified++
        if (end && (end.reason === 'return_verified' || end.reason === 'step_verified')) {
          const ms = cycle(end)
          if (ms !== null) cycles.push(ms)
        }
      }
      // The next step enters the queue at the previous step's verified return.
      const queued = events.find(e => e.code === step.code && (step.step === 1
        ? e.reason === 'registered' : e.reason === 'step_verified' && e.step === step.step - 1))
      if (ordered && start && queued && queued.cursor < start.cursor) {
        waits.push(Date.parse(start.recorded_at) - Date.parse(queued.recorded_at))
      }
      if (['succeeded', 'not_started', 'aborted'].includes(step.state ?? '')) {
        released++
        const release = Date.parse(step.released_at ?? '')
        if (ordered && start && end && end.cursor > start.cursor &&
            ['queued', 'completed', 'cancelled', 'aborted'].includes(end.status) &&
            release >= Date.parse(end.recorded_at)) {
          leases.push(release - Date.parse(start.recorded_at))
        }
      }
    }
    return { assigned: assigned.length, released, verified, cycle: mean(cycles), wait: mean(waits),
      lease: mean(leases), missing: verified - cycles.length + assigned.length - waits.length + released - leases.length }
  }
  return { done, closed, span, rate: span > 0 ? done * 3600000 / span : null, blocks,
    fixture: breakdown(), arm_a: breakdown('arm_a'), arm_b: breakdown('arm_b') }
}

// Both arms request the fixture when the common preparation barrier opens.
export function cellTimes({ points }: Trace) {
  const request = points.find(p => p.phase === 'inspect_a')!
  const transfer = points.find(p => p.phase === 'inspect_b')
  const end = points.find(p => p.phase === 'complete')
  return { waitB: transfer ? transfer.at - request.at : null,
    useA: transfer ? transfer.at - request.at : null,
    useB: transfer && end ? end.at - transfer.at : null }
}

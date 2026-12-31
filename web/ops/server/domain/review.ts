import { z } from 'zod'
import { otherFailure, statusReadFailure } from '../../contracts/incident.ts'

export const incidentRevision = z.strictObject({
  code: z.enum([statusReadFailure, otherFailure]),
  at: z.int(),
  state: z.enum(['open', 'ack', 'resolved']),
  last: z.int().nullable(),
})

type Incident = z.infer<typeof incidentRevision>

type Review = {
  previous: number
  state: 'ack' | 'resolved'
  observedAt: number | null
}

// Evaluate inside the same transaction as the write so competing reviewers
// cannot both act on the same revision.
export function reviewDecision(event: Incident | undefined, request: Review) {
  if (!event || event.state === 'resolved' || (event.last ?? 0) !== request.previous) {
    return 'conflict'
  }
  if (
    request.state === 'resolved' &&
    event.code === statusReadFailure &&
    !(request.observedAt != null && request.observedAt > event.at)
  ) {
    return 'blocked'
  }
  return 'apply'
}

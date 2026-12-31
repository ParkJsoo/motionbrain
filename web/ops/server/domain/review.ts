import { statusReadFailure, type IncidentCode } from '../../contracts/incident.ts'

type Incident = {
  code: IncidentCode
  at: number
  state: 'open' | 'ack' | 'resolved'
  last: number | null
}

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
  if (request.state === 'resolved' && event.code === statusReadFailure &&
      !(request.observedAt != null && request.observedAt > event.at)) {
    return 'blocked'
  }
  return 'apply'
}

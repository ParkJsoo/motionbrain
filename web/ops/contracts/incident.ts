export const statusReadFailure = 'controller.status_read_failed'
export const otherFailure = 'other'
export type IncidentCode = typeof statusReadFailure | typeof otherFailure

export const observationLimitMs = 2200

export function isCurrentObservation(now: number, at: number) {
  return now >= at && now - at < observationLimitMs
}

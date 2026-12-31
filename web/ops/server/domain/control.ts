import type { ManualView } from '../../contracts/manual.ts'

type Phase = ManualView['phase']

export const recheckAccessMs = 3000
export const accessLimitMs = 5000
export const ticketLimitMs = 350

export function requiresLiveVideo(phase: Phase, hasSession: boolean) {
  return (
    (phase === 'lighting' && hasSession) ||
    ['arming', 'armed', 'pressing', 'running', 'releasing'].includes(phase)
  )
}

export function isFreshTicket(issued: number, now: number) {
  return now >= issued && now - issued < ticketLimitMs
}

// Ignore the delayed completion of DISARM when STOP supersedes it.
export function canInterrupt(phase: Phase, ending: string | undefined, command: 'stop' | 'disarm') {
  return phase !== 'failed' && (phase !== 'ending' || (command === 'stop' && ending !== 'stop'))
}

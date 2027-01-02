import type { ClockSample, CommandEvent } from '../../contracts/recordings.ts'
import type { DetectionState, ImageSize } from '../../contracts/detection.ts'
import type { Camera, ManualEntry, ManualView } from '../../contracts/manual.ts'
import type { IncidentCode } from '../../contracts/incident.ts'
import type { EventRow, Monitor, Report } from '../../contracts/operations.ts'

export type Check = () => boolean
export type Reading = NonNullable<ManualView['reading']>
export type Phase = ManualView['phase']
export type Gesture = {
  axis: number
  joint: string
  label: string
  action: string
  id: string
  sentAt: number
  percent?: number
  receipt?: Promise<number>
  lease?: { generation: number; seq: number }
}
export type Metadata = {
  request?: string | null
  duration?: number
  code?: IncidentCode
  command?: CommandEvent['command']
}
export type NewEvent = Pick<EventRow, 'kind' | 'action' | 'detail'> & Metadata
export type Observe = (event: NewEvent) => Promise<unknown> | undefined
type Read = (valid: Check) => Promise<Reading>
export interface Controller {
  history: ManualEntry[]
  record(kind: ManualEntry['kind'], action: string, detail: string, metadata?: Metadata): void
  fault(action: string, error: unknown, code?: IncidentCode): void
  scoped(observe: Observe, clock?: (sample: ClockSample) => void): Controller
  cancelReads(): void
  monitor: Read
  standby: Read
  ready: Read
  connect(valid: Check): Promise<Reading | null>
  checkArmed: Read
  light(on: boolean, armed: boolean, valid: Check, canSend: Check): Promise<Reading>
  arm(begin: () => string | null, valid: Check): Promise<Reading>
  move(session: string, gesture: Gesture, valid: Check, current: Check): Promise<Reading>
  release(
    joint: string,
    session: string,
    label: string,
    valid: Check,
    movement: Promise<number> | undefined,
    request: string,
  ): Promise<Reading>
  end(cmd: 'stop' | 'disarm', session: string | null, valid: Check, request: string): Promise<Reading>
}

export type DetectionFrame = {
  deadline: number
  sequence: number
  sourceMs: number
  bytes: Buffer
  size?: ImageSize
}
export type Detect = (id: string, frame: DetectionFrame, signal: AbortSignal) => Promise<DetectionState>
export type PreviewFrame = {
  size?: ImageSize
  view: Camera
  sequence: number
  sourceMs: number
  ingressMs: number
  jpeg: string
}
export type Preview = (
  receive: (frame: PreviewFrame) => void,
  fail: (reason: string) => void,
) => (() => void) | undefined
export type Account = Pick<Monitor, 'actor' | 'role'> & { canControl: boolean; verify(): Promise<void> }
export type Login = (packet: unknown) => Promise<Account>
export type StoredEvent = NewEvent &
  Pick<EventRow, 'actor' | 'at'> &
  Partial<Pick<EventRow, 'context' | 'session' | 'incident'>>
export type JournalMessage =
  | { type: 'append'; event: StoredEvent }
  | { type: 'summary' }
  | Exclude<Report, { type: 'review' }>
  | (Extract<Report, { type: 'review' }> & { actor: string; observedAt: number | null })
export interface Journal {
  readonly healthy: boolean
  run(message: JournalMessage): Promise<unknown>
  close(): void
}

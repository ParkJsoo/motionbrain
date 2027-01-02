import { z } from 'zod'

export const recordingId = z.uuid()
export const outcomes = ['success', 'failure', 'intervention', 'unknown'] as const
export const attempt = z
  .strictObject({
    from: z.int().nonnegative(),
    to: z.int().positive(),
    outcome: z.enum(outcomes),
    note: z.string().trim().max(300),
  })
  .refine(({ from, to }) => from < to && to - from <= 120_000)

export type Attempt = z.infer<typeof attempt>
export type Recording = {
  id: string
  actor: string
  from: number
  armAt: number
  to: number | null
  status: 'recording' | 'complete' | 'partial'
  issues: string[]
  candidate: 'pending' | 'saved' | 'failed' | null
  attempts: { id: string; from: number; to: number; outcome: Attempt['outcome']; note: string }[]
}
export type FrameIndex = {
  view: 'external' | 'gripper'
  sequence: number
  at: number
  ingressMs: number
  receivedAt: number
}
export type AppliedOutput = {
  sequence: number
  atMs: number
  actionOrdinal: number
  motor: number
  pwm: number
  reason: 'driver_write' | 'forced_off'
}
export type ClockSample = { bootId: string; atMs: number; sentAt: number; receivedAt: number }
export type TimedOutput = AppliedOutput & { from: number | null; to: number | null }
export type CommandEvent = {
  at: number
  kind: string
  action: string
  detail: string
  request?: string | null
  duration?: number
  command?: {
    path: string
    fields?: {
      cmd?: string
      joint?: string
      action?: string
      percent?: number
      lease?: string
      leaseSeq?: number
    }
    commandId?: number
  }
}
export type OutputCursor = {
  stage: 'baseline' | 'terminal'
  bootId: string
  sequence: number
  dropped: number
  sentAt: number
  receivedAt: number
}
export type RecordingDetail = {
  recording: Recording
  frames: FrameIndex[]
  commands: CommandEvent[]
  outputs: TimedOutput[]
  clocks: ClockSample[]
  cursors: OutputCursor[]
}

import type { IncidentCode } from '../contracts/incident'
import { z } from 'zod'
import type { ManualView } from './manualProtocol'

const id = z.int().positive()
const time = z.int().nonnegative()
export const report = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('query'), filter: z.enum(['all','commands','sent','accepted','verified','session','fault','review','active','open','ack','resolved']),
    text: z.string().trim().max(80), before: time, since: time, until: time }),
  z.strictObject({ type: z.literal('inspect'), id }),
  z.strictObject({ type: z.literal('review'), id, previous: time, state: z.enum(['ack','resolved']),
    note: z.string().trim().min(1).max(300).refine(value => !/[a-f0-9]{64}/i.test(value)) }),
])
export type Report = z.infer<typeof report>
export type Sample = { at: number, reading: NonNullable<ManualView['reading']>, elapsed: number }
export type Snapshot = {
  sample: Sample | null, issue: string, operator: string | null, phase: ManualView['phase'] | null,
  cameras: Record<'external' | 'gripper', { at: number, sequence: number, ingress: number } | null>,
  videoFault: string
}
export type EventRow = {
  id: number, at: number, actor: string, session: string | null, kind: 'intent'|'sent'|'accepted'|'verified'|'fault'|'session'|'review',
  action: string, detail: string, request: string | null, duration: number | null, context: Snapshot | null,
  code: IncidentCode | null, reviewer: string | null, incident: number | null, state: 'open'|'ack'|'resolved'|null
}
export type Overview = {
  sent: number, accepted: number, latency: number | null, faults: number, active: number,
  recent: EventRow[], issues: EventRow[]
}
export type Monitor = {
  observerKey: string | null, received: number, actor: string, role: 'admin'|'operator'|'viewer', now: number, health: Snapshot, samples: Sample[],
  storage: boolean, summary: Overview | null
}
export type Page = { items: EventRow[], more: boolean }
export type Detail = { event: EventRow, related: EventRow[], nearby: EventRow[] }

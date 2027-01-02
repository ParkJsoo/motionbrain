import { otherFailure, statusReadFailure } from './incident.ts'
import { z } from 'zod'
import { manualView } from './manual.ts'

const id = z.int().positive()
const time = z.int().nonnegative()
export const report = z.discriminatedUnion('type', [
  z.strictObject({
    type: z.literal('query'),
    filter: z.enum([
      'all',
      'commands',
      'sent',
      'accepted',
      'verified',
      'session',
      'fault',
      'review',
      'active',
      'open',
      'ack',
      'resolved',
    ]),
    text: z.string().trim().max(80),
    before: time,
    since: time,
    until: time,
  }),
  z.strictObject({ type: z.literal('inspect'), id }),
  z.strictObject({
    type: z.literal('review'),
    id,
    previous: time,
    state: z.enum(['ack', 'resolved']),
    note: z
      .string()
      .trim()
      .min(1)
      .max(300)
      .refine((value) => !/[a-f0-9]{64}/i.test(value)),
  }),
])
export type Report = z.infer<typeof report>

const sample = z.strictObject({
  at: time,
  elapsed: time,
  reading: manualView.shape.reading.unwrap(),
})
const camera = z.strictObject({ at: time, sequence: time, ingress: time }).nullable()
const snapshot = z.strictObject({
  sample: sample.nullable(),
  issue: z.string(),
  operator: z.string().nullable(),
  phase: manualView.shape.phase.nullable(),
  cameras: z.strictObject({ external: camera, gripper: camera }),
  videoFault: z.string(),
})
// Historical records predate the light reading. Never relax live packets.
const archivedSnapshot = snapshot.extend({
  sample: sample
    .extend({
      reading: sample.shape.reading.extend({ light: z.boolean().nullable().default(null) }),
    })
    .nullable(),
})
const eventRow = z.strictObject({
  id,
  at: time,
  actor: z.string(),
  session: z.string().nullable(),
  kind: z.enum(['intent', 'sent', 'accepted', 'verified', 'fault', 'session', 'review']),
  action: z.string(),
  detail: z.string(),
  request: z.string().nullable(),
  duration: time.nullable(),
  context: archivedSnapshot.nullable(),
  code: z.enum([statusReadFailure, otherFailure]).nullable(),
  reviewer: z.string().nullable(),
  incident: id.nullable(),
  state: z.enum(['open', 'ack', 'resolved']).nullable(),
})
const rows = z.array(eventRow)
export const summary = z.strictObject({
  sent: time,
  accepted: time,
  latency: time.nullable(),
  faults: time,
  active: time,
  recent: rows,
  issues: rows,
})
const live = { observerKey: z.uuid().nullable(), now: time, health: snapshot }
const monitor = z.strictObject({
  type: z.literal('monitor'),
  ...live,
  recordingKey: z.uuid().optional(),
  actor: z.string(),
  role: z.enum(['admin', 'operator', 'viewer']),
  samples: z.array(sample).max(60),
  storage: z.boolean(),
  summary: summary.nullable(),
})
const page = z.strictObject({ items: rows, more: z.boolean() })
const detail = z.strictObject({ event: eventRow, related: rows, nearby: rows })
const review = z.union([
  z.strictObject({ conflict: z.boolean() }),
  z.strictObject({ blocked: z.literal(true) }),
])

export const operationsPacket = z.discriminatedUnion('type', [
  monitor,
  z.strictObject({ type: z.literal('metrics'), ...live }),
  z.strictObject({ type: z.literal('query'), result: page }),
  z.strictObject({ type: z.literal('inspect'), result: detail.nullable() }),
  z.strictObject({ type: z.literal('review'), result: review }),
  z.strictObject({ type: z.literal('error'), message: z.string() }),
])

export type Sample = z.infer<typeof sample>
export type EventRow = z.infer<typeof eventRow>
export type Monitor = z.infer<typeof monitor> & { received: number }
export type Page = z.infer<typeof page>
export type Detail = z.infer<typeof detail>
export type Packet = z.infer<typeof operationsPacket>
export type ReportResults = {
  [K in Report['type']]: Extract<Packet, { type: K }>['result']
}

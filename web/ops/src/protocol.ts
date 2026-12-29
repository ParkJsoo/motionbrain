import { z } from 'zod'

const counter = z.int().nonnegative()
// Match the API's Unicode code point limit, including supplementary characters.
const text = z.string().regex(/^[^\x00-\x1f]{1,320}$/u)
const date = z.iso.datetime({ offset: true })
const serial = z.string().regex(/^\d{1,19}$/)
const state = z.enum(['queued','assigned','checking','held','running','unresolved',
  'succeeded','failed','aborted','not_started'])
const time = { stage_id: serial, observed_at: date }
const digest = z.string().regex(/^[a-f0-9]{64}$/)
const observation = z.object({
  ...time, kind: z.literal('observation'), camera: z.enum(['side','near']),
  frame_id: text, image_sha256: digest,
  detection: z.object({
    modelSha256: digest, imageSha256: digest, sourceFrameId: text,
    detectionSourceFrameId: text, controlEligible: z.literal(false), pillarSource: text,
  }).nullable(),
}).refine(o => !o.detection || (o.camera === 'side' && o.frame_id === o.detection.sourceFrameId &&
  o.frame_id === o.detection.detectionSourceFrameId && o.image_sha256 === o.detection.imageSha256))

const payload = z.union([
  z.object({ kind: z.literal('stage'), name: text, decision: text }),
  observation,
  z.object({ ...time, kind: z.literal('command'), command_id: text, phase: z.enum([
    'pending','validating','dispatching','not_sent','known_terminal','outcome_unknown',
  ]) }),
  z.object({ ...time, kind: z.literal('output'), command_id: text, response_received: z.boolean(),
    five_axes_off: z.boolean().nullable(), mechanical_stop: z.boolean().nullable(),
    scene_stable: z.boolean().nullable() }),
  z.object({ kind: z.enum(['assign','check','hold','start','succeed','fail','abort',
    'skip','interrupt','recover','retry']), reason: text, intervention: z.boolean().optional() }),
  z.object({ title: text, device_id: text }),
])
const event = z.object({
  event_id: serial, version: z.int().positive(), actor: text, kind: text,
  attempt: counter.nullable(), recorded_at: date, state, payload,
}).refine(e => e.kind === ('kind' in e.payload ? e.payload.kind : 'enqueue'))

const job = z.object({
  id: z.uuid(), title: text, label: text, device_id: text, source: z.enum(['simulation','recording']),
  version: z.int().positive(), state, attempt: counter, updated_at: date,
  manual: z.boolean().nullable(), has_output: z.boolean(),
  incident: serial.nullable(), reason: text.nullable(), events: z.array(event).min(1).max(12),
}).refine(j => j.events[0].state === j.state &&
  j.events.every((e, i) => e.version === j.version - i &&
    (!i || BigInt(e.event_id) < BigInt(j.events[i - 1].event_id))) &&
  !!j.reason === !!j.incident && !!j.incident === ['held', 'unresolved'].includes(j.state))

export const boardSchema = z.object({
  cursor: z.string().regex(/^[a-f0-9-]{36}:\d{1,19}$/),
  totals: z.object({ jobs: counter, devices: counter, running: counter, queued: counter, incidents: counter,
    warnings: counter }),
  warnings: z.array(z.object({
    job_id: z.uuid(), device_id: text, command_id: text, event_id: serial,
    phase: z.enum(['pending','validating','dispatching','known_terminal','outcome_unknown']),
  })).max(30),
  jobs: z.array(job).max(30),
}).refine(b => b.warnings.length === Math.min(30, b.totals.warnings) &&
  b.jobs.length === Math.min(30, b.totals.jobs) &&
  new Set(b.jobs.map(j => j.id)).size === b.jobs.length)

export type Board = z.infer<typeof boardSchema>
export type Job = Board['jobs'][number]
export type Entry = Job['events'][number]

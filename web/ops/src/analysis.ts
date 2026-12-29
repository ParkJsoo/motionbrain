import { z } from 'zod'
import type { Observation } from './observations'

const count = z.int().nonnegative()
const id = z.string().regex(/^[1-9][0-9]{0,18}$/)
const digest = z.string().regex(/^[a-f0-9]{64}$/)
// Match the API's Unicode code point limit, including supplementary characters.
const text = z.string().regex(/^[^\x00-\x1f]{1,320}$/u)
const source = z.enum(['simulation', 'recording'])
const at = z.iso.datetime({ offset: true })
const group = z.object({
  source, device: text.nullable(), label: text.nullable(),
  model: z.union([digest, z.enum(['multiple','none'])]).nullable(),
  attempts: count.positive(), succeeded: count, failed: count, aborted: count, not_started: count,
  held: count, unresolved: count, ongoing: count, had_hold: count, had_unknown: count,
  interventions: count, intervention_unreported: count, success_without_output: count,
  observations: count, commands: count,
}).refine(g => g.succeeded + g.failed + g.aborted + g.not_started + g.held + g.unresolved + g.ongoing === g.attempts &&
  g.success_without_output <= g.succeeded &&
  Math.max(g.interventions + g.intervention_unreported, g.had_hold, g.had_unknown) <= g.attempts &&
  !!g.device === !!g.label && !(g.device && g.model))

const frame = z.object({
  event_id: id, observed_at: at, recorded_at: at, offset_ms: z.number().nonpositive(),
  frame_id: text, image_sha256: digest, model: digest.nullable(),
})
const output = z.object({
  observed_at: at, response_received: z.boolean(), five_axes_off: z.boolean().nullable(),
  mechanical_stop: z.boolean().nullable(), scene_stable: z.boolean().nullable(),
})
const command = z.object({
  command_id: text, event_id: id, job_id: z.uuid(), title: text, device: text, source,
  attempt: count.positive(), stage_id: id, stage: text, recorded_at: at, observed_at: at,
  phase: z.enum(['not_sent','pending','validating','dispatching','known_terminal','outcome_unknown']),
  explicit: z.boolean(), ambiguous: z.array(z.enum(['side','near'])).max(2),
  side: frame.nullable(), near: frame.nullable(), output: output.nullable(),
  output_recorded_at: at.nullable(), output_ms: z.number().nonnegative().nullable(),
}).refine(c => (!c.explicit || (c.side && c.near)) && c.ambiguous.every(k => !c[k]) &&
  !!c.output === !!c.output_recorded_at && (c.output || c.output_ms === null))

const stop = z.object({
  event_id: id, attempt: count.positive(), kind: z.enum(['hold','interrupt','skip','abort','fail']),
  reason: text, recorded_at: at, stage_id: id.nullable(), stage: text.nullable(), decision: text.nullable(),
  observations: z.array(z.object({
    camera: z.enum(['side','near']), event_id: id, frame_id: text, observed_at: at,
  })).max(2),
})

export const reportSchema = z.object({
  stops: z.array(stop).max(2),
  job_id: z.uuid().nullable(), as_of: at, queued: count, more: z.boolean(),
  rows: z.array(command).max(20), statistics: z.array(group),
}).refine(r => (!r.more || r.rows.length === 20) && r.rows.every((c,i) =>
  (!r.job_id || c.job_id === r.job_id) && (!i || BigInt(c.event_id) < BigInt(r.rows[i-1].event_id))))

export type Report = z.infer<typeof reportSchema>
export type CommandRow = Report['rows'][number]
export type Stat = Report['statistics'][number]

async function hash(image: string) {
  const bytes = Uint8Array.from(atob(image.split(',')[1]), ch => ch.charCodeAt(0))
  const digest = await crypto.subtle.digest('SHA-256', bytes)
  return Array.from(new Uint8Array(digest), n => n.toString(16).padStart(2, '0')).join('')
}

export async function matchedPair(row: Pick<CommandRow, 'side' | 'near' | 'explicit'>, pairs: Observation[]) {
  const { side, near } = row
  if (!row.explicit || !side || !near) return
  const pair = pairs.find(p => p.side.frameId === side.frame_id && p.near.frameId === near.frame_id)
  if (!pair) return
  const hashes = await Promise.all([hash(pair.side.image), hash(pair.near.image)])
  if (hashes[0] === side.image_sha256 && hashes[1] === near.image_sha256) return pair
}

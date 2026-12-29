import { z } from 'zod'

// Labels for the virtual bench only. No physical units or executable device payloads.
export const axes = ['집게', '손목', '팔꿈치', '어깨', '베이스']
export const modes = { manual: '수동', automatic: '자율', local: '현장 수동' }
const mode = z.enum(['manual', 'automatic', 'local'])
const axis = z.int().min(1).max(5)
const direction = z.union([z.literal(1), z.literal(-1)])
const serial = z.int().nonnegative()
const action = z.discriminatedUnion('kind', [
  z.strictObject({ kind: z.literal('claim'), mode }),
  z.strictObject({ kind: z.literal('jog'), axis, direction }),
  z.strictObject({ kind: z.enum(['arm','disarm','stop','release','cycle','intervene']) }),
])
export type Action = z.infer<typeof action>
export type Mode = z.infer<typeof mode>
export const input = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('request'), ticket: z.uuid(), seq: serial, action }),
  z.strictObject({ type: z.literal('pulse'), ticket: z.uuid(), confirm: z.uuid().optional() }),
])

const motion = z.object({
  name: z.string(), axis, direction, step: serial, total: serial,
  phase: z.enum(['pending', 'active', 'gap']),
})
export const state = z.object({
  type: z.literal('simulation'), ticket: z.uuid(), client: serial, stopTicket: z.uuid().nullable(), owner: serial.nullable(),
  mode: mode.nullable(), armed: z.boolean(), stopped: z.boolean(), revision: serial,
  motion: motion.nullable(), outputs: serial,
  log: z.array(z.object({ revision: serial, time: serial, message: z.string() })).max(16),
})
export const receipt = z.object({
  type: z.literal('receipt'), seq: serial, ok: z.boolean(), message: z.string(),
  confirm: z.uuid().optional(),
})
export type Simulation = z.infer<typeof state>

export function interrupts(action: Action) {
  return ['stop', 'disarm', 'intervene', 'release'].includes(action.kind)
}

export function ticketFor(view: Simulation, action: Action) {
  return interrupts(action) ? view.stopTicket : view.ticket
}

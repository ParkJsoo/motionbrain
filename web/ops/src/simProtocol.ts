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

export const login = z.strictObject({ type: z.literal('login'), token: z.string().regex(/^[a-f0-9]{64}$/) })
const name = z.string().regex(/^[A-Za-z0-9_-]{1,64}$/)
const role = z.enum(['admin', 'operator', 'viewer'])
export const identity = z.strictObject({ actor: name, role })
export const decision = z.strictObject({
  id: serial, recorded_at: z.iso.datetime({ offset: true }), actor: name, actor_role: role,
  action, allowed: z.boolean(), console_id: z.guid(), request_key: z.guid(),
})
export const audit = z.strictObject({
  type: z.literal('audit'), user: identity, rows: z.array(decision).max(20),
})
export type Audit = z.infer<typeof audit>

export function describe(action: Action) {
  if (action.kind === 'claim') return modes[action.mode] + ' 조작권 요청'
  if (action.kind === 'jog') return 'M' + action.axis + (action.direction > 0 ? ' +' : ' −')
  return { arm: 'ARM', disarm: 'DISARM', stop: 'STOP', release: '반납', intervene: '현장 개입', cycle: '자율 주기' }[action.kind]
}

const stamp = z.iso.datetime({ offset: true })
const stage = z.enum(['acknowledged', 'action', 'resolved'])
const phase = z.enum(['pending','active','gap','completed','interrupted','rejected','applied'])
const note = z.string().trim().min(1).max(320).regex(/^[^\u0000-\u001f]+$/u)
const command = decision.extend({
  outcome: z.union([phase, z.enum(['denied','waiting','unknown'])]),
  events: z.array(z.strictObject({
    phase, step: serial.max(3), elapsed_ms: serial, detail: z.string(), recorded_at: stamp,
    cause_key: z.guid().nullable(), cause_actor: name.nullable(),
  })).max(8),
  reviews: z.array(z.strictObject({ stage, note: z.string(), actor: name, recorded_at: stamp })).max(3),
})
export const commandQuery = z.strictObject({
  type: z.literal('commands'), before: serial.nullable(),
  review: z.strictObject({ target: z.guid(), stage, note }).optional(),
})
export const commandPage = z.strictObject({
  type: z.literal('commands'), before: serial.nullable(), rows: z.array(command).max(20),
  more: z.boolean(), saved: z.strictObject({ target: z.guid(), id: serial, stage }).nullable(),
})
export type CommandQuery = z.infer<typeof commandQuery>
export type CommandPage = z.infer<typeof commandPage>
export type Command = z.infer<typeof command>

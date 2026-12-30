import { z } from 'zod'
import { identity, login } from './simProtocol.ts'

const code = z.string().regex(/^[A-Z0-9][A-Z0-9-]{0,23}$/)
const id = z.uuid()
const count = z.int().positive()
const cursor = z.int().nonnegative()
const arm = z.enum(['arm_a', 'arm_b'])
const recipe = z.enum(['paired', 'standard'])
const priority = z.union([z.literal(0), z.literal(1)])
const status = z.enum(['queued', 'assigned', 'running', 'cancelling', 'unresolved', 'completed', 'cancelled', 'aborted'])
const site = { run: id, epoch: id }
const command = z.discriminatedUnion('action', [
  z.strictObject({ ...site, code, action: z.literal('register'), recipe, priority }),
  z.strictObject({ ...site, code, action: z.literal('start'), cursor }),
  z.strictObject({ ...site, code, action: z.enum(['cancel', 'abort']), version: count }),
])
export const packet = z.discriminatedUnion('type', [
  login, z.strictObject({ type: z.literal('command'), body: command, key: id }),
])
const step = { code, step: count, arm: arm.nullable(), job_id: id.nullable(), generation: count }
const change = { code, version: count, status }
export const board = z.object({
  ...site, cursor,
  offer: z.object({ code, step: count, arm, rule: z.enum(['fixture', 'least_assigned']) }).nullable(),
  orders: z.array(z.object({ ...step, ...change, recipe, priority, position: count })).max(50),
  steps: z.array(z.object({ ...step, required_arm: arm.nullable(), state: z.string().nullable(),
    consumed_at: z.string().nullable(), released_at: z.string().nullable() })).max(100),
  events: z.array(z.object({ ...change, cursor: count, step: count, job_id: id.nullable(), actor: z.string(),
    reason: z.string(), recorded_at: z.string(), detail: z.object({
      duration_ms: count.optional(),
      transitions: z.object({ prepare: cursor, inspect: cursor, return: cursor, complete: cursor }).optional().catch(undefined),
    }) })).max(1000),
}).refine(b => b.events.length === b.cursor && b.events.every((e, i) => e.cursor === i + 1))

export const message = z.discriminatedUnion('type', [
  z.object({ type: z.literal('identity'), user: identity }),
  z.object({ type: z.literal('snapshot'), data: board }),
  z.object({ type: z.literal('heartbeat'), ...site, cursor }),
  z.object({ type: z.literal('receipt'), key: id, receipt: z.object({ ...change, cursor }) }),
  z.object({ type: z.literal('error'), status: z.int() }),
])
export type Command = z.infer<typeof command>
export type Board = z.infer<typeof board>
export type User = z.infer<typeof identity>

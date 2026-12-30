import { z } from 'zod'
import { fleetFrame, robots } from './fleetProtocol.ts'
import { identity, login } from './simProtocol.ts'

const scenario = z.enum(['office_delivery', 'office_patrol'])
const version = z.int().positive()
const state = z.enum(['queued', 'dispatching', 'accepted', 'executing', 'cancel_pending', 'cancelled',
  'failed', 'rejected', 'unresolved', 'held', 'aborted', 'succeeded'])
const receipt = z.object({ mission_id: z.uuid(), version, state })
const mission = receipt.extend({ scenario_id: scenario, robot: z.enum(robots).nullable(),
  booking_id: z.string().max(128).nullable(), request_id: z.string().max(128).nullable() })
export const officeView = z.object({
  run_id: z.uuid(), mission: mission.nullable(), observation_error: z.boolean(), fresh: z.boolean(),
  events: z.array(z.object({ version, state, reason: z.string().max(128) })).max(100),
  frame: fleetFrame.nullable(),
}).refine(o => !o.frame || o.frame.run_id === o.run_id.replaceAll('-', ''))
export type DispatchView = z.infer<typeof officeView>
const op = { key: z.uuid(), mission: z.uuid(), version }
export const controlPacket = z.discriminatedUnion('type', [
  login,
  z.strictObject({ type: z.literal('register'), key: z.uuid(), scenario_id: scenario, run_id: z.uuid() }),
  z.strictObject({ type: z.literal('cancel'), ...op }),
  z.strictObject({ type: z.literal('resolve'), ...op, reason: z.enum(['shutdown_verified', 'outcome_unknown']) }),
])
export const reply = z.discriminatedUnion('type', [
  z.object({ type: z.literal('identity'), user: identity }),
  z.object({ type: z.literal('receipt'), key: z.uuid(), receipt }),
  z.object({ type: z.literal('error'), status: z.int() }),
])

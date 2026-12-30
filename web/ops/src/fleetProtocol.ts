import { z } from 'zod'

export const robots = ['tinyRobot1', 'tinyRobot2'] as const
export const doors = ['coe_door', 'hardware_door', 'main_door'] as const
export type Robot = typeof robots[number]
export type Door = typeof doors[number]
const robot = z.enum(robots)
const door = z.enum(doors)
const n = z.int().nonnegative()
const coord = z.number().min(-100).max(100)
const point = z.tuple([coord, coord])
const step = { at: n, seq: n }
const event = { ...step, id: n }
const mission = z.enum(['delivery', 'patrol'])
const transition = z.discriminatedUnion('type', [
  z.object({ ...event, type: z.literal('door'), door, mode: z.int().min(0).max(2) }),
  z.object({ ...event, type: z.literal('session'), door, owners: z.array(robot) }),
  z.object({ ...event, type: z.enum(['requested', 'dispatched']), mission }),
  z.object({ ...event, type: z.literal('accepted'), mission, booking: z.string().max(128) }),
  z.object({ ...event, type: z.enum(['queued', 'underway', 'standby', 'completed', 'canceled', 'failed']), mission, robot }),
])
const sample = z.object({ ...step, stamp: n, pose: z.tuple([coord, coord, coord]) })
const plan = z.object({ ...step, robot, plan_id: n, itinerary_version: n,
  paths: z.array(z.array(z.tuple([n, coord, coord]))) })
const recording = z.object({
  graph: z.object({
    vertices: z.array(z.object({ point, name: z.string().max(80) })).min(1),
    lanes: z.array(z.tuple([n, n])),
    doors: z.record(door, z.tuple([point, point])),
  }).refine(g => g.lanes.every(([a, b]) => a < b && b < g.vertices.length)),
  duration: n.positive(), dropped: n,
  poses: z.record(robot, z.array(sample).nonempty()), plans: z.array(plan), events: z.array(transition),
}).refine(r => [r.plans, r.events, ...Object.values(r.poses)].every(rows =>
  rows.every((row, i) => row.at <= r.duration && (!i || rows[i - 1].at <= row.at))) &&
  robots.every(id => r.poses[id].every((p, i, ps) => !i || p.stamp > ps[i - 1].stamp)))
const id = z.string().regex(/^[a-f0-9]{32}$/)
export const fleetFrame = z.object({
  instance: id, run_id: id, map_hash: z.string().regex(/^[a-f0-9]{64}$/),
  at: n, event_cursor: n, pose_seq: z.record(robot, n), recording: recording.optional(),
})
export type Recording = z.infer<typeof recording>
export type FleetEvent = z.infer<typeof transition>
export type Frame = z.infer<typeof fleetFrame>
export type Snapshot = Frame & { recording: Recording }

// A tick can advance one generation only. New generations must bring their own graph and history.
function latest(items: { at: number, seq: number }[], at: number) {
  let low = 0, high = items.length
  while (low < high) {
    const mid = Math.floor((low + high) / 2)
    if (items[mid].at <= at) low = mid + 1
    else high = mid
  }
  return items[low - 1]?.seq ?? 0
}

export function advance(last: Snapshot | undefined, next: Frame): Snapshot {
  const same = last?.instance === next.instance
  const data = next.recording ?? (same ? last.recording : undefined)
  if (!data || next.at > data.duration) throw Error('기록 누락')
  if (same) {
    if (last.run_id !== next.run_id || last.map_hash !== next.map_hash) throw Error('실행 불일치')
    if (next.at < last.at || next.event_cursor < last.event_cursor ||
        robots.some(r => next.pose_seq[r] < last.pose_seq[r])) throw Error('수신 순번 역행')
  }
  if (latest(data.events, next.at) !== next.event_cursor ||
      robots.some(r => latest(data.poses[r], next.at) !== next.pose_seq[r])) throw Error('시계 불일치')
  return { ...next, recording: data }
}

export function position(data: Recording, robot: Robot, at: number, through = Infinity) {
  const samples = data.poses[robot].filter(p => p.at <= at && p.seq <= through)
  const last = samples.at(-1)
  const age = last && Math.max(0, at - last.stamp)
  const trails: number[][][] = []
  for (const [i, p] of samples.entries()) {
    if (!i || p.stamp - samples[i - 1].stamp > 2000 || p.at - samples[i - 1].at > 2000) trails.push([])
    trails.at(-1)!.push(p.pose)
  }
  const plan = data.plans.filter(p => p.robot === robot && p.at <= at && p.seq <= through).at(-1)
  return { last, age, stale: age === undefined || age > 2000, trails, plan }
}

export function missionAt(events: FleetEvent[], name: 'delivery' | 'patrol', at: number) {
  const rows = events.filter(e => 'mission' in e && e.mission === name && e.at <= at)
  const assigned = rows.filter(e => 'robot' in e).at(-1)
  const receipt = rows.find(e => e.type === 'accepted')
  return {
    // Dispatcher confirmations may arrive after the WebSocket execution report.
    status: assigned?.type ?? receipt?.type ?? rows[0]?.type,
    robot: assigned && 'robot' in assigned ? assigned.robot : undefined,
    booking: receipt?.booking,
  }
}

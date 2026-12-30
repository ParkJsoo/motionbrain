import { z } from 'zod'

export const stages = ['observe_0', 'observe_1', 'close', 'lift', 'retain', 'transfer', 'lower', 'release', 'withdraw'] as const
export const stepNames = ['관측 1', '관측 2', '닫기', '들기', '보유', '이송', '내리기', '해제', '이격']
export const outcomes = {
  sorted: '분류 완료', held: '닫기 보류', empty_grip: '빈 집게', dropped: '낙하', short_hold: '보유 미달',
  unsupported_release: '지지 미확인', release_failed: '해제 실패', withdrawal_failed: '이격 미달',
  unstable: '안착 미확인', wrong_bin: '오분류', escaped: '구역 이탈', arm_collision: '충돌',
  unexpected_contact: '예상 밖 접촉', peer_in_zone: '동시 진입', joint_limit_or_coupling: '관절 이상', unknown: '판정 불가',
}
const hash = z.string().regex(/^[0-9a-f]{64}$/)
const jpeg = z.string().max(180000).regex(/^\/9j\/[A-Za-z0-9+/]+={0,2}$/)
const bin = z.enum(['west', 'east'])
const time = z.number().positive()
const frame = z.object({ stage: z.enum(stages), at: time, side: jpeg, near: jpeg, cell: jpeg,
  xyz: z.tuple([z.number(), z.number(), z.number()]), bottom: z.number(),
  contacts: z.array(z.string().max(96)).max(32), errorMm: z.number().nonnegative().nullish() })
const trial = z.object({
  outcome: z.enum(Object.keys(outcomes) as (keyof typeof outcomes)[]), executed: z.boolean(),
  collisions: z.array(z.tuple([z.string(), z.string()])), trace: hash,
  landed: bin.nullable().optional(), released: z.boolean().optional(), withdrawn: z.boolean().optional(),
  lifted: z.boolean().optional(), dropped: z.boolean().optional(),
  decisions: z.array(z.object({ at: time, images: z.tuple([hash, hash]), action: z.string().max(64),
    reason: z.string().max(96), detail: z.string().max(256).optional() })).max(2),
  frames: z.array(frame).max(9),
  metrics: z.object({ longestObservedHoldSeconds: z.number().nonnegative(), sampledHoldSatisfied: z.boolean(),
    maximumBottomRiseMeters: z.number(), controlEligible: z.literal(false) }).optional(),
})
const counts = z.object({
  attempts: z.literal(10), executed: z.int().nonnegative(), interventions: z.literal(0), collisions: z.int().nonnegative(),
  outcomes: z.record(z.string(), z.int().positive()),
})
const report = z.object({
  stats: z.object({ rule: counts, fixed: counts.optional() }),
  schema: z.literal('motionbrain.sorting.v1'), simulation: z.literal(true), engine: z.string().max(64),
  valid: z.boolean(), policy: hash.nullable(), urdf: hash, scene: hash,
  cases: z.array(z.object({ seed: z.int(), arm: z.enum(['arm_a','arm_b']), destination: bin,
    offset: z.tuple([z.number(), z.number()]), occluded: z.enum(['side','near']).nullable() })).length(10),
  rows: z.array(z.object({ comparable: z.boolean(), results: z.object({ rule: trial, fixed: trial.optional() }) })).length(10),
})
export type Report = z.infer<typeof report>
export type Trial = z.infer<typeof trial>

function check(condition: unknown) {
  if (!condition) throw Error('분류 기록 불일치')
}

export function parseSorting(raw: unknown): Report {
  const result = report.parse(raw)
  const complete = result.rows.every(row => row.comparable &&
    Object.values(row.results).every(t => t.outcome !== 'unknown'))
  check(result.valid === complete)
  for (const method of ['rule','fixed'] as const) {
    const totals = result.stats[method]
    if (method === 'fixed' && !result.policy) { check(!totals); continue }
    if (!totals) throw Error('집계 누락')
    const group = result.rows.map(row => row.results[method])
    const traces = new Set<string>()
    const histogram = new Map<string, number>()
    for (const t of group) {
      if (!t) throw Error('평가 누락')
      if (t.outcome !== 'unknown') {
        check(!traces.has(t.trace))
        traces.add(t.trace)
      }
      histogram.set(t.outcome, (histogram.get(t.outcome) ?? 0)+1)
    }
    check(totals.executed === group.filter(t => t?.executed).length &&
      totals.collisions === group.filter(t => t?.collisions.length).length &&
      histogram.size === Object.keys(totals.outcomes).length &&
      [...histogram].every(([o,n]) => totals.outcomes[o] === n))
  }
  result.rows.forEach(({ comparable, results: { rule, fixed } }, i) => {
    const item = result.cases[i]
    check(item.seed === i + 8100 && !!fixed === !!result.policy &&
      item.arm === (i%2 ? 'arm_b' : 'arm_a') && item.destination === (i%4<2 ? 'west' : 'east') &&
      item.occluded === (i === 8 ? 'side' : i === 9 ? 'near' : null))
    check(comparable === (!fixed || (rule.decisions.length === 2 && fixed.decisions.length === 2 &&
      rule.decisions.every((d,j) => d.at === fixed.decisions[j].at && d.images.join() === fixed.decisions[j].images.join()))))
    if (fixed && comparable) {
      check(rule.frames.slice(0,2).every((frame,j) => frame.side === fixed.frames[j]?.side &&
        frame.near === fixed.frames[j]?.near))
    }
    for (const t of fixed ? [rule, fixed] : [rule]) {
      check(t.frames.every((f,j) => f.stage === stages[j] && (!j || t.frames[j-1].at < f.at)))
      check(t.decisions.every((d,j) => d.at === t.frames[j]?.at))
      if (t.outcome === 'unknown') continue
      check(t.metrics && t.executed === (t.decisions.length === 2 && t.decisions.every(d => d.action === 'gripper/close')))
      const metrics = t.metrics!
      check(metrics.sampledHoldSatisfied === (metrics.longestObservedHoldSeconds >= 3) &&
        t.frames.every(f => f.bottom-.025 <= metrics.maximumBottomRiseMeters+1e-8))
      if (t.frames.length >= 2) check(item.offset.every((v,j) => Math.abs(t.frames[0].xyz[j]-v) < .0001))
      if (['arm_collision','unexpected_contact'].includes(t.outcome)) check(t.collisions.length > 0)
      if (t.outcome === 'empty_grip') check(t.executed && !t.lifted && !metrics.sampledHoldSatisfied)
      if (t.outcome === 'held') check(!t.executed && t.decisions.length === 2 && t.frames.length === 2)
      if (t.outcome === 'sorted') {
        const end = t.frames[8]
        const x = item.destination === 'west' ? -.12 : .12
        // The report omits orientation. Even the smallest possible half-extent is 10 mm.
        const clearance = .045 - .010 + 1e-9
        check(end && Math.abs(end.xyz[0]-x) <= clearance && Math.abs(end.xyz[1]) <= clearance &&
          Math.abs(end.bottom-.025) <= .002)
        const jaws = ['gripper_jaw_link', 'gripper_opposing_jaw_link'].map(link =>
          [0, 2].map(n => item.arm + '/' + link + '_visual_' + n))
        for (const { stage, contacts } of t.frames.slice(3, 7)) {
          check(jaws.every(parts => parts.some(name => contacts.includes(name))))
          if (stage === 'lower') check(contacts.includes(item.destination))
          check(contacts.every(name => jaws.some(parts => parts.includes(name)) ||
            (stage === 'lower' && (name === item.destination || name.startsWith(item.destination + '_wall_')))))
        }
        check(t.executed && t.frames.length === 9 && t.lifted && t.released && t.withdrawn && !t.dropped &&
          t.collisions.length === 0 && t.landed === item.destination && t.metrics?.sampledHoldSatisfied &&
          t.metrics.maximumBottomRiseMeters >= .01 && t.metrics.longestObservedHoldSeconds >= 3 && t.frames[8].contacts.join() === item.destination)
      }
    }
  })
  return result
}

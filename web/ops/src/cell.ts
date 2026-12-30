import { z } from 'zod'

export const phases = ['ready', 'prepare', 'inspect_a', 'return_a', 'inspect_b', 'return_b', 'complete', 'held'] as const
export type Phase = typeof phases[number]
export const labels: Record<Phase, string> = {
  ready: '초기 자세 확인', prepare: '두 팔 동시 준비', inspect_a: 'A 검사 자세 진입',
  return_a: 'A 복귀', inspect_b: 'B 검사 자세 진입', return_b: 'B 복귀', complete: '복귀 확인 · 설비 반납', held: 'A 관측 만료 · 보류',
}
export const owners = [null, null, 'arm_a', 'arm_a', 'arm_b', 'arm_b', null, 'arm_a'] as const
export const targets = [[0, 0], [.28, -.28], [.68, -.28], [0, -.28], [0, -.68], [0, 0], [0, 0], [.68, -.28]]
export type Point = { at: number, phase: Phase, angles: number[], age: number[] }
export type Trace = { name: string, points: Point[] }

const time = z.int().nonnegative()
const sample = z.strictObject({ stamp: time, q: z.array(z.number().min(-3.15).max(3.15)).length(5) })
const arm = z.enum(['arm_a', 'arm_b'])
const frame = z.strictObject({
  at: time, phase: z.enum(phases), owner: arm.nullable(),
  commands: z.strictObject({ arm_a: z.number().optional(), arm_b: z.number().optional() }),
  samples: z.strictObject({ arm_a: sample, arm_b: sample }),
})
const report = z.strictObject({
  schema: z.literal('motionbrain.cell.v1'), simulation: z.literal(true),
  run: z.string().regex(/^[a-f0-9]{32}$/), model: z.string().regex(/^[a-f0-9]{64}$/),
  mode: z.enum(['normal', 'drop-a']), reason: z.literal('stale_arm_a').nullable(),
  dropped: time, frames: z.array(frame).min(4).max(2000),
})

function check(valid: boolean) {
  if (!valid) throw Error('작업장 기록 불일치')
}

// Validate the recorded sequence before displaying it. A local file is not a trusted control input.
export function readCell(raw: unknown): Trace {
  const { mode, frames, reason, dropped, run } = report.parse(raw)
  const loss = mode === 'drop-a'
  check(loss ? reason === 'stale_arm_a' && dropped > 0 : reason === null && dropped === 0)
  let stage = 0, since = frames[0].at, overlap = false, stable: number | undefined
  // Recompute transitions from the full observations, matching tools/arm_cell/cycle.py.
  const points = frames.map((row, i) => {
    const prev = frames[i - 1]
    if (prev) check(row.at - prev.at >= 20 && row.at - prev.at <= 120)
    check(row.at - since < 5000)
    const angles = [], age = [], stamps = []
    let settled = !!prev, parallel = !!prev && stage === 1
    const from = stage
    const oldStamps = prev ? arm.options.map(a => prev.samples[a].stamp) : []
    for (const [index, id] of arm.options.entries()) {
      const { stamp, q } = row.samples[id]
      const elapsed = row.at - stamp
      const old = prev?.samples[id]
      check(elapsed >= -20)
      if (old) {
        check(stamp >= old.stamp && stamp - old.stamp <= 120)
        if (stamp === old.stamp) check(q.every((v, j) => v === old.q[j]))
        if (loss && stage === 2 && index === 0) check(stamp === old.stamp)
        const delta = q[0] - old.q[0]
        parallel &&= delta * targets[stage][index] > 0 && Math.abs(delta) >= .001
        settled &&= stamp > old.stamp && q.every((v, j) => Math.abs(v - old.q[j]) < .002)
      }
      const goal = [targets[stage][index], .55, -.85, .30, .15]
      if (owners[stage] && owners[stage] !== id) check(q.every((v, j) => Math.abs(v - goal[j]) <= .025))
      settled &&= q.every((v, j) => Math.abs(v - goal[j]) <= .012)
      angles.push(q[0])
      age.push(elapsed)
      stamps.push(stamp)
    }
    if (age.some(a => a > 120)) {
      check(loss && stage === 2 && age[0] > 120 && age[1] >= 0 && age[1] <= 40 && stamps[1] > since)
      stage = 7
    } else {
      const earliest = Math.min(...stamps)
      overlap ||= parallel && Math.min(...oldStamps) >= since && Math.max(...oldStamps) < earliest
      if (!settled || earliest <= since) stable = undefined
      else {
        stable ??= Math.max(...stamps)
        if (earliest - stable >= 120) {
          if (stage === 1) check(overlap)
          stable = undefined
          since = row.at
          stage++
        }
      }
    }
    check(row.phase === phases[stage] && row.owner === owners[stage])
    if (stage >= 6) check(i === frames.length - 1)
    for (const [index, id] of arm.options.entries()) {
      const target = targets[stage][index]
      const issued = stage < 6 && target !== targets[from][index]
      check(row.commands[id] === (issued ? target : undefined))
    }
    return { at: row.at, phase: row.phase, angles, age }
  })
  check(stage === (loss ? 7 : 6))
  return { name: '로컬 기록 · ' + run.slice(0, 8), points }
}

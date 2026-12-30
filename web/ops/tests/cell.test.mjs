import assert from 'node:assert/strict'
import { test } from 'node:test'
import { readCell, phases, owners, targets } from '../src/cell.ts'

function fixture(loss = false) {
  const frames = []
  let stage = 0
  function tick(a, b, next = stage) {
    const at = 20 * (1 + frames.length)
    const sample = angle => ({ stamp: at, q: [angle, .55, -.85, .3, .15] })
    const commands = {}
    for (const [i, arm] of ['arm_a', 'arm_b'].entries()) {
      if (next < 6 && targets[stage][i] !== targets[next][i]) commands[arm] = targets[next][i]
    }
    const samples = { arm_a: sample(a), arm_b: sample(b) }
    if (loss && stage === 2) samples.arm_a = frames.at(-1).samples.arm_a
    frames.push({ at, samples, phase: phases[next], owner: owners[next], commands })
    stage = next
  }
  for (let i = 0; i < (loss ? 2 : 6); i++) {
    for (let j = 0; j < 8; j++) tick(...targets[i], j === 7 ? i + 1 : i)
  }
  if (loss) for (let j = 0; j < 7; j++) tick(.28, -.28, j === 6 ? 7 : 2)
  return { schema: 'motionbrain.cell.v1', simulation: true, run: 'a'.repeat(32), model: 'b'.repeat(64),
    dropped: loss ? 15 : 0, mode: loss ? 'drop-a' : 'normal', reason: loss ? 'stale_arm_a' : null, frames }
}

test('정착 시간, 동시 준비와 대기 자세 근거가 없는 완료 기록을 거부한다', () => {
  const data = fixture()
  assert.equal(readCell(data).points.at(-1).phase, 'complete')
  const fast = data.frames.filter((r, i) => !i || r.phase !== data.frames[i - 1].phase)
  for (const [i, r] of fast.entries()) r.samples.arm_a.stamp = r.samples.arm_b.stamp = r.at = i * 20 + 4
  assert.throws(() => readCell({ ...data, frames: fast }))
  const serial = fixture()
  serial.frames[8].samples.arm_b.q[0] = 0
  assert.throws(() => readCell(serial))
  const moved = fixture()
  moved.frames[18].samples.arm_b.q[1] = .7
  assert.throws(() => readCell(moved))
})

test('관측 단절에는 첫 팔 점유 유지와 다른 팔의 새 관측이 필요하다', () => {
  const data = fixture(true)
  assert.equal(readCell(data).points.at(-1).phase, 'held')
  for (const mutate of [
    r => { r.owner = 'arm_b' },
    r => { r.commands.arm_b = -.68 },
    r => { r.samples.arm_b.q[0] = -.5 },
    r => { r.samples.arm_b.stamp -= 100 },
    r => { r.at += 180 },
  ]) {
    const broken = fixture(true)
    mutate(broken.frames.at(-1))
    assert.throws(() => readCell(broken))
  }
  const stale = fixture(true)
  const rows = stale.frames.slice(-6)
  for (const row of rows) row.samples.arm_b.stamp = rows[0].at
  assert.throws(() => readCell(stale))
})

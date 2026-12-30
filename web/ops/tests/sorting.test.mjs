import assert from 'node:assert/strict'
import { test } from 'node:test'
import { parseSorting } from '../src/sortingProtocol.ts'

const hash = 'b'.repeat(64)
function held(i) {
  const pair = [.40, .44]
  return { executed:false, outcome:'held', collisions:[], trace:i.toString().padStart(64,'0'),
    decisions: pair.map(at => ({ at, action:'hold', images:[hash,hash], reason:'side_uncertain' })),
    frames: pair.map((at,i) => ({ stage:'observe_'+i, at, near:'/9j/AA==', side:'/9j/AA==', cell:'/9j/AA==',
      xyz:[0,0,.057], bottom:.025, contacts:['supply'] })),
    metrics: { longestObservedHoldSeconds:0, sampledHoldSatisfied:false, maximumBottomRiseMeters:0, controlEligible:false } }
}
function report() {
  const cases = Array.from({length:10}, (_,i) => ({ seed:8100+i, arm:i%2 ? 'arm_b' : 'arm_a',
    destination:i%4<2 ? 'west' : 'east', offset:[0,0], occluded:i===8 ? 'side' : i===9 ? 'near' : null }))
  const counts = () => ({ attempts:10, executed:0, collisions:0, interventions:0, outcomes:{held:10} })
  return { stats:{rule:counts(),fixed:counts()}, schema:'motionbrain.sorting.v1', simulation:true, engine:'MuJoCo', valid:true,
    policy:hash, scene:hash, urdf:hash, cases, rows:cases.map((_,i) => ({comparable:true,results:{rule:held(i), fixed:held(i)}})) }
}

test('분류 파일은 10개 배치, 두 판정 시점과 입력 쌍을 대조한다', () => {
  const source = report()
  assert.equal(parseSorting(source).rows.length, 10)
  for (const edit of [
    r => { r.rows[7] = r.rows[3] }, r => { r.stats.rule.executed = 5 },
    r => r.rows.pop(), r => { r.cases[0].arm = 'arm_b' },
    r => { r.rows[0].results.rule.frames[1].side = '/9j/BB==' },
    r => { r.rows[0].results.fixed.decisions[1].images[0] = 'a'.repeat(64) },
    r => { r.rows[0].results.fixed.decisions[0].at = 2 },
    r => { r.rows[0].results.rule.outcome = 'sorted' },
    r => { r.rows[1].results.fixed.frames[0].near = 'https://example.com' },
    r => { r.rows[2].results.rule.executed = true },
  ]) {
    const copy = structuredClone(source)
    edit(copy)
    assert.throws(() => parseSorting(copy))
  }
})

test('규칙 단독 실행과 입력 불일치, 판정 불가를 구분한다', () => {
  const source = report()
  source.stats.fixed.outcomes = {held:9, unknown:1}
  source.valid = false
  source.rows[0].comparable = false
  source.rows[0].results.fixed.decisions = []
  source.rows[0].results.fixed.outcome = 'unknown'
  assert.equal(parseSorting(source).valid, false)
  for (const row of source.rows) {
    row.comparable = true
    delete row.results.fixed
  }
  source.valid = true
  source.policy = null
  delete source.stats.fixed
  assert.equal(parseSorting(source).policy, null)
})

test('분류 완료는 보유·안착 접촉과 물체 최소 폭에 맞아야 한다', () => {
  const source = report()
  const t = source.rows[0].results.rule
  Object.assign(source.stats.rule, { executed:1, outcomes:{held:9, sorted:1} })
  Object.assign(t, { executed:true, outcome:'sorted', lifted:true, released:true, withdrawn:true,
    dropped:false, landed:'west', metrics:{ ...t.metrics, sampledHoldSatisfied:true,
      longestObservedHoldSeconds:4, maximumBottomRiseMeters:.055 } })
  for (const decision of t.decisions) decision.action = 'gripper/close'
  const jaws = ['arm_a/gripper_jaw_link_visual_2','arm_a/gripper_opposing_jaw_link_visual_2']
  for (const stage of ['close','lift','retain','transfer','lower','release','withdraw']) {
    const inAir = ['lift','retain','transfer'].includes(stage)
    const destination = !['close','lift','retain'].includes(stage)
    const contacts = ['release','withdraw'].includes(stage) ? [] : [...jaws]
    if (!inAir) contacts.push(destination ? 'west' : 'supply')
    const bottom = inAir ? .078 : .025
    t.frames.push({ ...t.frames[0], stage, at:t.frames.length, bottom, contacts,
      xyz:[destination ? -.12 : 0, 0, bottom + .032] })
  }
  assert.equal(parseSorting(source).valid, true)
  for (const change of [
    frames => { frames[6].contacts = [] },
    frames => { frames[6].contacts = jaws },
    frames => { frames[6].contacts = [jaws[0],'west'] },
    frames => { frames[6].contacts = [...jaws,'east'] },
    frames => { frames[4].contacts.push('supply') },
    frames => { frames[3].contacts.push('arm_b/gripper_jaw_link_visual_2') },
    frames => { frames[8].xyz[0] = -.080 },
    frames => { frames[8].xyz[1] = -.040 },
  ]) {
    const copy = structuredClone(source)
    change(copy.rows[0].results.rule.frames)
    assert.throws(() => parseSorting(copy))
  }
})

import { test } from 'node:test'
import assert from 'node:assert/strict'
import { parseObservations, reasons } from '../src/observations.ts'

function frame(id, earliestMs, latestMs) {
  return { frameId: id, image: 'data:image/jpeg;base64,/9j/2Q==', earliestMs, latestMs }
}
function sample() {
  return {
    side: frame('external', -150, -149), near: frame('near', -260, -40),
    checkedMs: 0, fresh: true, ambiguous: true,
    detection: { sourceFrameId: 'external', detectionSourceFrameId: 'external',
      stale: false, displayHeld: false, box: [0.2, 0.1, 0.6, 0.8] },
  }
}
const parse = (...pairs) => parseObservations({ schema: 'motionbrain.ops.observe.v1', pairs })

test('촬영 구간의 최솟값과 최댓값으로 검사 시각과 시차를 구분한다', () => {
  const [p] = parse(sample())
  assert.equal(p.ageMs, 260)
  assert.equal(p.skewMs, 220)
  assert.deepEqual(reasons(p), ['집게 턱끝 판독 모호'])
  assert.ok(p.detection)
})

test('시간 경계와 초과, 판독 모호의 동시 발생', () => {
  const data = sample()
  data.near.earliestMs = -690
  assert.equal(parse(data)[0].late, false)
  data.near.earliestMs -= 0.01
  assert.throws(() => parse(data))
  data.fresh = false
  const [p] = parse(data)
  assert.equal(p.detection, null)
  assert.deepEqual(reasons(p), ['관측 시간 초과', '집게 턱끝 판독 모호'])
  data.ambiguous = false
  assert.deepEqual(reasons(parse(data)[0]), ['관측 시간 초과'])
})

test('미확인·만료·별도 프레임·범위 밖 검출 결과를 표시하지 않는다', () => {
  for (const mismatch of [{ stale: undefined }, { stale: true }, { displayHeld: true },
    { sourceFrameId: 'other' }, { detectionSourceFrameId: 'near' },
    { box: [0,0,1.1,1] }, { box: [0,0,0,0] }, { box: [1,1,1,1] }]) {
    const data = sample()
    Object.assign(data.detection, mismatch)
    assert.equal(parse(data)[0].detection, null)
  }
})

test('중복, 역순, 원격 이미지 및 시각 오류를 거부한다', () => {
  const next = sample()
  next.checkedMs = 100
  assert.throws(() => parse(sample(), next))
  next.side.frameId = 'side2'
  next.near.frameId = 'near2'
  assert.equal(parse(sample(), next).length, 2)
  assert.throws(() => parse(next, sample()))
  for (const bad of [{ image: 'https://example.org/camera' }, { latestMs: 42 },
    { earliestMs: NaN }, { earliestMs: -100 }, { frameId: 'near' }]) {
    const data = sample()
    Object.assign(data.side, bad)
    assert.throws(() => parse(data))
  }
})

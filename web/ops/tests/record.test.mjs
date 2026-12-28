import { test } from 'node:test'
import assert from 'node:assert/strict'
import { stages, duration, trials, deficit, stageAt, timestamp } from '../src/record.ts'

test('공개 영상의 단계 경계와 탐색 위치', () => {
  assert.deepEqual(stages.map(s => timestamp(s.at)),
    ['00:00.0','00:01.6','00:08.0','00:11.7','00:18.7','00:21.9','00:25.1'])
  for (const [i, s] of stages.entries()) {
    assert.equal(stageAt(s.at), s)
    if (i) assert.equal(stageAt(s.at - 1/15), stages[i - 1])
  }
  assert.equal(stageAt(16).name, '들기')
  assert.equal(stageAt(duration).name, '후퇴')
})

test('개발 시험과 후퇴 판정의 분모 및 기준', () => {
  assert.equal(trials.length, 5)
  assert.deepEqual(trials.filter(t => t.started).map(t => t.id), [5, 3, 1])
  assert.equal(trials.find(t => t.id === 5).result, '실패')
  assert.equal(deficit, '1.67')
})

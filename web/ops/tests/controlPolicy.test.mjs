import assert from 'node:assert/strict'
import { test } from 'node:test'
import { canInterrupt, isFreshTicket, requiresLiveVideo } from '../server/domain/control.ts'
import { observations } from '../server/application/observations.mjs'

test('STOP만 진행 중인 DISARM을 대체하며 같은 정지를 반복하지 않는다', () => {
  assert.equal(canInterrupt('ending', 'disarm', 'stop'), true)
  assert.equal(canInterrupt('ending', 'stop', 'stop'), false)
  assert.equal(canInterrupt('ending', 'stop', 'disarm'), false)
  assert.equal(canInterrupt('failed', undefined, 'stop'), false)
})

test('조작 확인 기한과 영상 필수 단계', () => {
  assert.equal(isFreshTicket(1, 350), true)
  assert.equal(isFreshTicket(1, 351), false)
  assert.equal(isFreshTicket(1, 0), false)
  assert.equal(requiresLiveVideo('lighting', false), false)
  assert.equal(requiresLiveVideo('lighting', true), true)
  for (const phase of ['arming', 'armed', 'pressing', 'running', 'releasing']) {
    assert.equal(requiresLiveVideo(phase, false), true)
  }
})

test('구독 종료 후 도착한 관측은 다음 구독의 현재값이 되지 않는다', async () => {
  const { promise, resolve } = Promise.withResolvers()
  const state = observations({ monitor: () => promise, cancelReads() {} }, {})
  const pending = state.poll()
  state.pause()
  resolve({ state: 'IDLE' })
  await pending
  assert.equal(state.snapshot().sample, null)
  assert.equal(state.samples.length, 0)
})

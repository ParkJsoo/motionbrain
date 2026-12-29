import { test } from 'node:test'
import assert from 'node:assert/strict'
import { setTimeout as delay } from 'node:timers/promises'
import { JSDOM } from 'jsdom'
import { build } from 'vite'

test('기록 조회, 알림 확인, 파일 교체 및 읽기 오류 처리 중 장치 요청이 없다', async t => {
  const result = await build({
    logLevel: 'error',
    build: { write: false, modulePreload: false },
  })
  const entry = result.output.find(item => item.isEntry)
  const dom = new JSDOM('<div id="root"></div>', {
    url: 'https://example.invalid/#monitor', runScripts: 'outside-only',
  })
  t.after(() => dom.window.close())
  const { window } = dom
  const { document } = window
  const requests = []
  window.fetch = window.WebSocket = window.XMLHttpRequest = function () { requests.push('request') }
  window.eval(entry.code)
  const text = () => document.body.textContent
  async function expect(pattern) {
    for (let i = 0; i < 50 && !pattern.test(text()); i++) await delay(10)
    assert.match(text(), pattern)
  }
  function click(label) {
    const button = Array.from(document.querySelectorAll('button')).find(b => b.textContent === label)
    assert.ok(button, label)
    button.click()
  }
  function load(value) {
    const input = document.querySelector('input[type="file"]')
    const file = { size: 200, text: async () => JSON.stringify(value) }
    Object.defineProperty(input, 'files', { value: [file], configurable: true })
    input.dispatchEvent(new window.Event('change', { bubbles: true }))
  }
  await expect(/5회차/)
  assert.match(text(), /조작권없음/)
  assert.match(document.querySelector('img').src, /motionbrain-preview.gif$/)
  click('알림 확인')
  await expect(/미확인 알림0건/)
  assert.match(text(), /종료 · 실패/)
  const image = 'data:image/jpeg;base64,/9j/2Q=='
  const f = (frameId, earliestMs) => ({ frameId, image, earliestMs, latestMs: 0 })
  load({ schema: 'motionbrain.ops.observe.v1', pairs: [
    { side: f('a', -120), near: f('b', -240), fresh: true, checkedMs: 0, ambiguous: true },
    { side: f('c', -110), near: f('d', -100), fresh: false, checkedMs: 600, ambiguous: false },
  ] })
  await expect(/미확인 알림2건/)
  assert.equal(document.querySelectorAll('.cameraFrame img').length, 2)
  assert.match(text(), /집게 턱끝 판독 모호/)
  click('관측 2 보기')
  await expect(/710 ms/)
  assert.match(text(), /관측 시간 초과/)
  document.querySelector('.cameraFrame img').dispatchEvent(new window.Event('error'))
  await expect(/두 프레임과 검출 표시를 숨겼습니다/)
  load({})
  await expect(/관측 기록 1~32쌍/)
  assert.equal(document.querySelectorAll('img').length, 0)
  click('공개 기록으로 돌아가기')
  await expect(/미확인 알림1건/)
  assert.deepEqual(requests, [])
})

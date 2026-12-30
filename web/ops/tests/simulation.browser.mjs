import assert from 'node:assert/strict'
import { once } from 'node:events'
import { test } from 'node:test'
import { chromium } from 'playwright-core'
import { gateway } from '../gateway.mjs'

const button = (page, name) => page.getByRole('button', { name, exact: true })
const click = (page, name) => button(page, name).click()
const metric = (page, text) => page.locator('.metrics').getByText(text, { exact: true }).waitFor()
const count = (page, n) => metric(page, '모의 출력 · 누적 ' + n + '회')

test('두 콘솔의 모의 조작, 중단, 응답 유실과 재접속', { timeout: 40000 }, async t => {
  const relay = gateway({ simulate: true })
  t.after(relay.close)
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const host = '127.0.0.1:' + relay.server.address().port
  const origin = 'http://' + host
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const errors = []
  async function open(width) {
    const page = await browser.newPage({ viewport: { width, height: 900 } })
    page.setDefaultTimeout(5000)
    page.on('pageerror', e => errors.push(e.message))
    page.on('request', r => {
      if (new URL(r.url()).origin !== origin || r.method() !== 'GET' || r.url().includes('/v1/')) errors.push('unexpected HTTP')
    })
    page.on('websocket', sock => {
      if (sock.url() !== 'ws://' + host + '/simulation') errors.push('unexpected WS')
    })
    await page.addInitScript(() => {
      window.moves = 0
      window.WebSocket = class extends WebSocket {
        constructor(...args) {
          super(...args)
          window.peer = this
          this.addEventListener('message', event => {
            if (window.drop && JSON.parse(event.data).confirm) event.stopImmediatePropagation()
          })
        }
        send(data) {
          if (['jog', 'cycle'].includes(JSON.parse(data).action?.kind)) window.moves++
          super.send(data)
        }
      }
    })
    await page.goto(origin + '/#control')
    await page.getByText('모의 조작 열기').click()
    await metric(page, '비어 있음')
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    return page
  }
  const a = await open(1360), b = await open(375)
  await click(a, '수동')
  await metric(b, '콘솔 1')
  assert.ok(await button(b, '현장 수동').isDisabled())
  await click(a, 'ARM')
  await metric(a, 'ARM')
  await metric(b, 'ARM')
  if (process.env.OPS_TEST_IMAGES) {
    for (const [i, page] of [a, b].entries()) await page.screenshot({ path: process.env.OPS_TEST_IMAGES + '/sim' + i + '.png' })
  }
  await button(a, '손목 양의 방향').focus()
  await a.keyboard.down('Enter')
  await a.keyboard.up('Enter')
  await metric(b, 'M2 + ON')
  await click(b, 'STOP')
  await metric(a, 'STOP 잠금')
  await metric(a, 'ARM 유지')
  assert.ok(await button(a, '손목 양의 방향').isDisabled())
  await click(b, 'DISARM')
  await metric(a, 'DISARM')
  await click(a, '조작권 반납')
  await click(b, '자율')
  await click(b, 'ARM')
  await click(b, '1주기 실행')
  await count(a, 2)
  await click(a, '현장 수동 개입 모의')
  await metric(b, 'STOP 잠금')
  await click(b, 'DISARM')
  await click(b, 'ARM')
  await click(b, '1주기 실행')
  await count(a, 5)
  await metric(a, '5축 OFF')
  await click(b, '1주기 실행')
  await count(a, 6)
  await b.evaluate(() => window.peer.close())
  await metric(a, '비어 있음')
  await click(b, '다시 연결')
  await metric(b, '비어 있음')
  await metric(b, 'DISARM')
  await click(a, '현장 수동')
  await click(a, 'ARM')
  await a.evaluate(() => { window.drop = true })
  await click(a, '집게 음의 방향')
  await a.getByText('응답 미확인 · 연결 종료').waitFor()
  await metric(b, '비어 있음')
  await count(b, 6)
  await click(a, '다시 연결')
  await metric(a, '비어 있음')
  assert.equal(await a.evaluate(() => window.moves), 2)
  await click(a, '수동')
  await click(a, 'ARM')
  // B must see A's acquisition before its next empty state can prove release.
  await metric(b, 'ARM')
  await a.getByText('기록 보기', { exact: true }).click()
  await metric(b, '비어 있음')
  await count(b, 6)
  await click(b, '수동')
  await click(b, 'ARM')
  await metric(b, 'ARM')
  await b.evaluate(() => {
    Object.defineProperty(document, 'hidden', { configurable: true, value: true })
    document.dispatchEvent(new Event('visibilitychange'))
    delete document.hidden
    document.dispatchEvent(new Event('visibilitychange'))
  })
  await b.getByText('화면 이탈 · 연결 종료').waitFor()
  await click(b, '다시 연결')
  await metric(b, '비어 있음')
  await count(b, 6)
  assert.deepEqual(errors, [])
})

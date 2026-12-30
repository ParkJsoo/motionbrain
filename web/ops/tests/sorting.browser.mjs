import assert from 'node:assert/strict'
import { once } from 'node:events'
import { readFileSync } from 'node:fs'
import { test } from 'node:test'
import { chromium } from 'playwright-core'
import { gateway } from '../gateway.mjs'
import { parseSorting } from '../src/sortingProtocol.ts'

test('두 영상과 단계별 접촉을 읽고 입력 불일치 시 기존 기록을 유지한다', {
  timeout: 30000, skip: !process.env.SORTING_REPORT,
}, async t => {
  const raw = JSON.parse(readFileSync(process.env.SORTING_REPORT))
  const relay = gateway({ sorting: parseSorting(raw), dist: process.env.SORTING_DIST })
  t.after(relay.close)
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  assert.equal((await fetch(origin+'/sorting-report')).status, 403)
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage({ viewport: { width: 1440, height: 970 } })
  const errors = []
  page.on('request', req => {
    if (req.method() !== 'GET' || new URL(req.url()).origin !== origin) errors.push('unexpected request')
  })
  page.on('pageerror', err => errors.push(err.name))
  page.setDefaultTimeout(5000)
  await page.goto(origin + '/#sorting')
  await page.locator('.sortViewer').waitFor()
  const stats = page.locator('.sortStats button')
  assert.equal(await page.locator('.sortCases button').count(), 10)
  const count = raw.rows.filter(r => r.results.rule.outcome === 'sorted').length
  assert.ok((await stats.first().innerText()).includes(count+' / 10'))
  const check = async width => {
    await page.setViewportSize({width, height: 970})
    await page.waitForFunction(() => [...document.querySelectorAll('.sortImages img')].every(el => el.naturalWidth > 0))
    assert.equal(await page.locator('.sortImages img').count(), 3)
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    if (process.env.SORTING_SCREEN) await page.screenshot({ path: process.env.SORTING_SCREEN+width+'.png', fullPage: true })
  }
  await check(1440)
  await check(375)
  if (count) {
    await page.locator('.sortCases button').nth(raw.rows.findIndex(r => r.results.rule.outcome === 'sorted')).click()
    await page.getByRole('button', { name: '이격', exact: true }).click()
    assert.match(await page.locator('.sortSample').innerText(), /쪽 함/)
  }
  if (raw.policy) {
    await stats.last().click()
    await page.locator('.sortCases button').last().click()
    assert.ok((await page.locator('.sortDetails').innerText()).includes('닫기'))
    const original = structuredClone(raw)
    original.rows[0].results.rule.decisions[0].detail = '__proto__'
    original.rows[0].results.rule.decisions[1].detail = '__proto__'
    await page.locator('.sortView input').setInputFiles({
      name:'report.json', mimeType:'application/json', buffer:Buffer.from(JSON.stringify(original)),
    })
    await page.locator('.sortDetails').getByText('__proto__').waitFor()
    if (count) {
      const broken = structuredClone(raw)
      broken.rows.find(r => r.results.rule.outcome === 'sorted').results.rule.metrics.maximumBottomRiseMeters = 0
      assert.throws(() => parseSorting(broken))
    }
    raw.rows[0].results.fixed.decisions[0].images[0] = 'a'.repeat(64)
    await page.locator('.sortView input').setInputFiles({
      name:'report.json', mimeType:'application/json', buffer:Buffer.from(JSON.stringify(raw)),
    })
    await page.locator('.sortView [role="alert"]').waitFor()
    assert.equal(await page.locator('.sortCases button').count(), 10)
  }
  assert.deepEqual(errors, [])
})

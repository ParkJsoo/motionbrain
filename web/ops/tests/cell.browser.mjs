import assert from 'node:assert/strict'
import { once } from 'node:events'
import { readFileSync } from 'node:fs'
import { test } from 'node:test'
import { chromium } from 'playwright-core'
import { gateway } from '../gateway.mjs'

test('고정 팔 작업장에서 반납과 관측 단절을 구별하고 파일을 로컬에서만 읽는다', { timeout: 25000 }, async t => {
  const relay = gateway({})
  t.after(relay.close)
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage({ viewport: { width: 1440, height: 920 } })
  page.setDefaultTimeout(4000)
  const errors = []
  page.on('pageerror', e => errors.push(e.message))
  page.on('request', r => {
    if (r.method() !== 'GET' || new URL(r.url()).origin !== origin) errors.push('network')
  })
  page.on('websocket', () => errors.push('socket'))
  await page.goto(origin + '/#cell')
  const click = name => page.getByRole('button', { name, exact: true }).click()
  const owner = name => page.getByRole('img', { name: '공용 설비 · ' + name }).waitFor()
  const stage = value => page.locator('[data-phase="' + value + '"]').click()
  const shot = name => process.env.CELL_SCREEN && page.screenshot({ path: process.env.CELL_SCREEN + name + '.png', fullPage: true })
  await owner('A 사용 중')
  await page.getByText('B 대기 1.420초 · A 점유 1.420초 · B 점유 1.420초').waitFor()
  await shot('normal')
  await stage('inspect_b')
  await owner('B 사용 중')
  await stage('complete')
  await owner('사용 가능')
  await click('A 관측 단절')
  await page.getByText('A 점유 미종료 · B 대기 미종료').waitFor()
  await owner('A 점유 유지')
  assert.equal(await page.locator('[data-phase="inspect_b"]').count(), 0)
  await page.getByText('1.564 s 표본 · 시차 122 ms').waitFor()
  await page.getByLabel('모의 시각').press('ArrowLeft')
  await page.getByText('1.504 s 표본 · 시차 62 ms').waitFor()
  await click('처음으로')
  await owner('사용 가능')
  await page.getByLabel('재생 속도').selectOption('1')
  await click('재생')
  await owner('A 점유 유지')
  await page.setViewportSize({ width: 375, height: 840 })
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  await shot('mobile')
  const input = page.locator('.cell input[type=file]')
  await input.setInputFiles({ name: 'report.json', mimeType: 'application/json', buffer: Buffer.from('{}') })
  await page.getByRole('alert').waitFor()
  await owner('A 점유 유지')
  if (process.env.CELL_NORMAL || process.env.CELL_DROP) {
    for (const [path, state] of [[process.env.CELL_NORMAL, '사용 가능'], [process.env.CELL_DROP, 'A 점유 유지']]) {
      const data = JSON.parse(readFileSync(path, 'utf8'))
      await input.setInputFiles(path)
      await page.getByText('로컬 기록 · ' + data.run.slice(0, 8), { exact: false }).waitFor()
      await owner(state)
      assert.equal(await page.getByRole('alert').count(), 0)
      data.frames.at(-1).owner = 'arm_b'
      await input.setInputFiles({ name: 'report.json', mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(data)) })
      await page.getByRole('alert').waitFor()
      await owner(state)
    }
  }
  assert.deepEqual(errors, [])
})

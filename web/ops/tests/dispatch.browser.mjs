// Opt-in full Office test with a fresh disposable ledger and simulated robots.
import assert from 'node:assert/strict'
import { execFileSync, spawn } from 'node:child_process'
import { once } from 'node:events'
import { existsSync, mkdtempSync, readFileSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { test } from 'node:test'
import { chromium } from 'playwright-core'

test('Chrome에서 등록한 배송 한 건을 RMF 예약, 배정, 종료 근거와 대조한다', { timeout: 230000 }, async t => {
  const root = join(mkdtempSync(resolve('../../.local/dispatch-test-')), 'workspace')
  const child = spawn(process.execPath, ['--experimental-strip-types', 'fleet.mjs', '--dispatch', root],
    { env: { ...process.env, FLEET_PORT: '0' }, stdio: ['ignore', 'pipe', 'inherit'] })
  let browser
  t.after(async () => {
    await browser?.close()
    if (child.exitCode === null && !child.signalCode) {
      const closed = once(child, 'exit')
      child.kill('SIGTERM')
      await closed
    }
    if (existsSync(join(root, 'world'))) {
      execFileSync('python3', ['-B', '-c',
        'from services.ops.office_db import OfficeDB; import sys; OfficeDB(sys.argv[1]).compose("down", "-v")',
        root], { cwd: '../..' })
    }
  })
  const url = String((await once(child.stdout, 'data'))[0]).trim()
  assert.match(url, /^http:\/\/127\.0\.0\.1:\d+\/#fleet$/)
  browser = await chromium.launch({ channel: 'chrome', headless: true })
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } })
  page.setDefaultTimeout(10000)
  const errors = []
  page.on('pageerror', e => errors.push(e.name))
  await page.goto(url)
  const token = page.getByLabel('배차 계정 토큰')
  await token.waitFor({ timeout: 60000 })
  const actors = JSON.parse(readFileSync(join(root, 'actors.json'), 'utf8'))
  const button = name => page.getByRole('button', { name, exact: true })
  async function login(role) {
    await token.fill(actors[role].token)
    await button('인증').click()
    await button(role + ' · 로그아웃').waitFor()
  }
  await login('viewer')
  assert.ok(await button('배차 등록').isDisabled())
  await button('viewer · 로그아웃').click()
  await login('operator')
  await button('배차 등록').click()
  const state = name => page.locator('.dispatchForm [data-state="' + name + '"]')
  await state('executing').waitFor({ timeout: 45000 })
  await page.locator('.officeMap').waitFor()
  if (process.env.FLEET_SCREEN) await page.screenshot({ path: process.env.FLEET_SCREEN, fullPage: true })
  await page.reload()
  await state('succeeded').waitFor({ timeout: 140000 })
  const file = name => readFileSync(join(root, 'simulation', name), 'utf8')
  const result = JSON.parse(file('result.json'))
  assert.equal(result.shutdown.clean_exits.length, 10)
  assert.equal(result.tasks.length, 1)
  const [task] = result.tasks
  assert.equal(task.verified, true)
  const details = await page.locator('.dispatchBox').innerText()
  assert.ok([task.booking_id, task.robot, task.request_id].every(s => s && details.includes(s)))
  const rows = file('events.jsonl').trim().split('\n').map(s => JSON.parse(s))
  assert.deepEqual(rows.filter(r => r.type === 'published').map(r => r.data.request_id), [task.request_id])
  assert.ok(await token.isVisible())
  const storage = await page.evaluate(() => JSON.stringify([localStorage, sessionStorage, location.href]))
  assert.ok(!storage.includes(actors.operator.token))
  await page.setViewportSize({ width: 375, height: 820 })
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  assert.deepEqual(errors, [])
})

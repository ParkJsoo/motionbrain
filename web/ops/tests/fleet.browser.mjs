// End-to-end check with a local verified Office recording. No control services.
import assert from 'node:assert/strict'
import { spawn } from 'node:child_process'
import { once } from 'node:events'
import { readFileSync } from 'node:fs'
import { join } from 'node:path'
import { test } from 'node:test'
import { chromium } from 'playwright-core'

test('Office 기록 → FastAPI → 공유 중계 → Chrome 탐색과 읽기 전용 재접속', { timeout: 35000 }, async t => {
  const directory = process.env.FLEET_RECORDING
  assert.ok(directory, 'FLEET_RECORDING에 완료된 8A 실행 경로를 지정하세요.')
  const result = JSON.parse(readFileSync(join(directory, 'result.json')))
  const rows = readFileSync(join(directory, 'events.jsonl'), 'utf8').trim().split('\n').map(line => JSON.parse(line))
  const child = spawn(process.execPath, ['--experimental-strip-types', 'fleet.mjs', directory],
    { env: { ...process.env, FLEET_PORT: '0' }, stdio: ['ignore', 'pipe', 'inherit'] })
  let browser
  t.after(async () => {
    await browser?.close()
    if (child.exitCode === null && !child.signalCode) {
      const closed = once(child, 'exit')
      child.kill('SIGTERM')
      await closed
    }
  })
  const url = String((await once(child.stdout, 'data'))[0]).trim()
  assert.match(url, /^http:\/\/127\.0\.0\.1:\d+\/#fleet$/)
  browser = await chromium.launch({ channel: 'chrome', headless: true })
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } })
  page.setDefaultTimeout(8000)
  const errors = [], writes = [], endpoints = []
  page.on('pageerror', e => errors.push(e.message))
  page.on('request', req => { if (req.method() !== 'GET') writes.push(req.url()) })
  page.on('websocket', socket => {
    endpoints.push(new URL(socket.url()).pathname)
    socket.on('framesent', () => writes.push(socket.url()))
  })
  await page.addInitScript(() => {
    const Native = window.WebSocket
    window.WebSocket = class extends Native {
      constructor(...args) { super(...args); window.testSocket = this }
    }
  })
  await page.goto(url)
  await page.getByText('기록 연결됨').waitFor()
  await page.waitForFunction(() => Number(document.querySelector('.fleetTransport input').value) > 0)
  const events = page.locator('.fleetEvents')
  const delivery = page.locator('.fleetMission').first()
  await events.getByText('배송 · 배차 요청').click()
  assert.match(await delivery.innerText(), /접수 대기/)
  assert.ok(!(await delivery.innerText()).includes(result.tasks[0].booking_id))
  await events.getByText('배송 · 플릿 확정').click()
  assert.ok(!/요청 전/.test(await delivery.innerText()))
  if (result.tasks[0].observed_sim_ns.executing < result.tasks[0].observed_sim_ns.dispatched) {
    assert.match(await delivery.innerText(), /수행 중/)
  }
  assert.ok((await delivery.innerText()).includes(result.tasks[0].robot))
  await events.getByText('장비실 문 · 열림').first().click()
  assert.match(await page.locator('.fleetDoor').filter({ hasText: '장비실' }).innerText(), /열림/)
  const gate = rows.find(row => row.type === 'door' && row.data.door_name === 'hardware_door' &&
    row.data.current_mode.value === 2)
  for (const robot of ['tinyRobot1', 'tinyRobot2']) {
    const sample = rows.filter(r => r.type === 'robot' && r.data.name === robot && r.seq <= gate.seq).at(-1)
    const [x, y] = sample.data.pose
    const mark = page.locator('svg.officeMap g').filter({ has: page.locator('title', { hasText: robot }) })
    const transform = await mark.getAttribute('transform')
    const [px, py] = transform.slice(10, -1).split(' ').map(Number)
    assert.ok(Math.abs(px - (34 + (x - 4) * 43)) < .001)
    assert.ok(Math.abs(py - (-y - 1) * 43) < .001)
  }
  const chosen = await page.locator('.fleetMeta time').innerText()
  await page.evaluate(() => window.testSocket.close())
  await page.getByText(/연결 끊김/).waitFor()
  await page.getByText('기록 연결됨').waitFor()
  assert.equal(await page.locator('.fleetMeta time').innerText(), chosen)
  assert.equal(await events.locator('[aria-pressed="true"]').count(), 1)
  // Simulate a peer that stops sending and never acknowledges the close handshake.
  await page.evaluate(() => {
    const old = window.testSocket
    window.releaseOld = old.close.bind(old)
    old.onmessage = null
    old.close = () => {}
  })
  await page.getByText(/연결 끊김/).waitFor()
  await page.getByText('기록 연결됨').waitFor()
  await page.evaluate(() => window.releaseOld())
  assert.equal(await page.locator('.fleetMeta time').innerText(), chosen)
  if (process.env.FLEET_SCREEN) await page.screenshot({ path: process.env.FLEET_SCREEN })
  await page.locator('.fleetRobot').first().focus()
  await page.keyboard.press('Enter')
  assert.equal(await page.locator('.fleetRobot').first().getAttribute('aria-pressed'), 'true')
  await events.getByText(/순찰 · 완료/).click()
  await page.getByText('2 / 2 완료').waitFor()
  for (const task of result.tasks) {
    const details = await page.locator('.fleetMission').nth(result.tasks.indexOf(task)).innerText()
    assert.ok(details.includes(task.robot) && details.includes(task.booking_id))
  }
  await page.setViewportSize({ width: 375, height: 820 })
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  if (process.env.FLEET_SCREEN) await page.screenshot({ path: process.env.FLEET_SCREEN + '.mobile.png', fullPage: true })
  await page.getByRole('button', { name: '처음으로' }).click()
  assert.equal(await page.getByText('미관측', { exact: true }).count(), 5)
  await page.getByRole('button', { name: '재생', exact: true }).click()
  await page.getByLabel('재생 속도').selectOption('16')
  await page.waitForFunction(() => Number(document.querySelector('.fleetTransport input').value) >= 3000)
  await page.getByRole('button', { name: '공유 시계' }).click()
  assert.ok(endpoints.length >= 2 && endpoints.every(path => path === '/fleet'))
  assert.deepEqual(writes, [])
  assert.deepEqual(errors, [])
})

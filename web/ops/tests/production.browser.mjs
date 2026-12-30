import assert from 'node:assert/strict'
import { execFileSync, spawn } from 'node:child_process'
import { once } from 'node:events'
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { test } from 'node:test'
import { chromium } from 'playwright-core'

test('생산 관리 권한, 우선 배정, 재인증 및 작업 복구', { timeout: 180000 }, async t => {
  mkdirSync('../../.local', { recursive: true })
  const root = join(mkdtempSync(resolve('../../.local/production-web-')), 'workspace')
  const child = spawn(process.execPath, ['--experimental-strip-types', 'fleet.mjs', '--production', root],
    { env: { ...process.env, FLEET_PORT: '0' }, stdio: ['ignore', 'pipe', 'pipe'] })
  let browser
  t.after(async () => {
    await browser?.close()
    if (child.exitCode === null && !child.signalCode) {
      const closed = once(child, 'exit')
      child.kill('SIGTERM')
      await closed
    }
    if (existsSync(join(root, 'production'))) {
      execFileSync('python3', ['-B', '-c',
        'from services.ops.production import ProductionDB; import sys; ProductionDB(sys.argv[1]).compose("down", "-v")',
        root], { cwd: '../..' })
    }
  })
  const ready = new Promise((ok, fail) => {
    let log = ''
    child.stderr.on('data', data => {
      log = (log + data).slice(-2048)
      if (log.includes('Application startup complete')) ok()
    })
    child.once('exit', () => fail(Error('생산 서버 기동 실패')))
  })
  const [[address]] = await Promise.all([once(child.stdout, 'data'), ready])
  const url = address.toString().trim()
  assert.match(url, /^http:\/\/127\.0\.0\.1:\d+\/#production$/)
  browser = await chromium.launch({ channel: 'chrome', headless: true })
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } })
  page.setDefaultTimeout(8000)
  const errors = []
  page.on('pageerror', e => errors.push(e.name))
  await page.goto(url)
  const token = page.getByLabel('생산 계정 토큰')
  const actors = JSON.parse(readFileSync(join(root, 'actors.json'), 'utf8'))
  const button = name => page.getByRole('button', { name, exact: true })
  const order = (code, state) => page.locator('[data-code="' + code + '"]' + (state ? '[data-state="' + state + '"]' : ''))
  const login = async (actor, label) => {
    await token.fill(actors[actor].token)
    await button('인증').click()
    await button(label + ' · 로그아웃').waitFor()
  }
  await login('viewer', '조회자')
  assert.ok(await button('주문 등록').isDisabled())
  await button('조회자 · 로그아웃').click()
  await login('operator', '운영자')
  const register = async code => {
    await page.getByLabel('주문 번호').fill(code)
    await button('주문 등록').click()
    await order(code, 'queued').waitFor()
  }
  await register('LOT-01')
  const peer = await browser.newPage()
  await peer.goto(url)
  await peer.getByLabel('생산 계정 토큰').fill(actors.operator.token)
  await peer.getByRole('button', { name: '인증', exact: true }).click()
  await peer.getByLabel('주문 번호').fill('LOT-02')
  await peer.getByLabel('공정 방식').selectOption('paired')
  await peer.getByLabel('우선순위').selectOption('1')
  // An in-progress keystroke must not approve a newer candidate from another tab.
  const next = page.locator('.prodNext')
  await button('공정 시작').focus()
  const original = await button('공정 시작').elementHandle()
  await page.keyboard.down('Space')
  await peer.getByRole('button', { name: '주문 등록' }).click()
  await next.getByText(/LOT-02 · 1공정 → 팔 A/).waitFor()
  await page.keyboard.up('Space')
  assert.equal(await original.evaluate(el => el.isConnected), false)
  await peer.close()
  await order('LOT-01').getByText('취소').click()
  await order('LOT-01', 'cancelled').waitFor()
  if (process.env.CELL_GAZEBO_TEST === '1') {
    await button('공정 시작').click()
    await order('LOT-02', 'running').waitFor()
    assert.ok(await button('점유 해제 대기').isDisabled())
    await page.reload()
    await login('operator', '운영자')
    await next.getByText(/LOT-02 · 2공정 → 팔 B/).waitFor({ timeout: 60000 })
    await button('공정 시작').click()
    await order('LOT-02', 'completed').waitFor({ timeout: 60000 })
    assert.equal(readdirSync(root).filter(n => n.startsWith('operation-')).length, 2)
    assert.equal(await page.locator('.prodOrder small').filter({ hasText: '복귀 확인' }).count(), 2)
    const long = 'W'.repeat(24)
    await register(long)
    async function checkWidth(selector) {
      for (const width of [375, 1024]) {
        await page.setViewportSize({ width, height: 900 })
        assert.ok(await page.locator(selector).evaluateAll(items =>
          items.length > 0 && items.every(el => el.scrollWidth <= el.clientWidth)))
      }
    }
    await checkWidth('.prodNext, .prodNext>div, .prodNext em')
    await button('공정 시작').click()
    await order(long, 'running').waitFor()
    await checkWidth('.prodLine>div, .prodLine b')
    await order(long, 'running').getByText('취소').click()
    await order(long, 'unresolved').waitFor({ timeout: 30000 })
    const stats = page.getByRole('region', { name: '생산 지표' })
    await stats.getByText('복귀 확인 2 / 배정 3건').waitFor()
    await stats.getByText('시간 결측 0건').waitFor()
    await stats.getByText('설비별 대기·점유 시간').click()
    await stats.getByRole('button', { name: /최초 차단 찾기/ }).click()
    await stats.getByRole('button', { name: /최초 차단 #/ }).click()
    await page.locator('.prodEvent:focus').filter({ hasText: '취소 요청' }).waitFor()
    assert.equal(await button('중단 종결').count(), 0)
    await button('운영자 · 로그아웃').click()
    await login('admin', '관리자')
    page.on('dialog', dialog => dialog.accept())
    await button('중단 종결').click()
    await order(long, 'aborted').waitFor()
  } else {
    await page.reload()
    await login('viewer', '조회자')
    assert.ok(await button('공정 시작').isDisabled())
    await order('LOT-02', 'queued').waitFor()
  }
  const storage = await page.evaluate(() => JSON.stringify([localStorage, sessionStorage, location.href]))
  for (const { token } of Object.values(actors)) assert.ok(!storage.includes(token))
  for (const width of [1440, 375]) {
    await page.setViewportSize({ width, height: 920 })
    if (process.env.PRODUCTION_SCREEN) await page.screenshot({ path: process.env.PRODUCTION_SCREEN + width + '.png', fullPage: true })
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  }
  assert.deepEqual(errors, [])
})

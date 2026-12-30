import assert from 'node:assert/strict'
import { spawn, execFileSync } from 'node:child_process'
import { randomUUID } from 'node:crypto'
import { once } from 'node:events'
import { existsSync, mkdirSync, mkdtempSync, readFileSync, readdirSync, rmSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join, resolve } from 'node:path'
import { test } from 'node:test'
import { setTimeout as sleep } from 'node:timers/promises'
import { chromium } from 'playwright-core'
import { gateway } from '../gateway.mjs'
import { call } from '../dispatch.mjs'
import { productionChannel } from '../production.mjs'
import { productionMetrics } from '../src/productionMetrics.ts'

const full = process.env.CELL_GAZEBO_TEST === '1'
const tabs = full ? 10 : 2
const rounds = full ? 10 : 2
const outages = full ? [1, 4, 7] : [1]
const now = () => performance.now()

// Browser clock only. Two animation frames approximate a paint opportunity after DOM commit.
function observe() {
  window.samples = []
  window.unplanned = 0
  window.WebSocket = class extends WebSocket {
    constructor(...args) {
      super(...args)
      let planned = false
      this.addEventListener('close', () => { if (!planned) window.unplanned++ })
      window.connected = () => this.readyState === WebSocket.OPEN
      window.disconnect = cursor => {
        if (!window.connected() || window.unplanned ||
            document.querySelector('.prod[data-cursor]')?.dataset.cursor !== String(cursor)) {
          throw Error('계획 단절 전 연결 또는 원장 불일치')
        }
        planned = true
        this.close()
      }
      this.addEventListener('message', e => {
        const start = performance.now()
        const message = JSON.parse(e.data)
        if (message.type !== 'snapshot') return
        const cursor = message.data.cursor
        const sample = { cursor, ms: null }
        window.samples.push(sample)
        function frame() {
          const value = document.querySelector('.prod[data-cursor]')?.dataset.cursor
          if (value === String(cursor)) {
            requestAnimationFrame(() => {
              if (document.querySelector('.prod[data-cursor]')?.dataset.cursor === value) {
                sample.ms = performance.now() - start
              }
            })
          } else if (value === undefined || Number(value) < cursor) {
            if (performance.now() - start < 5000) requestAnimationFrame(frame)
          }
        }
        requestAnimationFrame(frame)
      })
    }
  }
}

function stats(values) {
  const valid = values.filter(Number.isFinite).sort((a, b) => a - b)
  return { n: valid.length, missing: values.length - valid.length,
    p95: valid[Math.ceil(valid.length * .95) - 1] ?? null, max: valid.at(-1) ?? null }
}

test('생산 원장의 탭별 재인증과 누적 이력 복원', { timeout: full ? 750000 : 90000 }, async t => {
  mkdirSync('../../.local', { recursive: true })
  const root = join(mkdtempSync(resolve('../../.local/production-load-')), 'cell')
  const temp = mkdtempSync(join(tmpdir(), 'mb-load-'))
  const socket = join(temp, 'api.sock')
  const api = spawn('python3', ['-B', '-m', 'services.ops.production_worker', root, '--uds', socket],
    { cwd: '../..', stdio: ['ignore', 'ignore', 'pipe'] })
  let relay, browser
  t.after(async () => {
    await browser?.close()
    relay?.close()
    if (api.exitCode === null && !api.signalCode) {
      const stopped = once(api, 'exit')
      api.kill('SIGTERM')
      await stopped
    }
    rmSync(temp, { recursive: true, force: true })
    if (existsSync(join(root, 'production'))) {
      execFileSync('python3', ['-B', '-c',
        'from services.ops.production import ProductionDB; import sys; ProductionDB(sys.argv[1]).compose("down", "-v")',
        root], { cwd: '../..' })
    }
  })
  await new Promise((ok, fail) => {
    let log = ''
    api.stderr.on('data', data => {
      log = (log + data).slice(-2048)
      if (log.includes('Uvicorn running')) ok()
    })
    api.once('exit', () => fail(Error('생산 서버 기동 실패')))
  })
  const reads = []
  const inflight = new Set()
  let measuring = false
  async function timedRead(...args) {
    const start = now()
    const active = measuring
    let elapsed = null
    const request = call(...args)
    if (active) inflight.add(request)
    try {
      const result = await request
      elapsed = now() - start
      return result
    } finally {
      inflight.delete(request)
      if (active) reads.push(elapsed)
    }
  }
  relay = gateway({ production: productionChannel(socket, timedRead),
    dist: process.env.PRODUCTION_DIST && resolve(process.env.PRODUCTION_DIST) })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const url = 'http://127.0.0.1:' + relay.server.address().port + '/#production'
  const actors = JSON.parse(readFileSync(join(root, 'actors.json'), 'utf8'))
  const ledger = () => call(socket, actors.viewer.token, '/v1/production', null, null, 1000000)
  const { run, epoch } = await ledger()
  const send = body => call(socket, actors.operator.token, '/v1/production', randomUUID(), { run, epoch, ...body })

  browser = await chromium.launch({ channel: 'chrome', headless: true })
  const errors = []
  const login = async (page, cursor) => {
    await page.getByLabel('생산 계정 토큰').fill(actors.viewer.token)
    await page.getByRole('button', { name: '인증', exact: true }).click()
    await page.locator('.prod[data-cursor="' + cursor + '"]').waitFor()
    assert.equal(await page.locator('.prodEvent').count(), cursor)
  }
  const pages = await Promise.all(Array.from({ length: tabs }, async () => {
    const page = await browser.newPage({ viewport: { width: 1440, height: 960 } })
    page.setDefaultTimeout(10000)
    page.on('pageerror', e => errors.push(e.name))
    await page.addInitScript(observe)
    await page.goto(url)
    await login(page, 0)
    return page
  }))
  const reconnect = []
  const planned = tabs * outages.length
  const eventsPerRound = full ? 7 : 2
  const cpu = process.cpuUsage()
  const start = now()
  measuring = true
  let peak = process.memoryUsage.rss()
  const timer = setInterval(() => { peak = Math.max(peak, process.memoryUsage.rss()) }, 1000)
  t.after(() => clearInterval(timer))
  async function exercise() {
    for (let i = 0; i < rounds; i++) {
      if (full) await sleep(Math.max(0, start + i * 60000 - now()))
      const code = 'LOAD-' + i
      const offline = outages.includes(i)
      const since = now()
      if (offline) {
        const results = await Promise.allSettled(pages.map(async page => {
          await page.evaluate(cursor => window.disconnect(cursor), i * eventsPerRound)
          await page.getByLabel('생산 계정 토큰').waitFor()
        }))
        assert.ok(results.every(r => r.status === 'fulfilled'), '계획 단절 실패')
      }
      const order = await send({ action: 'register', code, priority: 0, recipe: 'standard' })
      if (offline) {
        const results = await Promise.allSettled(pages.map(async page => {
          await login(page, order.cursor)
          return now() - since
        }))
        reconnect.push(...results.map(r => r.status === 'fulfilled' ? r.value : null))
        assert.ok(results.every(r => r.status === 'fulfilled'), '재인증 또는 누적 이력 확인 실패')
      }
      const state = async status => Promise.all(pages.map(page =>
        page.locator('[data-code="' + code + '"][data-state="' + status + '"]').waitFor({ timeout: 45000 })))
      await state('queued')
      if (full) {
        await send({ action: 'start', code, cursor: order.cursor })
        await state('completed')
      } else {
        const cancelled = await send({ action: 'cancel', code, version: order.version })
        await state('cancelled')
        // Short runs have no minute-long interval before the next forced disconnect.
        // Wait for both sampled frames without dropping or overwriting a missing measurement.
        await Promise.all(pages.map(page => page.waitForFunction(cursor =>
          window.samples.some(s => s.cursor === cursor && Number.isFinite(s.ms)), cancelled.cursor)))
      }
      console.log(JSON.stringify({ round: i + 1, reads: reads.length, reconnects: reconnect.length }))
    }
    await sleep(full ? Math.max(0, Math.ceil(start + 600000 - now())) : 500)
  }

  let failure
  try {
    await exercise()
  } catch (error) {
    failure = error
  }
  measuring = false
  clearInterval(timer)
  const duration = now() - start
  const usage = process.cpuUsage(cpu)
  // Finish outstanding reads that started inside the measurement window.
  await Promise.allSettled([...inflight])
  const last = await ledger().catch(() => null)
  const results = await Promise.allSettled(pages.map(page => page.evaluate(() => ({
    connected: window.connected(), unplanned: window.unplanned, samples: window.samples.slice(1),
    events: document.querySelectorAll('.prodEvent').length,
  }))))
  const clients = results.flatMap(r => r.status === 'fulfilled' ? [r.value] : [])
  const display = stats(clients.flatMap(c => c.samples.map(s => s.ms)))
  const query = stats(reads)
  const metrics = last && productionMetrics(last)
  const within = reconnect.filter(ms => Number.isFinite(ms) && ms <= 3000).length
  const report = { full, tabs, duration, display, query, sync: stats(reconnect), within,
    unattempted: planned - reconnect.length, missingTabs: tabs - clients.length,
    cpuPercent: (usage.user + usage.system) / (10 * duration), peakMiB: peak / 1048576,
    cursor: last?.cursor, perTab: clients.map(c => [c.samples.length, c.unplanned]), metrics }
  t.diagnostic(JSON.stringify(report))
  if (failure) throw failure
  assert.ok(last)
  assert.equal(clients.length, tabs)
  for (const client of clients) {
    assert.ok(client.connected && !client.unplanned)
    assert.equal(client.events, last.cursor)
    assert.equal(client.samples.at(-1)?.cursor, last.cursor)
  }
  assert.deepEqual(errors, [])
  assert.equal(last.orders.length, rounds)
  assert.equal(last.cursor, rounds * eventsPerRound)
  assert.equal(readdirSync(root).filter(n => n.startsWith('operation-')).length, full ? rounds : 0)
  assert.equal(metrics.fixture.verified, full ? rounds : 0)
  assert.equal(metrics.fixture.missing, 0)
  assert.equal(reconnect.length, planned)
  assert.ok(display.n && query.n)
  assert.equal(query.missing + display.missing, 0)
  if (full) {
    assert.equal(metrics.done, rounds)
    assert.equal(last.events.filter(e => e.reason.endsWith('_granted')).length, 3 * rounds)
    assert.equal(last.events.filter(e => e.reason === 'dispatch_consumed').length, rounds)
    assert.equal(metrics.arm_a.verified, 5)
    assert.equal(metrics.arm_b.verified, 5)
    assert.ok(display.p95 <= 200 && query.p95 <= 300 && within === 30)
  }
})

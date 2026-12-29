// A fresh local Compose project with simulated tasks. Authentication files stay outside dist.
import assert from 'node:assert/strict'
import { execFile } from 'node:child_process'
import { randomUUID } from 'node:crypto'
import { once } from 'node:events'
import { mkdtemp, readFile, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { test } from 'node:test'
import { promisify } from 'node:util'
import { chromium } from 'playwright-core'
import { gateway, viewer } from '../gateway.mjs'

const run = promisify(execFile)
const p95 = samples => samples.sort((a, b) => a - b)[Math.ceil(samples.length * .95) - 1]

test('실제 PostgreSQL → FastAPI → Node → Chrome 상태 갱신, 이탈, 장애와 재연결', { timeout: 150000 }, async t => {
  const root = await mkdtemp(join(tmpdir(), 'motionbrain-live-'))
  const directory = join(root, 'keys')
  const project = 'mb-live-' + randomUUID()
  const compose = (...args) => run('docker', ['compose', '-p', project, '-f',
    '../../services/ops/compose.yaml', ...args], { env: { ...process.env, OPS_SECRETS: directory, OPS_PORT: '0' } })
  let browser, relay
  t.after(async () => {
    await browser?.close()
    relay?.close()
    await compose('down', '--volumes', '--rmi', 'local')
    await rm(root, { force: true, recursive: true })
  })
  await run('python3', ['../../services/ops/bootstrap.py', directory])
  await compose('up', '--build', '-d', '--wait', '--wait-timeout', '75')
  const address = (await compose('port', 'api', '8000')).stdout.trim()
  assert.match(address, /^127\.0\.0\.1:\d+$/)
  const apiPort = Number(address.split(':')[1])
  const { admin } = JSON.parse(await readFile(join(directory, 'actors.json'), 'utf8'))
  async function post(path, body) {
    const res = await fetch('http://' + address + '/v1/' + path, {
      method: 'POST', headers: { Authorization: 'Bearer ' + admin.token, 'Content-Type': 'application/json',
        'Idempotency-Key': randomUUID() }, body: JSON.stringify(body), redirect: 'error',
    })
    assert.equal(res.status, 200, path)
    return res.json()
  }
  relay = gateway({ token: viewer(directory, 'viewer'), apiPort })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  browser = await chromium.launch({ channel: 'chrome', headless: true })
  const errors = []
  const pages = await Promise.all(Array.from({ length: 10 }, async () => {
    const page = await browser.newPage({ viewport: { width: 1360, height: 840 } })
    page.setDefaultTimeout(8500)
    page.on('pageerror', e => errors.push(e.name))
    page.on('request', r => {
      if (new URL(r.url()).origin !== origin || r.method() !== 'GET' || r.headers().authorization) {
        errors.push('unexpected browser request')
      }
    })
    // Record delivery to the first rendering opportunity after React committed the event.
    await page.addInitScript(() => {
      window.timings = {}
      window.openedSockets = 0
      window.WebSocket = class extends WebSocket {
        constructor(...args) {
          super(...args)
          window.openedSockets++
          this.addEventListener('message', event => {
            const start = performance.now()
            const id = JSON.parse(event.data).board?.jobs[0]?.events[0].event_id
            if (!id || id in window.timings) return
            function check() {
              if (document.querySelector('[data-event="' + id + '"]')) {
                window.timings[id] = performance.now() - start
              } else if (performance.now() - start < 2000) requestAnimationFrame(check)
            }
            requestAnimationFrame(check)
          })
        }
      }
    })
    await page.goto(origin + '/#live')
    await page.getByText('등록된 작업이 없습니다.').waitFor()
    return page
  }))
  const first = pages[0]
  await post('devices', { id: 'ARM-01', label: '탁상 로봇팔', source: 'simulation' })
  let receipt = await post('jobs', { device_id: 'ARM-01', title: '분홍 기둥 집기 및 복귀' })
  const path = 'jobs/' + receipt.job_id + '/events'
  const step = async data => {
    receipt = await post(path, { ...data, version: receipt.version })
    return receipt.id
  }
  const times = []
  for (const data of [
    { kind: 'assign', reason: '모의 작업 할당' },
    { kind: 'check', reason: '두 카메라 관측 확인' },
    { kind: 'stage', name: 'observe', decision: '촬영 시각 대조' },
    { kind: 'hold', reason: '집게 위 카메라 관측 지연' },
    { kind: 'check', reason: '새 관측으로 재검사' },
    { kind: 'start', reason: '모의 실행 시작' },
    { kind: 'stage', name: 'approach', decision: '접근 위치 확인' },
    { kind: 'stage', name: 'grasp', decision: '집게 위치 비교' },
    { kind: 'stage', name: 'lift', decision: '들기 높이 확인' },
    { kind: 'stage', name: 'retreat', decision: '복귀 위치 대조' },
  ]) {
    const id = await step(data)
    await Promise.all(pages.map(p => p.waitForFunction(id => id in window.timings, id)))
    times.push(...await Promise.all(pages.map(p => p.evaluate(id => window.timings[id], id))))
  }
  t.diagnostic('10개 탭, 화면 갱신 ' + times.length + '건, p95 ' + p95(times).toFixed(1) + 'ms')
  assert.equal(times.length, 100)
  const base = { stage_id: receipt.id, observed_at: '2026-12-29T12:00:00Z', command_id: 'sim-return-01' }
  await step({ ...base, kind: 'command', phase: 'known_terminal' })
  const output = await step({ ...base, kind: 'output', response_received: true, five_axes_off: true,
    mechanical_stop: null, scene_stable: false })
  await first.getByText('기계 정지 · 미측정').waitFor()
  await first.context().setOffline(true)
  await first.locator('[data-link="offline"]').waitFor()
  const last = await step({ kind: 'interrupt', reason: '복귀 후 정지 근거 미확인' })
  await post('jobs', { device_id: 'ARM-01', title: '다음 작업 대기' })
  const started = performance.now()
  await first.context().setOffline(false)
  await first.locator('[data-link="online"] [data-event="' + last + '"]').waitFor()
  const elapsed = performance.now() - started
  t.diagnostic('재연결 후 최신 이력 표시 ' + elapsed.toFixed(1) + 'ms')
  assert.ok(elapsed < 3000)
  assert.equal(await first.locator('[data-event="' + last + '"]').count(), 1)
  await first.getByText('열린 장애 #' + last).waitFor()
  await first.getByRole('button', { name: '열린 장애', exact: true }).click()
  assert.equal(await first.locator('.liveList button').count(), 1)
  await first.getByRole('button', { name: '전체', exact: true }).click()
  for (const width of [1360, 390]) {
    await first.setViewportSize({ width, height: 840 })
    assert.ok(await first.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    if (process.env.OPS_TEST_IMAGES) await first.screenshot({ path: join(process.env.OPS_TEST_IMAGES, width + '.png') })
  }
  await first.locator('.liveList button').last().click()
  await first.getByRole('heading', {name: '다음 작업 대기'}).waitFor()
  const sockets = await first.evaluate(() => window.openedSockets)
  await compose('stop', 'db')
  await first.locator('[data-link="unavailable"]').waitFor()
  await first.getByText(/갱신이 중단/).waitFor()
  await new Promise(resolve => setTimeout(resolve, 3200))
  assert.equal(await first.evaluate(() => window.openedSockets), sockets)
  await compose('up', '-d', '--wait', 'db')
  await first.locator('[data-link="online"]').waitFor()
  await first.locator('.liveList button').first().click()
  await step({ kind: 'recover', reason: '미결 종료' })
  await step({ kind: 'retry', reason: '재할당 요청' })
  await first.getByText(/재할당 대기 · 이전 1회차/).waitFor()
  await step({ kind: 'assign', reason: '새 시도' })
  await first.getByText(/모의 작업 · 2회차/).waitFor()
  await first.locator('[data-event="' + output + '"]').getByText(/1회차/).waitFor()
  await first.locator('nav a[href="#monitor"]').click()
  await first.locator('.monitor').waitFor()
  assert.deepEqual(errors, [])
})

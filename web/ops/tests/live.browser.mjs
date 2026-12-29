// A fresh local Compose project with simulated tasks. Authentication files stay outside dist.
import assert from 'node:assert/strict'
import { execFile } from 'node:child_process'
import { createHash, randomUUID } from 'node:crypto'
import { once } from 'node:events'
import { mkdtemp, readFile, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { test } from 'node:test'
import { promisify } from 'node:util'
import { chromium } from 'playwright-core'
import { gateway, recorder, viewer } from '../gateway.mjs'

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
  await first.locator('nav a[href="#control"]').click()
  await first.getByText(/모의 조작은/).waitFor()
  assert.equal(await first.getByText('모의 조작 열기').count(), 0)
  await first.locator('nav a[href="#live"]').click()
  await first.locator('[data-link="online"]').waitFor()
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
    { kind: 'hold', reason: '집게 위 카메라 관측 지연', intervention: true },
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
  for (let i = 0; i < 20; i++) {
    await step({ ...base, command_id: 'prior-' + i, phase: 'not_sent', kind: 'command' })
  }
  const pair = { checkedMs: 0, fresh: true, ambiguous: false }
  const frames = {}
  const model = 'b'.repeat(64)
  for (const [camera, delta, color] of [['side', -250, '#215064'], ['near', -100, '#602067']]) {
    const image = await first.evaluate(color => {
      const canvas = document.createElement('canvas')
      const ctx = canvas.getContext('2d')
      ctx.fillStyle = color
      ctx.fillRect(0, 0, canvas.width, canvas.height)
      return canvas.toDataURL('image/jpeg')
    }, color)
    const frameId = 'test-' + camera
    const hash = createHash('sha256').update(Buffer.from(image.split(',')[1], 'base64')).digest('hex')
    pair[camera] = { frameId, image, earliestMs: delta, latestMs: delta + 10 }
    frames[camera] = await step({ kind: 'observation', camera, stage_id: base.stage_id,
      observed_at: new Date(Date.parse(base.observed_at) + delta).toISOString(),
      frame_id: frameId, image_sha256: hash,
      detection: camera === 'side' ? { sourceFrameId: frameId, detectionSourceFrameId: frameId,
        imageSha256: hash, modelSha256: model, pillarSource: 'test', controlEligible: false } : null })
  }
  await step({ ...base, kind: 'command', phase: 'known_terminal', frames })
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
  await first.locator('.detailHead').getByText(/개입 있음 명시 · 출력 기록 있음/).waitFor()
  const analysis = first.locator('.analysisPanel')
  const jump = first.getByRole('button', { name: '명령 시점 보기' }).first()
  await jump.click()
  await analysis.getByRole('button', { name: '이전 명령' }).click()
  await analysis.locator('.traceList [aria-pressed=true]').getByText('prior-0', { exact: true }).waitFor()
  await jump.click()
  await analysis.locator('.traceList [aria-pressed=true]').getByText(base.command_id).waitFor()
  await analysis.getByText('-250 ms', { exact: true }).waitFor()
  await analysis.getByText('-100 ms', { exact: true }).waitFor()
  await analysis.getByText('기계 정지 · 미측정').waitFor()
  const select = p => analysis.getByLabel('로컬 관측 대조').setInputFiles({
    name: 'pairs.json', mimeType: 'application/json',
    buffer: Buffer.from(JSON.stringify({ schema: 'motionbrain.ops.observe.v1', pairs: [p] })) })
  await select(pair)
  await first.waitForFunction(() => {
    const images = document.querySelectorAll('.analysisImages img')
    return images.length === 2 && [...images].every(img => img.naturalWidth > 0)
  })
  async function checkPanel(name) {
    for (const width of [1360, 390]) {
      await first.setViewportSize({ width, height: 840 })
      assert.ok(await first.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
      if (process.env.OPS_TEST_IMAGES) await analysis.screenshot({
        path: join(process.env.OPS_TEST_IMAGES, name + width + '.png') })
    }
  }
  await checkPanel('analysis')
  await select({ ...pair, near: { ...pair.near, image: pair.side.image } })
  await analysis.getByRole('alert').waitFor()
  assert.equal(await analysis.locator('img').count(), 0)
  await first.getByRole('button', { name: '운영 통계' }).click()
  await analysis.getByText('탁상 로봇팔 · ARM-01').waitFor()
  await analysis.getByRole('button', { name: '검출 모델별' }).click()
  const group = analysis.locator('.statGroup').filter({ hasText: model })
  await group.getByText('미결 1', { exact: true }).waitFor()
  await group.getByText(/보류 이력 1.*개입 명시 1회.*개입 미기재 0회/).waitFor()
  await group.getByText(/출력 기록 없는 성공 0회/).waitFor()
  await checkPanel('stats')
  await analysis.getByRole('button', { name: '분석 닫기' }).click()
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
  const label = '팔'.repeat(319) + '🤖'
  await post('devices', { id: 'ARM-02', label, source: 'simulation' })
  const extra = await post('jobs', { device_id: 'ARM-02', title: '긴 장치명 확인' })
  await post('jobs/' + extra.job_id + '/events', { version: extra.version, kind: 'assign', reason: '할당' })
  await first.locator('.liveList').getByText('긴 장치명 확인').waitFor()
  await first.getByRole('button', { name: '운영 통계' }).click()
  await analysis.getByText(label + ' · ARM-02').waitFor()
  await step({ kind: 'check', reason: '재점검' })
  await step({ kind: 'start', reason: '모의 기록' })
  const stage = await step({ kind: 'stage', name: 'grasp', decision: '검사' })
  await step({ ...base, kind: 'command', stage_id: stage, command_id: 'lost-01', phase: 'outcome_unknown' })
  for (let i = 0; i < 12; i++) await step({ kind: 'stage', name: 'check', decision: '확인 ' + i })
  await first.getByRole('button', { name: '결과 불명 · ARM-01 · lost-01' }).click()
  await analysis.locator('.traceBody').getByText('결과 불명', { exact: true }).waitFor()
  await analysis.getByText('출력 기록 없음').waitFor()
  await first.keyboard.press('Escape')
  await first.waitForFunction(() => document.activeElement?.textContent.includes('lost-01'))
  await first.getByRole('button', { name: '이 작업 시간축' }).click()
  await analysis.getByText(/최초 보류 · 1회차/).waitFor()
  await analysis.getByText(/촬영 시각 대조/).waitFor()
  await analysis.getByRole('button', { name: '분석 닫기' }).click()
  await first.waitForFunction(() => document.activeElement?.textContent === '이 작업 시간축')
  await first.getByRole('button', { name: '이 작업 시간축' }).click()
  await analysis.getByText(/모의 작업 · ARM-01 · 분홍 기둥 집기 및 복귀 · 작업/).waitFor()
  await first.locator('.liveList button').filter({ hasText: '긴 장치명 확인' }).click()
  await first.getByRole('heading', { name: '긴 장치명 확인' }).waitFor()
  await analysis.getByText(/모의 작업 · ARM-01 · 분홍 기둥 집기 및 복귀 · 작업/).waitFor()
  await analysis.getByRole('button', { name: '분석 닫기' }).click()
  await first.waitForFunction(() => document.activeElement?.textContent === '명령 시간축')
  await first.locator('nav a[href="#monitor"]').click()
  await first.locator('.monitor').waitFor()
  assert.deepEqual(errors, [])
  await Promise.all(pages.map(page => page.close()))
  const credentials = JSON.parse(await readFile(join(directory, 'actors.json'), 'utf8'))
  await verifyAccess(browser, apiPort, credentials, compose, recorder(directory))
  const combined = gateway({ apiPort, audited: true, gatewayKey: recorder(directory), token: viewer(directory, 'viewer') })
  try {
    combined.server.listen(0, '127.0.0.1')
    await once(combined.server, 'listening')
    const page = await browser.newPage()
    page.setDefaultTimeout(6000)
    const channels = []
    page.on('websocket', socket => channels.push(new URL(socket.url()).pathname))
    await page.goto('http://127.0.0.1:' + combined.server.address().port + '/#live')
    await page.locator('[data-link="online"]').waitFor()
    await page.getByRole('link', { name: '조작 콘솔' }).click()
    await page.getByLabel('운영 토큰').waitFor()
    await page.getByRole('link', { name: '실시간 관제' }).click()
    await page.locator('[data-link="online"]').waitFor()
    await page.evaluate(() => { location.hash = 'simulation' })
    await page.getByText('현재 서버에서 지원하지 않는 화면입니다.').waitFor()
    assert.ok(channels.every(channel => channel === '/live'))
    await page.close()
  } finally { combined.close() }
  t.diagnostic('조회자 거부, 운영자 조작, 감사 이력 보존, 장애 중 새 동작 거부 확인')
})

async function verifyAccess(browser, apiPort, accounts, compose, gatewayKey) {
  const relay = gateway({ audited: true, apiPort, gatewayKey })
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const origin = 'http://127.0.0.1:' + relay.server.address().port
  const button = (page, name) => page.getByRole('button', { name, exact: true })
  const errors = []
  async function open(width) {
    const page = await browser.newPage({ viewport: { width, height: 860 } })
    page.setDefaultTimeout(6000)
    page.on('pageerror', () => errors.push('page'))
    page.on('websocket', ws => {
      ws.on('framereceived', ({ payload }) => {
        if (Object.values(accounts).some(a => payload.includes(a.token))) errors.push('credential')
      })
    })
    await page.addInitScript(() => {
      window.WebSocket = class extends WebSocket {
        constructor(...args) {
          super(...args)
          window.channel = this
          this.addEventListener('message', event => {
            const packet = JSON.parse(event.data)
            if (packet.type === 'simulation') window.snapshot = packet
            if (window.deferReceipt && packet.type === 'commands' && packet.saved) {
              event.stopImmediatePropagation()
              window.deferReceipt = false
              window.releaseReceipt = () => this.dispatchEvent(new MessageEvent('message', { data: event.data }))
            }
          })
        }
      }
    })
    await page.goto(origin + '/#authorized')
    return page
  }
  async function login(page, token) {
    await page.getByLabel('운영 토큰').evaluate((node, secret) => { node.value = secret }, token)
    await button(page, '로그인').click()
  }
  try {
    const operator = await open(1300), viewer = await open(390)
    await operator.getByLabel('운영 토큰').waitFor()
    assert.equal(await operator.locator('a[href="#live"]').count(), 0)
    await login(operator, '0'.repeat(64))
    await operator.getByText('인증 또는 운영 서버 연결 종료').waitFor()
    await login(operator, accounts.operator.token)
    await operator.getByText('operator · 운영자').waitFor()
    await login(viewer, accounts.viewer.token)
    await viewer.getByText('viewer · 조회 전용').waitFor()
    assert.ok(await button(viewer, '수동').isDisabled())
    await viewer.evaluate(() => window.channel.send(JSON.stringify({
      type: 'request', seq: 50, ticket: window.snapshot.ticket, action: { kind: 'claim', mode: 'manual' },
    })))
    await button(operator, '수동').click()
    await button(operator, 'ARM').click()
    await button(operator, '손목 양의 방향').click()
    await viewer.getByText('모의 출력 · 누적 1회').waitFor()
    assert.ok(await button(viewer, 'STOP').isDisabled())
    await button(operator, 'STOP').click()
    await operator.getByText('STOP 잠금', { exact: true }).waitFor()
    await button(operator, '로그아웃').click()
    await viewer.getByText('비어 있음').waitFor()
    await button(viewer, '새로고침').click()
    await viewer.locator('.simAudit').filter({ hasText: 'STOP' }).waitFor()
    await viewer.locator('.simAudit').filter({ hasText: 'viewer' }).getByText('거부').waitFor()
    await button(viewer, '장애 분석').click()
    await viewer.locator('.cmdDetail').getByText(/중단 요청자 operator/).waitFor()
    assert.equal(await viewer.getByLabel('장애 처리 메모').count(), 0)
    assert.ok(await viewer.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    if (process.env.OPS_TEST_IMAGES) await viewer.screenshot({ path: join(process.env.OPS_TEST_IMAGES, 'history-mobile.png'), fullPage: true })
    await operator.getByText('기록 보기', { exact: true }).click()
    await operator.getByText('모의 조작 열기').click()
    await operator.getByLabel('운영 토큰').waitFor()
    await login(operator, accounts.admin.token)
    await button(operator, '명령 실행 이력').click()
    await operator.locator('.cmdList button').filter({ hasText: 'M2 +' }).click()
    await operator.locator('.cmdDetail').getByText(/중단 요청자 operator/).waitFor()
    assert.equal(await operator.locator('.cmdDetail .cmdStep').count(), 4)
    if (process.env.OPS_TEST_IMAGES) await operator.screenshot({ path: join(process.env.OPS_TEST_IMAGES, 'history.png') })
    await button(operator, '중단 요청 보기').click()
    await operator.locator('.cmdDetail h3').filter({ hasText: 'STOP' }).waitFor()
    await operator.getByLabel('현재 목록 검색').fill('M2 +')
    await operator.locator('.cmdDetail h3').filter({ hasText: 'M2 +' }).waitFor()
    assert.equal(await operator.locator('.cmdList button').count(), 1)
    for (const label of ['확인','조치','해결']) {
      await operator.getByLabel('장애 처리 메모').fill(label + ' 테스트')
      await button(operator, label + ' 기록').click()
      await operator.locator('.cmdDetail').getByText(label + ' 테스트', { exact: false }).waitFor()
    }
    await operator.locator('.cmdDetail').getByText('장애 처리 · 해결됨').waitFor()
    await button(viewer, '이력 새로고침').click()
    await viewer.locator('.cmdDetail').getByText('장애 처리 · 해결됨').waitFor()
    await viewer.getByLabel('미해결만').check()
    await viewer.locator('.cmdDetail').getByText('권한 거부', { exact: true }).waitFor()
    await button(operator, '명령 이력 접기').click()
    await button(operator, '자율').click()
    await button(operator, 'ARM').click()
    await operator.locator('.metrics').getByText('ARM', { exact: true }).waitFor()
    await compose('stop', 'db')
    if (await button(operator, '1주기 실행').isVisible()) {
      await operator.evaluate(() => [...document.querySelectorAll('button')]
        .find(button => button.textContent === '1주기 실행')?.click())
    }
    await operator.getByLabel('운영 토큰').waitFor()
    await viewer.getByLabel('운영 토큰').waitFor({ timeout: 9000 })
    await compose('up', '-d', '--wait', 'db')
    await login(operator, accounts.operator.token)
    await operator.locator('.simAudit').filter({ hasText: 'STOP' }).waitFor()
    await operator.getByText('비어 있음').waitFor()
    await operator.getByText('모의 출력 · 누적 1회').waitFor()
    assert.equal(await operator.locator('.simAudit').count(), 7)
    const res = await fetch('http://127.0.0.1:' + apiPort + '/v1/simulation/commands', {
      headers: { Authorization: 'Bearer ' + accounts.viewer.token },
    })
    const rows = await res.json()
    assert.deepEqual(rows.map(r => r.outcome), ['applied', 'applied', 'applied', 'interrupted', 'applied', 'applied', 'denied'])
    const jog = rows.find(r => r.action.kind === 'jog')
    assert.deepEqual(jog.events.map(e => e.phase), ['pending', 'active', 'interrupted'])
    assert.equal(jog.events.at(-1).cause_actor, 'operator')
    assert.deepEqual(jog.reviews.map(r => r.stage), ['acknowledged','action','resolved'])
    assert.equal(jog.events.at(-1).cause_key, rows.find(r => r.action.kind === 'stop').request_key)
    // A concurrent insert pushes the selected incident off the first page.
    async function denied() {
      const result = await fetch('http://127.0.0.1:' + apiPort + '/v1/simulation/decisions', {
        method: 'POST', headers: { Authorization: 'Bearer ' + accounts.viewer.token,
          'X-Simulation-Gateway': gatewayKey, 'Idempotency-Key': randomUUID(), 'Content-Type': 'application/json' },
        body: JSON.stringify({ console_id: randomUUID(), action: { kind: 'arm' } }),
      })
      assert.equal(result.status, 403)
      return result.json()
    }
    await button(operator, '수동').click()
    await button(operator, 'STOP').waitFor()
    await operator.getByText('내 콘솔', { exact: true }).waitFor()
    for (let i = rows.length + 1; i < 20; i++) await denied()
    const target = rows.at(-1)
    await button(operator, '장애 분석').click()
    await operator.locator('.cmdList button').filter({ hasText: '수동 조작권 요청' }).click()
    await operator.getByLabel('장애 처리 메모').fill('대상 대조')
    const other = await denied()
    await operator.evaluate(() => { window.deferReceipt = true })
    await button(operator, '확인 기록').click()
    await operator.waitForFunction(() => window.releaseReceipt !== undefined)
    assert.ok(await operator.getByLabel('미해결만').isDisabled())
    assert.ok(await operator.getByLabel('현재 목록 검색').isDisabled())
    assert.ok(await button(operator, '명령 실행 이력').isDisabled())
    assert.ok(await button(operator, 'STOP').isEnabled())
    await operator.evaluate(() => window.releaseReceipt())
    await operator.getByText('#' + target.id + ' · 확인 기록 저장됨').waitFor()
    await operator.getByText(/선택한 명령이 현재 목록을/).waitFor()
    assert.equal(await operator.getByLabel('장애 처리 메모').count(), 0)
    for (const row of [target, other]) {
      const result = await fetch('http://127.0.0.1:' + apiPort + '/v1/simulation/commands?target=' + row.request_key,
        { headers: { Authorization: 'Bearer ' + accounts.viewer.token } })
      const [item] = await result.json()
      assert.equal(item.reviews.length, row === target ? 1 : 0)
    }
    assert.deepEqual(errors, [])
  } finally {
    relay.close()
  }
}

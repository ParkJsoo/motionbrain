import type { Page } from 'playwright-core'
import assert from 'node:assert/strict'
import { test } from 'node:test'
import { setTimeout as delay } from 'node:timers/promises'
import { once } from 'node:events'
import { gateway } from '../gateway.ts'
import { chromium } from 'playwright-core'
import { setup, token } from './manualFixture.ts'

async function enter(page: Page) {
  await page.getByLabel('운영 토큰').fill(token)
  await page.getByRole('button', { name: '관제 연결', exact: true }).click()
  await page.getByRole('navigation').getByRole('button', { name: '수동 조작' }).click()
}

test('관제에서 5축 양방향 누름, 해제, 조이스틱 중립, 탭 이탈과 재연결', { timeout: 35000 }, async (t) => {
  const data = await setup(t, { browser: true })
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage({ viewport: { width: 1260, height: 860 } })
  const errors: string[] = []
  page.on('pageerror', (e) => errors.push(e.message))
  page.on('request', (request) => {
    if (new URL(request.url()).origin !== data.origin) errors.push('외부 요청')
  })
  page.setDefaultTimeout(4000)
  const button = (name: string) => page.getByRole('button', { name, exact: true })
  const phase = (name: string) => page.getByText(name, { exact: true }).waitFor()
  async function login() {
    await enter(page)
    assert.ok(await button('ARM').isDisabled())
    await button('제어기·카메라 연결').click()
    await phase('조작 대기')
    assert.ok(await button('집게 열기').isDisabled())
    await phase('영상 수신 중')
    assert.equal(await page.locator('canvas:visible').count(), 2)
    await button('ARM').click()
    await phase('방향 입력 대기')
  }
  await page.goto(data.origin + '/#unused')
  await page.getByRole('heading', { name: '로봇팔 관제' }).waitFor()
  assert.equal(page.url(), data.origin + '/')
  assert.equal(await page.locator('nav button').count(), 4)
  assert.equal(await page.locator('a, video').count(), 0)
  await login()
  const labels = [
    '집게 열기',
    '집게 닫기',
    '손목 올림',
    '손목 내림',
    '팔꿈치 올림',
    '팔꿈치 내림',
    '어깨 올림',
    '어깨 내림',
    '베이스 왼쪽',
    '베이스 오른쪽',
  ]
  const actions = ['open', 'close', 'up', 'down', 'up', 'down', 'up', 'down', 'left', 'right']
  for (const [index, label] of labels.entries()) {
    const control = button(label)
    await control.hover()
    await page.mouse.down()
    await phase('수동 명령 승인')
    if (!index) await delay(350)
    await page.mouse.up()
    await phase('방향 입력 대기')
    assert.equal(data.calls.at(-1)?.action, 'stop')
  }
  const starts = data.calls.filter((p) => p.lease === 'start')
  assert.deepEqual(
    starts.map((p) => p.action),
    actions,
  )
  assert.ok(data.calls.some((p) => p.lease === 'renew'))
  await button('손목 내림').hover()
  await page.mouse.down()
  await phase('수동 명령 승인')
  await page.mouse.down({ button: 'right' })
  await page.mouse.up()
  await phase('방향 입력 대기')
  await page.mouse.up({ button: 'right' })
  await page.setViewportSize({ width: 375, height: 812 })
  await page.getByLabel('입력 방식').selectOption('stick')
  assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
  const stick = button('손목 조이스틱')
  await stick.scrollIntoViewIfNeeded()
  const box = await stick.boundingBox()
  assert.ok(box)
  const { x, y, width } = box
  await page.mouse.move(x + width * 0.15, y + 20)
  await page.mouse.down()
  await phase('수동 명령 승인')
  await page.mouse.move(x + width / 2, y + 20)
  await phase('방향 입력 대기')
  await page.mouse.move(x + width * 0.9, y + 20)
  await page.mouse.up()
  assert.equal(data.calls.filter((p) => p.lease === 'start').length, 12)
  await page.mouse.move(x + width * 0.2, y + 20)
  await page.mouse.down()
  await phase('수동 명령 승인')
  await page.keyboard.press('Escape')
  await phase('조작 대기')
  assert.equal(data.calls.at(-1)?.cmd, 'stop')
  await button('ARM').focus()
  await page.keyboard.press('Enter')
  await phase('방향 입력 대기')
  await page.mouse.move(x + width * 0.3, y + 20)
  await delay(250)
  await page.mouse.up()
  assert.equal(data.calls.filter((p) => p.lease === 'start').length, 13)
  await page.getByLabel('입력 방식').selectOption('buttons')
  await button('집게 열기').focus()
  await page.keyboard.down('Space')
  await phase('수동 명령 승인')
  assert.equal(await page.locator('nav button:enabled').count(), 0)
  await page.evaluate(() => {
    location.hash = '#leave'
  })
  await page.keyboard.up('Space')
  for (let i = 0; i < 40 && data.calls.at(-1)?.cmd !== 'disarm'; i++) await delay(25)
  assert.equal(data.calls.at(-1)?.cmd, 'disarm')
  await page.goto(data.origin)
  await page.getByLabel('운영 토큰').waitFor()
  assert.equal(await page.getByLabel('운영 토큰').inputValue(), '')
  assert.deepEqual(errors, [])
})

test(
  '현장 홈에서 두 영상과 명령·응답·장애를 확인하고 오래된 영상은 지운다',
  { timeout: 15000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
    page.setDefaultTimeout(4000)
    await page.goto(data.origin)
    await page.getByRole('heading', { name: '로봇팔 관제' }).waitFor()
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    await enter(page)
    await button('제어기·카메라 연결').click()
    await page.getByText('영상 수신 중').waitFor()
    assert.equal(await page.locator('canvas:visible').count(), 2)
    await button('ARM').click()
    await button('팔꿈치 내림').hover()
    await page.mouse.down()
    await page.getByText('수동 명령 승인').waitFor()
    const history = page.locator('.manualLog')
    await history.getByText('응답 #2', { exact: true }).waitFor()
    await history.getByText('M3 팔꿈치 내림 50%', { exact: true }).first().waitFor()
    data.freeze = 'external'
    await page.getByText('요청 실패 · IDLE 및 5축 OFF 확인').waitFor()
    await page.mouse.up()
    assert.equal(await page.locator('canvas:visible').count(), 0)
    assert.equal(data.calls.at(-1)?.cmd, 'disarm')
    assert.equal(await button('ARM').isDisabled(), true)
    await page
      .locator('.manualIncident')
      .getByText(/외부 카메라/)
      .waitFor()
    await button('장애만 보기').click()
    assert.equal(await history.locator('[data-kind=accepted]').count(), 0)
    assert.ok(await history.locator('[data-kind=fault]').count())
  },
)

test('집게 JPEG 해독 실패만 발생하면 해당 카메라를 장애 원인으로 남긴다', async (t) => {
  const data = await setup(t, { browser: true })
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage()
  page.setDefaultTimeout(5000)
  await page.goto(data.origin)
  await enter(page)
  await page.getByRole('button', { name: '제어기·카메라 연결' }).click()
  await page.getByRole('button', { name: 'ARM', exact: true }).click()
  await page.getByText('방향 입력 대기').waitFor()
  data.frames = { gripper: Buffer.from('invalid jpeg').toString('base64') }
  await page
    .locator('.manualIncident')
    .getByText(/집게 위 카메라/)
    .waitFor()
  await page.getByText('요청 실패 · IDLE 및 5축 OFF 확인').waitFor()
  assert.deepEqual(
    data.calls.map((row) => row.cmd),
    ['arm', 'disarm'],
  )
})

test('장치 설정이 없으면 잠금 상태로 열고 빌드 외부 파일과 API는 제공하지 않는다', async (t) => {
  const relay = gateway(null)
  t.after(relay.close)
  relay.server.listen(0, '127.0.0.1')
  await once(relay.server, 'listening')
  const address = relay.server.address()
  assert.ok(address && typeof address !== 'string')
  const origin = 'http://motionbrain.localhost:' + address.port
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage()
  page.setDefaultTimeout(4000)
  await page.goto(origin)
  await page.getByText(/제어기 미연결/).waitFor()
  assert.equal(await page.locator('form, video, canvas:visible, .manualActions button:enabled').count(), 0)
  assert.equal(await page.locator('.hardware>div').count(), 5)
  assert.equal(await page.locator('nav button:enabled').count(), 0)
  for (const path of ['/v1/jobs', '/assets/unused.js', '/manual/external', '/gateway.ts', '/recording.mp4']) {
    assert.equal(await page.evaluate(async (url) => (await fetch(url)).status, path), 404)
  }
  assert.equal(await page.evaluate(async () => (await fetch('/', { method: 'POST' })).status), 403)
})

test(
  '배정 절차 없이 장애 확인과 진행 기록, 응답 복구 후 종결 및 이력 조회',
  { timeout: 22000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
    page.setDefaultTimeout(5000)
    const errors: string[] = []
    page.on('pageerror', (error) => errors.push(error.message))
    const nav = (name: string) => page.getByRole('navigation').getByRole('button', { name }).click()
    const click = (name: string) => page.getByRole('button', { name, exact: true }).click()
    let pause = false
    await page.routeWebSocket('**/operations', (socket) => {
      const server = socket.connectToServer()
      server.onMessage((raw) => {
        if (!pause || JSON.parse(String(raw)).type !== 'monitor') socket.send(raw)
      })
    })
    await page.goto(data.origin)
    await page.getByLabel('운영 토큰').fill(token)
    await click('관제 연결')
    await page.locator('.tiles').getByText('IDLE').waitFor()
    await page.locator('.trend svg[role=img]').waitFor()
    await click('상태 확인 시간')
    assert.equal(data.calls.length, 0)
    assert.equal(data.failCamera, undefined)
    const boot = data.bootId
    data.bootId = 'd'.repeat(32)
    await page.locator('.digest').getByText('제어기 부팅 ID 변경').first().waitFor()
    await nav('장애 관리')
    await click('신규')
    await page
      .getByRole('list', { name: '장애 목록' })
      .getByRole('button', { name: /신규.*상태 조회.*최근 조치자/ })
      .first()
      .click()
    await page.getByRole('dialog', { name: /장애 상세/ }).waitFor()
    await page.getByText('발생 당시 정보').waitFor()
    assert.equal(await page.locator('.review button:enabled').count(), 0)
    await page.getByLabel('조치 내용').fill('부팅 번호 점검 중')
    await click('진행 기록')
    await page.locator('.reviewLog').getByText('부팅 번호 점검 중').waitFor()
    await click('상세 닫기')
    await click('처리 중')
    await page.locator('button.row').getByText('local').first().click()
    await page.getByLabel('조치 내용').fill('등록 대조 완료')
    await page.locator('.review').getByRole('button', { name: '처리 완료' }).click()
    await page.getByText(/새 제어기 상태를 확인한 후/).waitFor()
    data.bootId = boot
    await page.locator('.faultHealth .ok').waitFor()
    pause = true
    await page.getByText('새 응답 대기').waitFor({ timeout: 2700 })
    pause = false
    await page.locator('.faultHealth .ok').waitFor()
    await page.locator('.review').getByRole('button', { name: '처리 완료' }).click()
    await page.locator('.inspector .kind').filter({ hasText: '처리 완료' }).waitFor()
    await page.locator('.reviewLog').getByText('등록 대조 완료').waitFor()
    await click('상세 닫기')
    await page.getByText('조건에 맞는 기록이 없습니다.').waitFor()
    await nav('운영 이력')
    await page.locator('button.row').first().waitFor()
    await page.getByLabel('기록 검색').fill('등록 대조 완료')
    assert.equal(await page.getByRole('button', { name: '검색', exact: true }).getAttribute('type'), 'submit')
    await page.getByLabel('기록 검색').press('Enter')
    await page.locator('button.row').getByText('등록 대조 완료').waitFor()
    await page.setViewportSize({ width: 375, height: 812 })
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    await nav('운영 현황')
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    await click('로그아웃')
    await page.getByLabel('운영 토큰').waitFor()
    assert.equal(await page.getByLabel('운영 토큰').inputValue(), '')
    assert.equal(data.calls.length, 0)
    assert.deepEqual(errors, [])
  },
)

test('수신 중단 후 이전 출력과 지연된 영상을 현재값으로 표시하지 않는다', { timeout: 12000 }, async (t) => {
  const data = await setup(t, { browser: true })
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage()
  page.setDefaultTimeout(5000)
  await page.routeWebSocket('**/operations', (socket) => {
    const server = socket.connectToServer()
    let started = false
    server.onMessage((raw) => {
      const packet = JSON.parse(String(raw))
      if (packet.health?.sample) {
        if (started) {
          packet.now = Date.now() - 3000
          packet.health.sample.at = packet.now
        }
        started = true
        packet.health.cameras.external = { at: packet.now - 300, sequence: 5, ingress: 25 }
      }
      socket.send(JSON.stringify(packet))
    })
  })
  await page.goto(data.origin)
  await page.getByLabel('운영 토큰').fill(token)
  await page.getByRole('button', { name: '관제 연결' }).click()
  await page.locator('.tiles').getByText('5축 OFF').waitFor()
  await page.locator('.hardware .fail').filter({ hasText: '지연 #5' }).waitFor({ timeout: 1300 })
  await page.locator('.tiles').getByText('5축 OFF').waitFor({ state: 'hidden', timeout: 2600 })
  assert.equal(await page.locator('.linkState').innerText(), '관제 연결됨')
  assert.equal(data.calls.length, 0)
})

test(
  '출력 전환 중 직전 OFF는 숨기고, 관제 단절 시 조작 종료와 미확인 경고를 남긴다',
  { timeout: 16000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage()
    page.setDefaultTimeout(5000)
    let drop: (() => Promise<void>) | undefined,
      changing = false
    await page.routeWebSocket('**/operations', (socket) => {
      const server = socket.connectToServer()
      drop = () => socket.close()
      server.onMessage((raw) => {
        const packet = JSON.parse(String(raw))
        if (changing && packet.health) packet.health.phase = 'pressing'
        socket.send(JSON.stringify(packet))
      })
    })
    await page.goto(data.origin)
    await page.getByLabel('운영 토큰').fill(token)
    const click = (name: string) => page.getByRole('button', { name, exact: true }).click()
    await click('관제 연결')
    await page.locator('.tiles').getByText('5축 OFF').waitFor()
    changing = true
    await page.locator('.tiles').getByText('전환 중').waitFor()
    assert.equal(await page.getByText('5축 OFF').count(), 0)
    changing = false
    await page.getByRole('navigation').getByText('수동 조작').click()
    await click('제어기·카메라 연결')
    await click('ARM')
    await page.getByText('방향 입력 대기').waitFor()
    assert.ok(drop)
    await drop()
    await page.getByText(/DISARM과 5축 출력 OFF/).waitFor()
    for (let i = 0; i < 50 && data.calls.at(-1)?.cmd !== 'disarm'; i++) await delay(25)
    assert.deepEqual(
      data.calls.map((c) => c.cmd),
      ['arm', 'disarm'],
    )
  },
)

test('메뉴 왕복 중 같은 조작 연결과 두 영상 유지, 다른 메뉴에서 입력 차단 및 로그아웃', async (t) => {
  const data = await setup(t, { browser: true })
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage()
  page.setDefaultTimeout(5000)
  const sockets: import('playwright-core').WebSocket[] = []
  page.on('websocket', (ws) => {
    if (ws.url() === data.url) sockets.push(ws)
  })
  const nav = (name: string) => page.getByRole('navigation').getByRole('button', { name }).click()
  const click = (name: string) => page.getByRole('button', { name, exact: true }).click()
  await page.goto(data.origin)
  await enter(page)
  await click('제어기·카메라 연결')
  await page.getByText('영상 수신 중').waitFor()
  const camera = data.failCamera
  const frames = () =>
    page
      .locator('.manualFrame span')
      .evaluateAll((nodes) => nodes.map((n) => Number(n.textContent.match(/#(\d+)/)?.[1])))
  const initial = await frames()
  assert.equal(initial.length, 2)
  await nav('운영 현황')
  assert.equal(await page.locator('canvas:visible').count(), 2)
  await nav('운영 이력')
  await page.locator('button.row').first().waitFor()
  await nav('장애 관리')
  await page.keyboard.press('Escape')
  assert.equal(await page.locator('.manualActions,.manualControls').count(), 0)
  await delay(850)
  await nav('수동 조작')
  await page.getByText('영상 수신 중').waitFor()
  const current = await frames()
  assert.equal(current.length, 2)
  assert.ok(current.every((n, i) => n > initial[i]))
  assert.equal(sockets.length, 1)
  assert.equal(data.failCamera, camera)
  assert.equal(data.calls.length, 0)
  await nav('운영 현황')
  await click('로그아웃')
  await page.getByLabel('운영 토큰').waitFor()
  if (!sockets[0].isClosed()) await sockets[0].waitForEvent('close')
  assert.equal(await page.locator('canvas').count(), 0)
  assert.equal(data.calls.length, 0)
})

test('ARM 직전 영상 확인이 끊기면 구동 없이 메뉴 잠금을 풀고 연결을 유지한다', async (t) => {
  const data = await setup(t, { browser: true })
  const browser = await chromium.launch({ channel: 'chrome', headless: true })
  t.after(() => browser.close())
  const page = await browser.newPage()
  page.setDefaultTimeout(5000)
  await page.routeWebSocket('**/manual', (ws) => {
    const server = ws.connectToServer()
    let lastPulse: string | Buffer | null = null
    ws.onMessage((raw) => {
      const input = JSON.parse(String(raw))
      if (input.type === 'pulse') {
        if (lastPulse) server.send(lastPulse)
        lastPulse = raw
      } else {
        if (input.type === 'arm' && lastPulse) {
          server.send(
            JSON.stringify({
              ...JSON.parse(String(lastPulse)),
              displayed: { external: null, gripper: null },
            }),
          )
          lastPulse = null
        }
        server.send(raw)
      }
    })
  })
  await page.goto(data.origin)
  await enter(page)
  const click = (name: string) => page.getByRole('button', { name, exact: true }).click()
  await click('제어기·카메라 연결')
  await click('ARM')
  await page
    .locator('.manualIncident')
    .getByText(/조작 차단/)
    .waitFor()
  await click('운영 현황')
  await page.getByText('영상 수신 중').waitFor()
  assert.equal(data.calls.length, 0)
})

test(
  '조작과 운영 현황을 동시에 보고 별도 관제 창이 조작권이나 영상 확인 키를 받지 않는다',
  { timeout: 20000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const context = await browser.newContext({ viewport: { width: 1440, height: 900 } })
    context.setDefaultTimeout(4500)
    const control = await context.newPage()
    const observer = await context.newPage()
    const manual = []
    const errors: string[] = []
    for (const page of [control, observer]) {
      page.on('websocket', (socket) => {
        if (socket.url() === data.url) manual.push(socket)
      })
      page.on('pageerror', (e) => errors.push(e.message))
    }
    await control.bringToFront()
    await control.goto(data.origin)
    await enter(control)
    const click = (name: string) => control.getByRole('button', { name, exact: true }).click()
    await click('제어기·카메라 연결')
    await control.getByText('영상 수신 중').waitFor()
    await control.locator('.livePanel .liveStats').waitFor()
    const pending = control.waitForEvent('popup')
    await click('운영 현황 새 창')
    const wall = await pending
    await wall.locator('.tiles').getByText('IDLE').waitFor()
    await wall.locator('canvas:visible').nth(1).waitFor()
    assert.equal(await wall.locator('.manualActions, input').count(), 0)
    const response = observer.waitForResponse(
      (res) => res.url().endsWith('/manual/external') && res.status() === 200,
    )
    await observer.goto(data.origin)
    await observer.getByLabel('운영 토큰').fill(token)
    await observer.getByRole('button', { name: '관제 연결' }).click()
    const image = await response
    assert.equal(await image.headerValue('x-frame-key'), null)
    const key = (await image.request().allHeaders())['x-observe-session']
    assert.ok(key)
    await observer.locator('canvas:visible').nth(1).waitFor()
    await observer.getByRole('navigation').getByText('수동 조작').click()
    await observer.getByText(/조회 전용 · 조작자/).waitFor()
    assert.equal(await observer.locator('.manualActions,.manualControls').count(), 0)
    await control.bringToFront()
    await click('ARM')
    await control.getByText('방향 입력 대기').waitFor()
    await wall.locator('.tiles').getByText('ARMED').waitFor()
    assert.equal(manual.length, 1)
    data.delayDisarm = 240
    await control.evaluate(() => window.dispatchEvent(new Event('blur')))
    await control.getByText(/5축 출력 OFF를 다시 확인/).waitFor()
    for (let i = 0; i < 50 && data.calls.at(-1)?.cmd !== 'disarm'; i++) await delay(30)
    assert.deepEqual(
      data.calls.map((p) => p.cmd),
      ['arm', 'disarm'],
    )
    await wall.locator('canvas').first().waitFor({ state: 'detached' })
    const denied = await observer.evaluate(
      async (session) =>
        (await fetch('/manual/gripper', { headers: { 'x-observe-session': session } })).status,
      key,
    )
    assert.equal(denied, 403)
    await click('로그아웃')
    if (!wall.isClosed()) await wall.waitForEvent('close')
    const popup = observer.waitForEvent('popup')
    await observer.getByRole('button', { name: '운영 현황 새 창' }).click()
    const second = await popup
    await second.locator('.tiles').waitFor()
    const closed = second.waitForEvent('close')
    await observer.reload()
    await closed
    assert.deepEqual(errors, [])
  },
)

test(
  '해제 확인 지연 시 두 영상은 유지하고 DISARM 후 조작자가 새로 ARM할 때까지 잠근다',
  { timeout: 16000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage()
    page.setDefaultTimeout(5000)
    await page.goto(data.origin)
    await enter(page)
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    await button('제어기·카메라 연결').click()
    await button('ARM').click()
    await page.getByText('방향 입력 대기').waitFor()
    data.slowReleaseCheck = true
    await button('팔꿈치 올림').hover()
    await page.mouse.down()
    await page.getByText('수동 명령 승인').waitFor()
    await page.mouse.up()
    await page.getByText('제어기 확인 중', { exact: true }).waitFor()
    assert.ok(await button('ARM').isDisabled())
    await page
      .locator('.manualSession')
      .getByText(/다시 ARM 필요/)
      .waitFor()
    assert.equal(await page.locator('canvas:visible').count(), 2)
    assert.ok(await button('팔꿈치 올림').isDisabled())
    assert.equal(data.calls.at(-1)?.cmd, 'disarm')
    assert.equal(data.calls.filter((row) => row.cmd === 'arm').length, 1)
    await button('ARM').click()
    await page.getByText('방향 입력 대기').waitFor()
    assert.equal(data.calls.at(-1)?.cmd, 'arm')
  },
)

test(
  'ARM 전 조회가 지연돼도 같은 조작 창과 영상을 유지하며 새 입력을 기다린다',
  { timeout: 15000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage()
    page.setDefaultTimeout(5000)
    const sockets: import('playwright-core').WebSocket[] = []
    page.on('websocket', (ws) => {
      if (ws.url() === data.url) sockets.push(ws)
    })
    await page.goto(data.origin)
    await enter(page)
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    await button('제어기·카메라 연결').click()
    await page.getByText('영상 수신 중').waitFor()
    data.readDelay = { '/status': 390 }
    await button('ARM').click()
    await page.getByText('제어기 확인 중', { exact: true }).waitFor()
    assert.ok(await button('ARM').isDisabled())
    await page
      .locator('.manualSession')
      .getByText(/명령 미전송/)
      .waitFor()
    assert.ok(await button('ARM').isEnabled())
    assert.equal(await page.locator('canvas:visible').count(), 2)
    assert.equal(sockets.length, 1)
    assert.equal(data.calls.length, 0)
    data.readDelay = null
    await button('ARM').click()
    await page.getByText('방향 입력 대기').waitFor()
    assert.deepEqual(
      data.calls.map((p) => p.cmd),
      ['arm'],
    )
  },
)

test(
  '수동 조작의 라이트 켜기·끄기는 ARM 없이 제어기 상태와 양쪽 영상을 유지한다',
  { timeout: 14000 },
  async (t) => {
    const data = await setup(t, { browser: true })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
    page.setDefaultTimeout(4000)
    await page.goto(data.origin)
    await enter(page)
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    const state = page.locator('.manualLight small')
    assert.ok(await button('라이트 켜기').isDisabled())
    await button('제어기·카메라 연결').click()
    await page.getByText('영상 수신 중').waitFor()
    await state.filter({ hasText: '꺼짐' }).waitFor()
    await button('라이트 켜기').click()
    await state.filter({ hasText: '켜짐' }).waitFor()
    assert.ok(await button('라이트 켜기').isDisabled())
    await button('라이트 끄기').click()
    await state.filter({ hasText: '꺼짐' }).waitFor()
    assert.deepEqual(data.calls, [{ action: 'on' }, { action: 'off' }])
    assert.equal(await page.locator('canvas:visible').count(), 2)
    assert.ok(await button('ARM').isEnabled())
    for (const width of [1366, 850, 380]) {
      await page.setViewportSize({ width, height: 768 })
      assert.ok(await page.locator('.manualLight').evaluate((e) => e.scrollWidth <= e.clientWidth))
    }
  },
)

test(
  '외부 영상 검출은 선택한 동안만 켜지고 원본 크기·응답 오류와 추론 지연은 조작과 분리된다',
  { timeout: 18000 },
  async (t) => {
    let mode: 'ready' | 'unavailable' | 'empty' | 'invalid' | 'slow' = 'ready'
    let calls = 0
    const data = await setup(t, {
      browser: true,
      detect: async () => {
        calls++
        if (mode === 'unavailable') return { status: 'unavailable' }
        if (mode === 'slow') await delay(560)
        const pillar = {
          label: 'pink_pillar' as const,
          score: 0.96,
          xywh: [120, 80, 52, 100] as [number, number, number, number],
        }
        return {
          status: 'ready',
          provider: 'CPUExecutionProvider',
          result: {
            modelSha256: 'a'.repeat(64),
            imageSize: mode === 'invalid' ? [1920, 1080] : [640, 480],
            controlEligible: false,
            boxes:
              mode === 'empty' ? [] : [pillar, { label: 'gripper', score: 0.89, xywh: [210, 100, 100, 45] }],
            pillar: mode === 'empty' ? null : pillar,
            pillarSource: mode === 'empty' ? 'missing' : 'yolo',
            timingMs: { total: 35, inference: 22 },
          },
        }
      },
    })
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage({ viewport: { width: 1366, height: 900 } })
    const errors: string[] = []
    page.on('pageerror', (e) => errors.push(e.message))
    page.setDefaultTimeout(3500)
    await page.goto(data.origin)
    data.externalSize = [640, 480]
    data.frames = {
      external: await page.evaluate(() => {
        const canvas = document.createElement('canvas')
        canvas.width = 640
        canvas.height = 480
        return canvas.toDataURL('image/jpeg').split(',')[1]
      }),
    }
    await enter(page)
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    await button('제어기·카메라 연결').click()
    await page.getByText('영상 수신 중').waitFor()
    assert.equal(calls, 0)
    const toggle = button('외부 영상 객체 검출')
    await toggle.click()
    const panel = page.getByRole('region', { name: '외부 영상 객체 검출' })
    await panel.getByText('96%', { exact: true }).waitFor()
    await panel.getByText('89%', { exact: true }).waitFor()
    assert.equal(await panel.locator('svg g').count(), 2)
    assert.equal(await panel.locator('svg g.pillar rect').first().getAttribute('y'), '80')
    assert.equal(await page.locator('.manualFeeds canvas:visible').count(), 2)
    await page.evaluate(() => {
      const original = CanvasRenderingContext2D.prototype.drawImage
      CanvasRenderingContext2D.prototype.drawImage = new Proxy(original, {
        apply(target, self, args) {
          if (self.canvas.closest('.matchedFrame') && !document.body.dataset.restored)
            throw Error('검출 캔버스 실패')
          return Reflect.apply(target, self, args)
        },
      })
    })
    await panel.getByText('분석 영상 표시 불가').waitFor()
    assert.equal(await panel.locator('svg g,dd').count(), 0)
    assert.equal(await page.locator('.manualFeeds canvas:visible').count(), 2)
    await page.evaluate(() => {
      document.body.dataset.restored = 'true'
    })
    mode = 'empty'
    await panel.getByText('미검출').first().waitFor()
    assert.equal(await panel.locator('svg g').count(), 0)
    mode = 'invalid'
    await panel.getByText('검출 결과 불일치').waitFor()
    mode = 'unavailable'
    await panel.getByText('추론 서버 연결 확인 필요').waitFor()
    mode = 'slow'
    await panel.getByText('검출 기한 초과').waitFor()
    assert.ok(await button('ARM').isEnabled())
    mode = 'ready'
    await panel.getByText('96%', { exact: true }).waitFor()
    await page.setViewportSize({ width: 390, height: 844 })
    await panel.getByText('96%', { exact: true }).waitFor()
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth))
    await toggle.click()
    await panel.waitFor({ state: 'detached' })
    await delay(250)
    const after = calls
    await delay(420)
    assert.equal(calls, after)
    assert.equal(data.calls.length, 0)
    assert.deepEqual(errors, [])
  },
)

test(
  '수동 조작을 끝낸 뒤 브라우저에서 양안을 재생하고 시도 하나를 저장한다',
  { timeout: 20000 },
  async (t) => {
    const { mkdtemp, rm } = await import('node:fs/promises')
    const { tmpdir } = await import('node:os')
    const { join } = await import('node:path')
    const directory = await mkdtemp(join(tmpdir(), 'ops-replay-browser-'))
    const data = await setup(t, { browser: true, recordings: directory })
    t.after(() => rm(directory, { recursive: true, force: true }))
    const browser = await chromium.launch({ channel: 'chrome', headless: true })
    t.after(() => browser.close())
    const page = await browser.newPage({ viewport: { width: 1280, height: 900 } })
    const errors: string[] = []
    page.on('pageerror', (error) => errors.push(error.message))
    page.setDefaultTimeout(6000)
    const button = (name: string) => page.getByRole('button', { name, exact: true })
    await page.goto(data.origin)
    await enter(page)
    await button('제어기·카메라 연결').click()
    await page.getByText('영상 수신 중', { exact: true }).waitFor()
    await delay(450)
    await button('ARM').click()
    await page.getByText('방향 입력 대기', { exact: true }).waitFor()
    await button('집게 닫기').hover()
    await page.mouse.down()
    await page.getByText('수동 명령 승인', { exact: true }).waitFor()
    await page.mouse.up()
    await page.getByText('방향 입력 대기', { exact: true }).waitFor()
    await button('DISARM').click()
    await page.getByText('조작 대기', { exact: true }).waitFor()
    await delay(1600)
    await button('시연 기록').click()
    await page.getByRole('region', { name: '선택한 조작 기록' }).waitFor()
    await page.getByText('데이터셋 후보로 자동 저장됨', { exact: false }).waitFor()
    assert.equal(await button('선택 구간 별도 저장').isVisible(), false)
    await page.getByText('구간 선택 및 결과 분류', { exact: true }).click()
    const slider = page.getByLabel('재생 위치')
    await slider.focus()
    await page.keyboard.press('End')
    await button('현재 위치를 끝으로').click()
    await slider.focus()
    await page.keyboard.press('Home')
    await button('재생').click()
    await page.getByRole('img', { name: '외부 카메라', exact: true }).waitFor()
    await page.getByRole('img', { name: '집게 카메라', exact: true }).waitFor()
    await button('일시 정지').click()
    await button('현재 위치를 시작으로').click()
    await page.getByLabel('시도 결과').selectOption('failure')
    await page.getByLabel('시도 메모').fill('모의 물체 파지 실패')
    await button('선택 구간 별도 저장').click()
    await page.getByText('데이터셋에 저장됨', { exact: false }).waitFor()
    await page.getByText('모의 물체 파지 실패', { exact: false }).waitFor()
    assert.deepEqual(errors, [])
  },
)

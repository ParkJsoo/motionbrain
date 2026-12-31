import { test } from 'node:test'
import assert from 'node:assert/strict'
import { createHash } from 'node:crypto'
import { createServer } from 'node:http'
import { buffer } from 'node:stream/consumers'
import { detectionSession } from '../server/application/detection.ts'
import { vision } from '../server/infrastructure/vision.ts'
import type { DetectionFrame } from '../server/domain/ports.ts'
import { listen } from './manualFixture.ts'

function frame(sequence = 0): DetectionFrame {
  return {
    sequence,
    deadline: performance.now() + 670,
    sourceMs: Date.now() - 20,
    bytes: Buffer.from('fixture'),
    size: [1920, 1080],
  }
}
test('관측 요청의 프레임과 모델, 크기, 제어 불가, 원본 영역을 대조하고 같은 영상은 한 번만 전송한다', async (t) => {
  const hash = 'a'.repeat(64)
  const model = {
    classes: ['pink_pillar', 'gripper'],
    controlEligible: false,
    modelSha256: hash,
    externalSize: [1920, 1080],
    previewSize: [640, 480],
    provider: 'CPUExecutionProvider',
    pipeline: 'single-frame-v1',
  }
  let count = 0,
    status = 200
  let changes: Record<string, unknown> = {}
  const port = await listen(
    t,
    createServer(async (req, res) => {
      res.setHeader('Content-Type', 'application/json')
      if (req.url === '/v1/model') return res.end(JSON.stringify(model))
      count++
      assert.equal(req.url, '/v1/detect')
      assert.equal(req.method, 'POST')
      assert.equal(req.headers.authorization, undefined)
      assert.equal(req.headers['x-preview-session'], undefined)
      const preview = req.headers['x-frame-profile'] === 'external-preview-v1'
      const id = req.headers['x-frame-id']
      const bytes = await buffer(req)
      assert.deepEqual(bytes, frame().bytes)
      res.statusCode = status
      res.end(
        JSON.stringify({
          sourceFrameId: id,
          detectionSourceFrameId: id,
          imageSize: preview ? model.previewSize : model.externalSize,
          imageSha256: createHash('sha256').update(bytes).digest('hex'),
          controlEligible: false,
          modelSha256: hash,
          boxes: [],
          pillar: null,
          pillarSource: 'missing',
          timingMs: { inference: 15, total: 20 },
          ...changes,
        }),
      )
    }),
  )
  const session = detectionSession(vision(port))
  t.after(() => session.close())
  const sample = frame()
  const first = session.start(sample)
  assert.equal(session.start(sample), first)
  assert.equal((await session.read(first))?.state.status, 'ready')
  assert.equal(count, 1)
  let i = 0
  const next = async () =>
    (await session.read(session.start({ ...frame(++i), size: [640, 480] })))?.state.status
  assert.equal(await next(), 'ready')
  assert.equal(await session.read(first), null)
  for (changes of [
    { sourceFrameId: 'wrong' },
    { detectionSourceFrameId: 'wrong' },
    { controlEligible: true },
    { modelSha256: 'b'.repeat(64) },
    { imageSha256: hash },
    { imageSize: [1920, 1080] },
    { boxes: [{ label: 'gripper', score: 0.9, xywh: [200, 300, 20, 181] }] },
  ]) {
    assert.equal(await next(), 'invalid')
  }
  changes = {}
  status = 429
  assert.equal(await next(), 'busy')
  status = 503
  assert.equal(await next(), 'unavailable')
  assert.equal(count, i + 1)
})
test('늦은 추론 결과를 다음 영상에 붙이지 않고 중복 요청과 종료 후 결과를 버린다', async () => {
  const gate = Promise.withResolvers<void>()
  let calls = 0
  const session = detectionSession(async () => {
    calls++
    await gate.promise
    return { status: 'unavailable' }
  })
  const first = session.read(session.start(frame()))
  const next = session.start(frame(1))
  assert.equal(next, null)
  assert.equal(calls, 1)
  gate.resolve()
  assert.equal((await first)?.state.status, 'unavailable')
  const last = session.read(session.start(frame(2)))
  session.close()
  assert.equal(await last, null)
})

test('벽시계가 되돌아가도 최초 영상 기한과 추론 처리 한도를 연장하지 않는다', async (t) => {
  let now = 1000
  t.mock.method(performance, 'now', () => now)
  let work = 0
  const session = detectionSession(async () => {
    now += work
    return { status: 'busy' }
  })
  const id = session.start({ ...frame(), deadline: 1020 })
  now = 1020
  assert.equal(await session.read(id), null)
  work = 451
  const late = session.start(frame(1))
  assert.equal((await session.read(late))?.state.status, 'expired')
  session.close()
})

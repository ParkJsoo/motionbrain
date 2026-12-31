import { createHash } from 'node:crypto'
import { z } from 'zod'
import { detectionResult, modelHash } from '../../contracts/detection.ts'
import type { Detect } from '../domain/ports.ts'

const modelSchema = z.object({
  modelSha256: modelHash,
  controlEligible: z.literal(false),
  pipeline: z.literal('single-frame-v1'),
  classes: z.tuple([z.literal('pink_pillar'), z.literal('gripper')]),
  provider: z.enum(['CPUExecutionProvider', 'CoreMLExecutionProvider']),
  externalSize: z.tuple([z.literal(1920), z.literal(1080)]),
  previewSize: z.tuple([z.literal(640), z.literal(480)]).optional(),
})
const identity = z.object({
  sourceFrameId: z.string(),
  detectionSourceFrameId: z.string(),
  imageSha256: modelHash,
})
async function json(response: Response): Promise<unknown> {
  const length = Number(response.headers.get('content-length'))
  if (!response.ok || !(length > 0 && length <= 65536) || response.headers.has('content-encoding')) {
    await response.body?.cancel()
    throw Error('추론 응답 확인 실패')
  }
  return response.json()
}

// Loopback only. No browser-supplied URL, credentials, device metadata or retries.
export function vision(port: number): Detect {
  if (!Number.isInteger(port) || port < 1 || port > 65535) return async () => ({ status: 'unavailable' })
  const base = 'http://127.0.0.1:' + port + '/v1/'
  return async (id, frame, signal) => {
    const options = { signal, redirect: 'error' as const }
    if (!frame.size) return { status: 'unsupported' }
    const preview = frame.size[0] === 640
    const info = modelSchema.safeParse(await json(await fetch(base + 'model', options)))
    if (!info.success) return { status: 'invalid' }
    const model = info.data
    if (preview && !model.previewSize) return { status: 'unsupported' }
    const hash = createHash('sha256').update(frame.bytes).digest('hex')
    const response = await fetch(base + 'detect', {
      ...options,
      method: 'POST',
      headers: {
        'Content-Type': 'image/jpeg',
        'X-Frame-Id': id,
        ...(preview ? { 'X-Frame-Profile': 'external-preview-v1' } : {}),
      },
      body: new Uint8Array(frame.bytes),
    })
    if (!response.ok) {
      await response.body?.cancel()
      if (response.status === 429) return { status: 'busy' }
      return { status: response.status === 422 ? 'invalid' : 'unavailable' }
    }
    const raw = await json(response)
    const source = identity.safeParse(raw)
    const parsed = detectionResult.safeParse(raw)
    if (
      !source.success ||
      source.data.sourceFrameId !== id ||
      source.data.detectionSourceFrameId !== id ||
      source.data.imageSha256 !== hash ||
      !parsed.success ||
      parsed.data.modelSha256 !== model.modelSha256 ||
      parsed.data.imageSize[0] !== frame.size[0] ||
      parsed.data.imageSize[1] !== frame.size[1]
    ) {
      return { status: 'invalid' }
    }
    return { status: 'ready', provider: model.provider, result: parsed.data }
  }
}

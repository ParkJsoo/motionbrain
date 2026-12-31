import { z } from 'zod'

export const imageSize = z.union([
  z.tuple([z.literal(1920), z.literal(1080)]),
  z.tuple([z.literal(640), z.literal(480)]),
])
export type ImageSize = z.infer<typeof imageSize>
export const detectionBox = z.strictObject({
  label: z.enum(['pink_pillar', 'gripper']),
  score: z.number().min(0).max(1),
  xywh: z.tuple([
    z.number().nonnegative(),
    z.number().nonnegative(),
    z.number().positive(),
    z.number().positive(),
  ]),
})
export type DetectionBox = z.infer<typeof detectionBox>
export const modelHash = z.string().regex(/^[0-9a-f]{64}$/)
export const detectionResult = z
  .object({
    imageSize,
    modelSha256: modelHash,
    controlEligible: z.literal(false),
    boxes: z.array(detectionBox).max(64),
    pillar: detectionBox.nullable(),
    pillarSource: z.enum(['missing', 'ambiguous_or_rejected', 'yolo', 'yolo_color']),
    timingMs: z.object({ inference: z.number().nonnegative(), total: z.number().nonnegative() }),
  })
  .refine(({ imageSize: [width, height], boxes, pillar, pillarSource }) => {
    if (Boolean(pillar) !== ['yolo', 'yolo_color'].includes(pillarSource)) return false
    if (pillar && (pillar.label !== 'pink_pillar' || !boxes.some((b) => b.label === 'pink_pillar')))
      return false
    return (pillar ? [...boxes, pillar] : boxes).every(
      ({ xywh: [x, y, w, h] }) => x + w <= width && y + h <= height,
    )
  })
export type DetectionResult = z.infer<typeof detectionResult>
export const detectionState = z.discriminatedUnion('status', [
  z.object({ status: z.enum(['busy', 'unavailable', 'invalid', 'expired', 'unsupported']) }),
  z.object({
    status: z.literal('ready'),
    provider: z.enum(['CPUExecutionProvider', 'CoreMLExecutionProvider']),
    result: detectionResult,
  }),
])
export type DetectionState = z.infer<typeof detectionState>
export const detectionPacket = z.strictObject({
  id: z.uuid(),
  sequence: z.int().nonnegative(),
  sourceMs: z.int().positive(),
  state: detectionState,
})

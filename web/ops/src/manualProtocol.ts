import { z } from 'zod'

export const joints = [
  { joint: 'gripper', name: '집게', actions: ['open', 'close'], labels: ['열기', '닫기'] },
  { joint: 'wrist', name: '손목', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'elbow', name: '팔꿈치', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'shoulder', name: '어깨', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'base', name: '베이스', actions: ['left', 'right'], labels: ['왼쪽', '오른쪽'] },
]

const axis = z.int().min(1).max(5)
const percent = z.int().min(1).max(100)
export const manualInput = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('arm'), ticket: z.uuid() }),
  z.strictObject({ type: z.literal('press'), ticket: z.uuid(), id: z.uuid(), axis, side: z.int().min(0).max(1) }),
  z.strictObject({ type: z.literal('pulse'), ticket: z.uuid(), held: z.uuid().nullable(), percent }),
  z.strictObject({ type: z.enum(['release', 'stop', 'disarm']) }),
])
export const manualView = z.strictObject({
  ticket: z.uuid(),
  phase: z.enum(['idle', 'arming', 'armed', 'pressing', 'running', 'releasing', 'ending', 'failed', 'recovery']),
  axis: axis.nullable(),
  reading: z.strictObject({
    state: z.enum(['ARMED', 'IDLE']), off: z.boolean(),
    pwm: z.array(z.int().min(-255).max(255)).length(5), angle: z.number().nullable(),
  }).nullable(),
})
export type ManualView = z.infer<typeof manualView>

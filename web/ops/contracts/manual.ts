import { z } from 'zod'

export const joints = [
  { joint: 'gripper', name: '집게', actions: ['open', 'close'], labels: ['열기', '닫기'] },
  { joint: 'wrist', name: '손목', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'elbow', name: '팔꿈치', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'shoulder', name: '어깨', actions: ['up', 'down'], labels: ['올림', '내림'] },
  { joint: 'base', name: '베이스', actions: ['left', 'right'], labels: ['왼쪽', '오른쪽'] },
]

export const cameraNames = { external: '외부 카메라', gripper: '집게 위 카메라' }
export const cameraLimitMs = 690
export type Camera = keyof typeof cameraNames
const displayed = z.strictObject({ external: z.uuid().nullable(), gripper: z.uuid().nullable() })
export type Displayed = z.infer<typeof displayed>
const entry = z.strictObject({
  id: z.int(),
  at: z.int(),
  action: z.string(),
  detail: z.string(),
  kind: z.enum(['sent', 'accepted', 'verified', 'fault', 'session']),
})
export type ManualEntry = z.infer<typeof entry>

const axis = z.int().min(1).max(5)
const percent = z.int().min(1).max(100)
export const manualInput = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('preview') }),
  z.strictObject({ type: z.literal('light'), ticket: z.uuid(), on: z.boolean() }),
  z.strictObject({ type: z.literal('arm'), ticket: z.uuid() }),
  z.strictObject({
    type: z.literal('press'),
    ticket: z.uuid(),
    id: z.uuid(),
    axis,
    side: z.int().min(0).max(1),
  }),
  z.strictObject({
    type: z.literal('pulse'),
    ticket: z.uuid(),
    held: z.uuid().nullable(),
    percent,
    displayed,
  }),
  z.strictObject({ type: z.enum(['release', 'stop', 'disarm']) }),
])
export type ManualInput = z.infer<typeof manualInput>
export const manualView = z.strictObject({
  ticket: z.uuid(),
  mediaKey: z.uuid(),
  cameras: z.enum(['off', 'started', 'failed']),
  cameraFault: z.string(),
  inputRejected: z.boolean(),
  holdReason: z.string(),
  recordingNotice: z.string().optional(),
  recordingPhase: z.enum(['capturing', 'finishing']).optional(),
  displayConfirmed: z.boolean(),
  entries: z.array(entry),
  phase: z.enum([
    'idle',
    'arming',
    'armed',
    'pressing',
    'running',
    'releasing',
    'ending',
    'failed',
    'recovery',
    'checking',
    'lighting',
  ]),
  axis: axis.nullable(),
  reading: z
    .strictObject({
      state: z.enum(['ARMED', 'IDLE']),
      light: z.boolean().nullable(),
      off: z.boolean(),
      pwm: z.array(z.int().min(-255).max(255)).length(5),
      angle: z.number().nullable(),
    })
    .nullable(),
})
export type ManualView = z.infer<typeof manualView>

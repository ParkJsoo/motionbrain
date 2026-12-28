// 관측 전용. 모든 시간은 같은 기록의 첫 검사 시각 기준 ms다.
type Frame = {
  frameId: string
  earliestMs: number
  latestMs: number
  image: string
}

type Detection = {
  sourceFrameId: string
  detectionSourceFrameId: string
  box: [number, number, number, number]
}

export type Observation = {
  side: Frame
  near: Frame
  checkedMs: number
  ageMs: number
  skewMs: number
  late: boolean
  ambiguous: boolean
  detection: Detection | null
}

export const limit = 690
export const maxBytes = 12 * 1024 * 1024

function object(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw Error('기록 형식을 확인하세요.')
  return value as Record<string, unknown>
}

function finite(value: unknown): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || Math.abs(value) > 86400000) {
    throw Error('상대 시각이 유효하지 않습니다.')
  }
  return value
}

function frame(value: unknown, checked: number): Frame {
  const { frameId, image, earliestMs, latestMs } = object(value)
  if (typeof frameId !== 'string' || !/^[a-zA-Z0-9:_-]{1,120}$/.test(frameId) ||
      typeof image !== 'string' || !/^data:image\/jpeg;base64,[A-Za-z0-9+/]+={0,2}$/.test(image)) {
    throw Error('카메라 식별자 또는 내장 JPEG가 누락되었습니다.')
  }
  const start = finite(earliestMs), end = finite(latestMs)
  if (start > end || end > checked) throw Error('촬영과 검사 시각의 순서를 확인하세요.')
  return { frameId, image, earliestMs: start, latestMs: end }
}

function matchedBox(value: unknown, side: Frame): Detection | null {
  if (!value || typeof value !== 'object') return null
  const { sourceFrameId, detectionSourceFrameId, box, displayHeld, stale } = value as Record<string, unknown>
  if (sourceFrameId !== side.frameId || detectionSourceFrameId !== side.frameId ||
      displayHeld !== false || stale !== false || !Array.isArray(box) || box.length !== 4 ||
      !box.every(n => Number.isFinite(n) && n >= 0 && n <= 1)) return null
  const [x, y, w, h] = box
  if (w <= 0 || h <= 0 || x + w > 1 || y + h > 1) return null
  return { sourceFrameId, detectionSourceFrameId, box: [x, y, w, h] }
}

export function parseObservations(value: unknown): Observation[] {
  const { schema, pairs } = object(value)
  if (schema !== 'motionbrain.ops.observe.v1' || !Array.isArray(pairs) || !pairs.length || pairs.length > 32) {
    throw Error('관측 기록 1~32쌍을 선택하세요.')
  }
  const seen = new Set<string>()
  let previous = -Infinity
  return pairs.map(raw => {
    const pair = object(raw)
    const checkedMs = finite(pair.checkedMs)
    const side = frame(pair.side, checkedMs), near = frame(pair.near, checkedMs)
    if (previous >= checkedMs || seen.has(side.frameId) || seen.has(near.frameId) || side.frameId === near.frameId) {
      throw Error('중복 프레임 또는 역순 검사 기록입니다.')
    }
    previous = checkedMs
    seen.add(side.frameId)
    seen.add(near.frameId)
    const first = Math.min(side.earliestMs, near.earliestMs)
    const ageMs = checkedMs - first
    const skewMs = Math.max(side.latestMs, near.latestMs) - first
    const late = ageMs > limit || skewMs > limit
    if (pair.fresh !== !late) throw Error('저장된 시간 판정과 관측 시각이 일치하지 않습니다.')
    if (typeof pair.ambiguous !== 'boolean') throw Error('판독 주석을 확인하세요.')
    return {
      side, near, checkedMs, ageMs, skewMs, late, ambiguous: pair.ambiguous,
      detection: late ? null : matchedBox(pair.detection, side),
    }
  })
}

export function reasons(pair: Observation) {
  const items = []
  if (pair.late) items.push('관측 시간 초과')
  if (pair.ambiguous) items.push('집게 턱끝 판독 모호')
  return items
}

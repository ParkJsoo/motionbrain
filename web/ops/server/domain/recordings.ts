import type {
  AppliedOutput,
  Attempt,
  ClockSample,
  CommandEvent,
  FrameIndex,
  OutputCursor,
  Recording,
  TimedOutput,
} from '../../contracts/recordings.ts'

export type OutputPage = {
  bootId: string
  dropped: number
  oldestSequence: number
  latestSequence: number
  gap: boolean
  hasMore: boolean
  entries: AppliedOutput[]
}
export type ReadOutputs = (after: number, signal: AbortSignal) => Promise<OutputPage>
export type SavedFrame = FrameIndex & { jpeg: Uint8Array }
export type RecordWrite =
  | { type: 'start'; recording: Recording }
  | { type: 'frame'; id: string; frame: SavedFrame }
  | { type: 'command'; id: string; command: CommandEvent }
  | { type: 'clock'; id: string; clock: ClockSample }
  | { type: 'cursor'; id: string; cursor: OutputCursor }
  | { type: 'outputs'; id: string; entries: AppliedOutput[] }
  | { type: 'end'; id: string; to: number; issues: string[] }

export interface Archive {
  write(write: RecordWrite): boolean
  list(): Promise<Recording[]>
  detail(id: string): Promise<string | null>
  fault(id: string): string | undefined
  frame(id: string, view: FrameIndex['view'], sequence: number): Promise<Uint8Array | null>
  save(id: string, attempt: Attempt, actor: string): Promise<string | null>
  close(): void
}

export const leadMs = 1000
export const tailMs = 1000
export const viewGapMs = 690
export const maxDurationMs = 20 * 60_000
export const maxRecordingBytes = 512 * 1024 * 1024

// AVR-style uint32 milliseconds are retained verbatim. Map against the
// nearest real controller clock observations, with RTT and drift bounds.
export function alignOutputs(entries: AppliedOutput[], clocks: ClockSample[]): TimedOutput[] {
  const origin = clocks[0]?.atMs ?? 0
  const relative = (at: number) => (at - origin) | 0
  const samples = clocks
    .map((clock) => ({ ...clock, relative: relative(clock.atMs) }))
    .sort((a, b) => a.relative - b.relative)
  return entries.map((entry) => {
    let from = -Infinity
    let to = Infinity
    const at = relative(entry.atMs)
    let low = 0
    let high = samples.length
    while (low < high) {
      const mid = Math.floor((low + high) / 2)
      if (samples[mid].relative < at - 10_000) low = mid + 1
      else high = mid
    }
    for (let i = low; i < samples.length && samples[i].relative <= at + 10_000; i++) {
      const clock = samples[i]
      const delta = at - clock.relative
      // Millisecond quantization and a conservative 2 ms/s oscillator allowance.
      const padding = 2 + Math.ceil(Math.abs(delta) / 500)
      from = Math.max(from, clock.sentAt + delta - padding)
      to = Math.min(to, clock.receivedAt + delta + padding)
    }
    return {
      ...entry,
      from: Number.isFinite(from) && from <= to ? from : null,
      to: Number.isFinite(to) && from <= to ? to : null,
    }
  })
}

export function hasVideoCoverage(frames: FrameIndex[], from: number, to: number) {
  return (['external', 'gripper'] as const).every((view) => {
    const rows = frames.filter(
      (row) => row.view === view && row.at >= from - viewGapMs && row.at <= to + viewGapMs,
    )
    const first = rows[0]
    const last = rows.at(-1)
    return (
      !!first &&
      !!last &&
      rows.some((row) => row.at >= from && row.at <= to) &&
      first.at <= from + viewGapMs &&
      last.at >= to - viewGapMs &&
      rows.every(
        (row, i) =>
          i === 0 || (row.sequence === rows[i - 1].sequence + 1 && row.at - rows[i - 1].at < viewGapMs),
      )
    )
  })
}

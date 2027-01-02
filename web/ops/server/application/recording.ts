import { randomUUID } from 'node:crypto'
import { leadMs, tailMs, maxDurationMs, maxRecordingBytes } from '../domain/recordings.ts'
import type { Archive, ReadOutputs, RecordWrite, SavedFrame } from '../domain/recordings.ts'
import type { ClockSample, CommandEvent, OutputCursor } from '../../contracts/recordings.ts'

const initialCursor = 0xffffffff

export function recordingSession(archive: Archive, read: ReadOutputs, actor: string, canPoll: () => boolean) {
  const recent: SavedFrame[] = []
  let current:
    | {
        id: string
        from: number
        armAt: number
        wallOrigin: number
        endAt?: number
        finishBy?: number
        issues: Set<string>
        bytes: number
        caughtUp: boolean
        resolve?: () => void
      }
    | undefined
  let cursor: number | undefined
  let boot: string | undefined
  let baseline: OutputCursor | undefined
  let lastClock: ClockSample | undefined
  let pending: AbortController | undefined
  let nextRead = 0
  let timer: NodeJS.Timeout | undefined
  let closed = false
  let notice = ''

  function write(build: (id: string) => RecordWrite) {
    if (!current) return
    try {
      if (archive.write(build(current.id))) return
    } catch {
      // Recording must never interrupt manual control, especially a STOP.
    }
    current.issues.add('저장 대기열 초과 또는 저장소 오류')
    notice = '시연 기록 저장 오류'
  }

  function saveFrame(frame: SavedFrame) {
    if (!current || frame.at < current.from || frame.at > (current.endAt ?? Infinity)) return
    if (current.bytes + frame.jpeg.byteLength > maxRecordingBytes) {
      current.issues.add('기록 용량 한도 초과')
      notice = '시연 기록 용량 한도 초과'
      return
    }
    current.bytes += frame.jpeg.byteLength
    write((id) => ({ type: 'frame', id, frame }))
  }

  function interruptRead() {
    pending?.abort()
    pending = undefined
  }

  function complete() {
    if (!current) return
    clearTimeout(timer)
    interruptRead()
    const { endAt, issues, caughtUp } = current
    if (!caughtUp) issues.add('종료 시 제어기 출력 순번 미확인')
    write((id) => ({ type: 'end', id, to: endAt ?? Date.now(), issues: [...issues] }))
    notice = issues.size ? '일부 시연 기록이 누락됐습니다.' : ''
    current.resolve?.()
    current = undefined
    nextRead = 0
  }

  function tick(allowRead = true) {
    const mono = performance.now()
    const now = Date.now()
    if (current && Math.abs(now - (current.wallOrigin + mono)) > 50) {
      current.issues.add('호스트 시계 변경')
    }
    if (current && !current.endAt && mono - (current.armAt - current.wallOrigin) >= maxDurationMs) {
      current.issues.add('기록 시간 한도 초과')
      complete()
      notice = '시연 기록 시간 한도 초과'
    }
    if (current?.finishBy && mono >= current.finishBy) return complete()
    if (!allowRead || (!current && (closed || !recent.length)) || pending || mono < nextRead) return
    const capture = current
    const after = cursor ?? (capture ? 0 : initialCursor)
    const control = new AbortController()
    pending = control
    nextRead = mono + (capture ? 180 : 1000)
    if (capture) capture.caughtUp = false
    void read(after, control.signal)
      .then((page) => {
        if (control.signal.aborted || current !== capture) return
        if (boot && boot !== page.bootId) {
          capture?.issues.add('제어기 부팅 변경')
          throw Error('boot changed')
        }
        boot = page.bootId
        const checkpoint: OutputCursor = {
          stage: 'baseline',
          bootId: page.bootId,
          sequence: page.latestSequence,
          dropped: page.dropped,
          sentAt: now,
          receivedAt: Date.now(),
        }
        if (!capture) {
          cursor = page.latestSequence
          baseline = checkpoint
          return
        }
        if (cursor === undefined) capture.issues.add('ARM 전 출력 순번 미확인')
        if (page.gap || (page.oldestSequence > after + 1 && after !== initialCursor)) {
          capture.issues.add('제어기 출력 순번 누락')
        }
        if (page.latestSequence < after) throw Error('cursor regressed')
        const first = Math.max(after + 1, page.oldestSequence)
        const count = Math.min(8, Math.max(0, page.latestSequence - first + 1))
        if (
          page.entries.length !== count ||
          page.entries.some((entry, i) => entry.sequence !== first + i) ||
          page.hasMore !== (count > 0 && first + count - 1 < page.latestSequence)
        ) {
          capture.issues.add('제어기 출력 페이지 불일치')
          throw Error('invalid output page')
        }
        if (page.entries.length) {
          write((id) => ({ type: 'outputs', id, entries: page.entries }))
          cursor = page.entries.at(-1)?.sequence
        } else cursor = page.latestSequence
        capture.caughtUp = !page.hasMore
        if (page.hasMore) nextRead = 0
        if (capture.endAt && checkpoint.sentAt >= capture.endAt && capture.caughtUp) {
          write((id) => ({ type: 'cursor', id, cursor: { ...checkpoint, stage: 'terminal' } }))
          baseline = checkpoint
          complete()
        }
      })
      .catch(() => {
        // Keep the cursor across a transient read failure. The ring will tell
        // us if the next successful page can still cover every output change.
      })
      .finally(() => {
        if (pending === control) pending = undefined
      })
  }

  return {
    frame(frame: SavedFrame) {
      if (closed) return
      recent.push(frame)
      while (recent.length > 48 || (recent[0] && recent[0].at < Date.now() - leadMs - 200)) recent.shift()
      saveFrame(frame)
      if (!current && cursor === undefined && canPoll()) tick()
    },
    clock(clock: ClockSample) {
      if (boot && boot !== clock.bootId) current?.issues.add('제어기 부팅 변경')
      lastClock = clock
      write((id) => ({ type: 'clock', id, clock }))
    },
    command(command: CommandEvent) {
      write((id) => ({ type: 'command', id, command }))
    },
    start() {
      if (current?.endAt) {
        current.issues.add('다음 ARM으로 종료 영상 단축')
        complete()
      }
      interruptRead()
      const armAt = Date.now()
      const both = ['external', 'gripper'].map(
        (view) => recent.find((frame) => frame.view === view)?.at ?? armAt,
      )
      const from = Math.max(armAt - leadMs, ...both)
      current = {
        id: randomUUID(),
        from,
        armAt,
        wallOrigin: armAt - performance.now(),
        issues: new Set(),
        bytes: 0,
        caughtUp: false,
      }
      notice = ''
      if (!baseline || armAt - baseline.receivedAt > 2000 || cursor !== baseline.sequence) {
        current.issues.add('ARM 전 출력 순번 미확인')
        baseline = undefined
        cursor = undefined
      }
      write((id) => ({
        type: 'start',
        recording: {
          id,
          from,
          armAt,
          to: null,
          actor,
          status: 'recording',
          issues: [],
          candidate: null,
          attempts: [],
        },
      }))
      if (baseline) {
        const checkpoint = baseline
        write((id) => ({ type: 'cursor', id, cursor: checkpoint }))
      }
      for (const frame of recent) saveFrame(frame)
      const initialClock = lastClock
      if (initialClock) write((id) => ({ type: 'clock', id, clock: initialClock }))
      nextRead = 0
    },
    finish(off: boolean, cause = '') {
      if (!current) return
      if (cause) current.issues.add(cause)
      if (!off) current.issues.add('종료 시 5축 OFF 미확인')
      if (closed) current.issues.add('조작 연결 종료로 종료 영상 단축')
      if (current.endAt) {
        if (closed) current.endAt = Math.min(current.endAt, Date.now())
        return
      }
      current.endAt = Date.now() + (closed ? 0 : tailMs)
      current.finishBy = performance.now() + (closed ? 0 : tailMs) + 1500
      nextRead = 0
      function drain() {
        tick(canPoll())
        if (current?.endAt) timer = setTimeout(drain, 180)
      }
      // Leave the control request path before starting the final read.
      timer = setTimeout(drain, 40)
    },
    disconnect() {
      closed = true
      recent.length = 0
      if (current?.endAt) {
        const now = Date.now()
        if (current.endAt > now) current.issues.add('조작 연결 종료로 종료 영상 단축')
        current.endAt = Math.min(current.endAt, now)
      }
      interruptRead()
    },
    closeUnverified(cause: string) {
      if (!current) return
      current.issues.add(cause)
      current.issues.add('종료 시 5축 OFF 미확인')
      current.caughtUp = false
      current.endAt = Math.min(current.endAt ?? Infinity, Date.now())
      complete()
    },
    finishAndWait(off: boolean, cause = '') {
      if (!current) return Promise.resolve()
      const done = new Promise<void>((resolve) => {
        if (current) current.resolve = resolve
      })
      this.finish(off, cause)
      return done
    },
    tick,
    interruptRead,
    get phase() {
      return current ? (current.endAt ? ('finishing' as const) : ('capturing' as const)) : undefined
    },
    get notice() {
      return (current && archive.fault(current.id)) || notice
    },
  }
}

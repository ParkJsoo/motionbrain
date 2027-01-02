import { useEffect, useMemo, useState } from 'react'
import type { Attempt, FrameIndex, Recording, RecordingDetail } from '../../contracts/recordings'
import { Button, Select, TextField } from '../shared/ui/controls'
import { stamp } from '../shared/time'
import '../recordings.css'

const outcomes: Record<Attempt['outcome'], string> = {
  success: '성공',
  failure: '실패',
  intervention: '사람 개입',
  unknown: '판정 보류',
}
const cameraNames = { external: '외부 카메라', gripper: '집게 카메라' }
const candidateStatus = {
  pending: '데이터셋 후보 저장 중',
  saved: '데이터셋 후보로 자동 저장됨 · 결과 미분류',
  failed: '데이터셋 후보 자동 저장 실패',
}
const statuses = { complete: '기록 완료', partial: '일부 기록 누락', recording: '기록 중' }

async function recordingRequest(path: string, access: string, signal?: AbortSignal, payload?: Attempt) {
  const headers: Record<string, string> = { 'X-Recordings-Key': access }
  if (payload) headers['Content-Type'] = 'application/json'
  const response = await fetch('/recordings' + path, {
    headers,
    signal,
    method: payload ? 'POST' : 'GET',
    body: payload ? JSON.stringify(payload) : undefined,
    cache: 'no-store',
    redirect: 'error',
  })
  if (!response.ok) {
    const value = await response.json().catch(() => null)
    throw Error(value?.error || '저장된 기록을 불러올 수 없습니다.')
  }
  return response
}

function offset(at: number, start: number) {
  return ((at - start) / 1000).toFixed(2) + '초'
}

function nearest(frames: FrameIndex[], at: number) {
  let low = 0
  let high = frames.length
  while (low < high) {
    const mid = Math.floor((low + high) / 2)
    if (frames[mid].at <= at) low = mid + 1
    else high = mid
  }
  const frame = frames[low - 1]
  return frame && at - frame.at < 690 ? frame : undefined
}

function ReplayImage({
  access,
  id,
  view,
  frame,
  start,
  at,
}: {
  access: string
  id: string
  view: FrameIndex['view']
  frame?: FrameIndex
  start: number
  at: number
}) {
  const [shown, setShown] = useState<{ url: string; stamp: number; ingress: number }>()
  const ingress = frame?.ingressMs ?? 0
  const sequence = frame?.sequence
  const frameAt = frame?.at
  useEffect(() => {
    if (sequence === undefined || frameAt === undefined) return
    const stop = new AbortController()
    recordingRequest('/' + id + '/frame/' + view + '/' + sequence, access, stop.signal)
      .then((response) => response.blob())
      .then((blob) => {
        if (!stop.signal.aborted) setShown({ url: URL.createObjectURL(blob), stamp: frameAt, ingress })
      })
      .catch(() => {})
    return () => stop.abort()
  }, [access, frameAt, id, ingress, sequence, view])
  useEffect(
    () => () => {
      if (shown) URL.revokeObjectURL(shown.url)
    },
    [shown],
  )
  const visible = shown && frame && shown.stamp <= at && at - shown.stamp < 690
  const captureTime =
    visible &&
    (view === 'gripper'
      ? offset(shown.stamp, start) + ' ~ ' + offset(shown.stamp + shown.ingress + 1, start)
      : offset(shown.stamp, start))
  return (
    <figure className="replayCamera">
      <figcaption>
        {cameraNames[view]} <span>{captureTime || '프레임 없음'}</span>
      </figcaption>
      <div>{visible && <img src={shown.url} alt={cameraNames[view]} />}</div>
    </figure>
  )
}

function Replay({
  data,
  access,
  refresh,
}: {
  data: RecordingDetail
  access: string
  refresh(): Promise<void>
}) {
  const { recording: row, frames, commands, outputs } = data
  const end = row.to ?? row.from
  const [at, seek] = useState(row.from)
  const [origin, setOrigin] = useState<{ at: number; started: number } | null>(null)
  const playing = origin !== null
  const pause = () => setOrigin(null)
  const [from, setFrom] = useState(row.from)
  const [to, setTo] = useState(end)
  const [outcome, setOutcome] = useState<Attempt['outcome']>('unknown')
  const [note, setNote] = useState('')
  const [saving, setSaving] = useState(false)
  const [notice, setNotice] = useState('')
  useEffect(() => {
    if (!origin) return
    const timer = window.setInterval(() => {
      const now = Math.min(end, origin.at + Math.round(performance.now() - origin.started))
      seek(now)
      if (now >= end) setOrigin(null)
    }, 90)
    return () => window.clearInterval(timer)
  }, [origin, end])
  const views = useMemo(
    () => ({
      external: frames.filter((frame) => frame.view === 'external'),
      gripper: frames.filter((frame) => frame.view === 'gripper'),
    }),
    [frames],
  )
  const changes = outputs.filter((edge) => edge.from !== null && edge.to !== null)
  const pwm: (number | null)[] = row.status === 'partial' ? Array(5).fill(null) : Array(5).fill(0)
  if (row.status === 'complete') {
    for (const edge of changes) {
      if (edge.to !== null && edge.to <= at) pwm[edge.motor - 1] = edge.pwm
      else if (edge.from !== null && edge.from <= at) pwm[edge.motor - 1] = null
    }
  }
  const nearby = [
    ...commands.map((command) => ({
      at: command.at,
      label: command.action,
      key: [command.request, command.at, command.kind, command.action, command.detail].join(':'),
      value: command.detail,
    })),
    ...changes.map((edge) => ({
      at: edge.from ?? Infinity,
      key: 'out:' + edge.sequence,
      label: 'M' + edge.motor + ' PWM ' + edge.pwm,
      value:
        offset(edge.from ?? at, row.from) +
        ' ~ ' +
        offset(edge.to ?? at, row.from) +
        (edge.reason === 'forced_off' ? ' · 강제 OFF' : ''),
    })),
  ]
    .filter((item) => Math.abs(item.at - at) <= 1000)
    .sort((a, b) => a.at - b.at)
  function jump(value: number) {
    pause()
    seek(Math.max(row.from, Math.min(end, value)))
  }
  async function save() {
    setSaving(true)
    pause()
    try {
      const result = await (
        await recordingRequest('/' + row.id + '/attempts', access, undefined, { from, to, outcome, note })
      ).json()
      setNotice('데이터셋에 저장됨 · ' + result.id)
      await refresh()
    } catch (error) {
      setNotice(error instanceof Error ? error.message : '데이터셋 저장 실패')
    } finally {
      setSaving(false)
    }
  }
  return (
    <section className="replayPanel" aria-label="선택한 조작 기록">
      <div className="replayTitle">
        <h3>
          {stamp(row.armAt, true)} · {row.actor}
        </h3>
        <span data-partial={row.status === 'partial'}>{statuses[row.status]}</span>
      </div>
      {row.candidate && (
        <output className="replayCandidate" data-partial={row.candidate === 'failed'}>
          {candidateStatus[row.candidate]}
        </output>
      )}
      {row.issues.length > 0 && <p className="replayIssues">{row.issues.join(' · ')}</p>}
      <div className="replayCameras">
        {(['external', 'gripper'] as const).map((view) => (
          <ReplayImage
            key={view}
            id={row.id}
            view={view}
            access={access}
            frame={nearest(views[view], at)}
            start={row.from}
            at={at}
          />
        ))}
      </div>
      <div className="replaySeek">
        <Button
          onClick={() => {
            if (playing) return pause()
            const start = at >= end ? row.from : at
            seek(start)
            setOrigin({ at: start, started: performance.now() })
          }}
        >
          {playing ? '일시 정지' : '재생'}
        </Button>
        <input
          type="range"
          aria-label="재생 위치"
          min={row.from}
          max={end}
          step={1}
          value={at}
          onChange={(event) => jump(Number(event.currentTarget.value))}
        />
        <span>
          {offset(at, row.from)} / {offset(end, row.from)}
        </span>
      </div>
      <section className="replayOutputs" aria-label="현재 위치의 5축 적용 PWM">
        {pwm.map((value, index) => (
          <span key={'M' + (index + 1)}>
            M{index + 1} <b>{value ?? '—'}</b>
          </span>
        ))}
      </section>
      <div className="replayEvents">
        <h4>
          현재 위치 전후 1초의 명령·출력{' '}
          <small>
            {commands.length} 이벤트 · {outputs.length} PWM 변경
          </small>
        </h4>
        {nearby.length ? (
          <ul>
            {nearby.map((item) => (
              <li key={item.key}>
                <time>{offset(item.at, row.from)}</time> <b>{item.label}</b> <span>{item.value}</span>
              </li>
            ))}
          </ul>
        ) : (
          <p>이 구간에 명령·출력 변경이 없습니다.</p>
        )}
      </div>
      {changes.length < outputs.length && (
        <details className="replayEvents">
          <summary>시각 정렬이 불확실한 PWM 변경 {outputs.length - changes.length}건</summary>
          <ul>
            {outputs
              .filter((edge) => edge.from === null || edge.to === null)
              .map((edge) => (
                <li key={edge.sequence}>
                  #{edge.sequence} · 부팅 후 {edge.atMs}ms · M{edge.motor} PWM {edge.pwm}
                </li>
              ))}
          </ul>
        </details>
      )}
      <details className="replayAttempt">
        <summary>구간 선택 및 결과 분류</summary>
        <form
          className="replayAttemptForm"
          onSubmit={(event) => {
            event.preventDefault()
            void save()
          }}
        >
          <div className="replayActions">
            <Button
              onClick={() => {
                pause()
                setFrom(at)
              }}
            >
              현재 위치를 시작으로
            </Button>
            <Button
              onClick={() => {
                pause()
                setTo(at)
              }}
            >
              현재 위치를 끝으로
            </Button>
            <span>
              {offset(from, row.from)} ~ {offset(to, row.from)}
            </span>
          </div>
          <div className="replayActions">
            <Select
              label="시도 결과"
              value={outcome}
              onChange={(event) => setOutcome(event.target.value as Attempt['outcome'])}
            >
              {Object.entries(outcomes).map(([value, label]) => (
                <option key={value} value={value}>
                  {label}
                </option>
              ))}
            </Select>
            <TextField
              label="시도 메모"
              placeholder="시도 메모"
              value={note}
              maxLength={300}
              onChange={(event) => setNote(event.target.value)}
            />
            <Button variant="primary" type="submit" disabled={saving || from >= to || to - from > 120_000}>
              {saving ? '저장 중' : '선택 구간 별도 저장'}
            </Button>
          </div>
          <output aria-live="polite">
            {notice || (to - from > 120_000 ? '시도 구간은 최대 120초입니다.' : '')}
          </output>
          {row.attempts.length > 0 && (
            <ul aria-label="저장한 시도">
              {row.attempts.map((item) => (
                <li key={item.id}>
                  <Button
                    onClick={() => {
                      setFrom(item.from)
                      setTo(item.to)
                      jump(item.from)
                    }}
                  >
                    {offset(item.from, row.from)} ~ {offset(item.to, row.from)}
                  </Button>{' '}
                  {outcomes[item.outcome]} {item.note}
                </li>
              ))}
            </ul>
          )}
        </form>
      </details>
    </section>
  )
}

export function Recordings({ access }: { access: string }) {
  const [rows, setRows] = useState<Recording[]>([])
  const [selected, select] = useState('')
  const [detail, setDetail] = useState<RecordingDetail>()
  const [error, setError] = useState('')
  const [revision, setRevision] = useState(0)
  const [listRevision, refreshList] = useState(0)
  const waiting = rows.some((row) => row.candidate === 'pending' || row.status === 'recording')
  const selectedRow = rows.find((row) => row.id === selected)
  useEffect(() => {
    if (!waiting) return
    const timer = setInterval(() => refreshList((value) => value + 1), 1100)
    return () => clearInterval(timer)
  }, [waiting])
  useEffect(() => {
    const stop = new AbortController()
    setError('')
    recordingRequest('', access, stop.signal)
      .then((res) => res.json())
      .then((data: Recording[]) => {
        if (stop.signal.aborted) return
        setRows(data)
        select((previous) => previous || (data[0]?.status === 'recording' ? '' : data[0]?.id || ''))
      })
      .catch((failure) => {
        if (!stop.signal.aborted) setError(failure.message)
      })
    return () => stop.abort()
  }, [access, listRevision, revision])
  useEffect(() => {
    if (!selected) return
    const stop = new AbortController()
    recordingRequest('/' + selected, access, stop.signal)
      .then((res) => res.json())
      .then((data: RecordingDetail) => {
        if (!stop.signal.aborted) setDetail(data)
      })
      .catch((failure) => {
        if (!stop.signal.aborted) setError(failure.message)
      })
    return () => stop.abort()
  }, [access, revision, selected])
  return (
    <div className="replayPage">
      <div className="intro">
        <h2>시연 기록</h2>
        <Button onClick={() => setRevision((value) => value + 1)}>새로고침</Button>
      </div>
      {error && <output className="banner">{error}</output>}
      {rows.length === 0 && !error && <p>저장된 수동 조작 기록이 없습니다.</p>}
      {rows.length > 0 && (
        <Select label="조작 기록 선택" value={selected} onChange={(event) => select(event.target.value)}>
          <option value="" disabled>
            조작 기록 선택
          </option>
          {rows.map((row) => (
            <option key={row.id} value={row.id} disabled={row.status === 'recording'}>
              {stamp(row.armAt, true)} · {row.actor} · {statuses[row.status]}
              {row.candidate === 'saved' ? ' · 자동 저장됨' : ''}
            </option>
          ))}
        </Select>
      )}
      {detail?.recording.id === selected && (
        <Replay
          key={selected}
          data={
            selectedRow
              ? { ...detail, recording: { ...detail.recording, candidate: selectedRow.candidate } }
              : detail
          }
          access={access}
          refresh={async () => setRevision((value) => value + 1)}
        />
      )}
    </div>
  )
}

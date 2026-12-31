import { Button } from '../../shared/ui/controls'
import { useEffect, useRef, useState } from 'react'
import { X } from 'lucide-react'
import { statusReadFailure } from '../../../contracts/incident'
import { EventBadge, labels } from '../../entities/EventBadge'
import { ControllerResponse } from '../../widgets/Telemetry'
import { stamp } from '../../shared/time'
import type { Detail, Monitor, EventRow } from '../../../contracts/operations'
import type { Run } from '../monitor/useMonitor'

type Props = { data: Monitor; run: Run; inspect: (id: number) => void }

function Sequence({
  rows,
  selected,
  inspect,
}: {
  rows: EventRow[]
  selected: number
  inspect: Props['inspect']
}) {
  return (
    <div className="sequence">
      {rows.map((r) => (
        <button type="button" key={r.id} aria-current={selected === r.id} onClick={() => inspect(r.id)}>
          <time title={stamp(r.at, true)}>{stamp(r.at, true).slice(11)}</time>
          <span>{labels[r.kind]}</span>
          <span>
            <b>{r.action}</b>
            <small>
              {r.detail} · {r.actor}
              {r.duration != null ? ' · ' + r.duration + ' ms' : ''}
            </small>
          </span>
        </button>
      ))}
    </div>
  )
}

export function Inspector({
  data,
  run,
  inspect,
  id,
  close,
  changed,
}: Props & { id: number; close: () => void; changed: () => void }) {
  const ref = useRef<HTMLDialogElement>(null)
  const [detail, setDetail] = useState<Detail | null>(null)
  const [error, setError] = useState('')
  const [note, setNote] = useState('')
  const [busy, setBusy] = useState(true)
  const [version, setVersion] = useState(0)
  useEffect(() => {
    const dialog = ref.current
    if (!dialog) return
    dialog.showModal()
    return () => dialog.close()
  }, [])
  useEffect(() => {
    let live = true
    setBusy(true)
    setDetail(null)
    run({ type: 'inspect', id })
      .then(
        (result) => {
          if (!live) return
          setDetail(result)
          if (!result) setError('기록을 찾을 수 없습니다.')
        },
        (e) => {
          if (live) setError(e.message)
        },
      )
      .finally(() => {
        if (live) setBusy(false)
      })
    return () => {
      live = false
    }
  }, [id, version, run])

  const invalid = !note.trim() || /[a-f0-9]{64}/i.test(note)
  async function review(state: 'ack' | 'resolved') {
    if (busy || !detail || invalid) return
    setBusy(true)
    setError('')
    try {
      const result = await run({ type: 'review', id, previous: reviews.at(-1)?.id ?? 0, note, state })
      if ('blocked' in result) return setError('새 제어기 상태를 확인한 후 종결할 수 있습니다.')
      if (result.conflict) setError('다른 창에서 처리 내역이 변경됐습니다. 최신 기록을 확인하세요.')
      else setNote('')
      setVersion((v) => v + 1)
      changed()
    } catch (e) {
      setError((e as Error).message)
    } finally {
      setBusy(false)
    }
  }
  const event = detail?.event
  const reviews = detail?.related.filter((row) => row.incident === id) ?? []
  const related = detail?.related.filter((row) => row.incident !== id) ?? []
  const context = event?.context
  const sample = context?.sample
  return (
    <dialog
      aria-labelledby="detail-heading"
      className="inspector"
      ref={ref}
      onCancel={(e) => {
        e.preventDefault()
        if (!busy) close()
      }}
    >
      <div className="panelTitle">
        <h3 id="detail-heading">
          {event?.state ? '장애' : '기록'} 상세　#{id}
        </h3>
        <button type="button" aria-label="상세 닫기" disabled={busy} onClick={close}>
          <X />
        </button>
      </div>
      <div className="detailBody">
        {busy && <output>조회 중…</output>}
        {error && (
          <p className="fail" role="alert">
            {error}
          </p>
        )}
        {!busy && detail && event && (
          <>
            <EventBadge row={event} />
            <h2>{event.action}</h2>
            <p>{event.detail}</p>
            {event.state && event.code === statusReadFailure && (
              <ControllerResponse packet={data} since={event.at} />
            )}
            {event.state && <h3>발생 당시 정보</h3>}
            <dl>
              <dt>기록 시각</dt>
              <dd>{stamp(event.at, true)}</dd>
              <dt>{event.state ? '발생 기록자' : '실행자'}</dt>
              <dd>{event.actor}</dd>
              {event.request && (
                <>
                  <dt>명령 ID</dt>
                  <dd>{event.request}</dd>
                </>
              )}
              {event.session && (
                <>
                  <dt>조작 연결</dt>
                  <dd>{event.session}</dd>
                </>
              )}
              {event.duration != null && (
                <>
                  <dt>응답 대기</dt>
                  <dd>{event.duration} ms</dd>
                </>
              )}
              {context && (
                <>
                  <dt>직전 관측</dt>
                  <dd>{sample ? stamp(sample.at, true) + ' · ' + sample.reading.state : '미확인'}</dd>
                  <dt>5축 PWM</dt>
                  <dd>{sample?.reading.pwm.join(' / ') ?? '미확인'}</dd>
                  <dt>M4 어깨</dt>
                  <dd>{sample?.reading.angle != null ? sample.reading.angle.toFixed(2) + '°' : '미확인'}</dd>
                  {(['external', 'gripper'] as const).map((k) => {
                    const frame = context.cameras[k]
                    return (
                      <div key={k}>
                        <dt>{k === 'external' ? '외부' : '집게 위'} 영상</dt>
                        <dd>
                          {frame ? '#' + frame.sequence + ' · ' + (event.at - frame.at) + ' ms 전' : '미확인'}
                        </dd>
                      </div>
                    )
                  })}
                </>
              )}
            </dl>
            {event.state && (
              <>
                <h3>조치 이력</h3>
                {reviews.length ? (
                  <ol className="reviewLog">
                    {reviews.map((row) => (
                      <li key={row.id}>
                        <b>{row.action.replace(/^장애 #\d+ /, '')}</b>　{row.actor}
                        <time>{stamp(row.at, true)}</time>
                        <p>{row.detail}</p>
                      </li>
                    ))}
                  </ol>
                ) : (
                  <small>등록된 조치가 없습니다.</small>
                )}
                {event.state !== 'resolved' && data.role !== 'viewer' && (
                  <section className="review">
                    <label>
                      조치 내용
                      <textarea
                        className="textField"
                        maxLength={300}
                        value={note}
                        onChange={(e) => setNote(e.target.value)}
                        placeholder="점검한 내용이나 복구 결과를 입력하세요."
                      />
                    </label>
                    <div>
                      <Button variant="outline" disabled={invalid} onClick={() => void review('ack')}>
                        진행 기록
                      </Button>
                      <Button variant="primary" disabled={invalid} onClick={() => void review('resolved')}>
                        처리 완료
                      </Button>
                    </div>
                    {/[a-f0-9]{64}/i.test(note) && (
                      <small className="fail">인증 정보는 기록할 수 없습니다.</small>
                    )}
                  </section>
                )}
              </>
            )}
            {related.length > 0 && (
              <>
                <h3>{event.request ? '동일 명령' : '관련 장애'}</h3>
                <Sequence rows={related} selected={id} inspect={inspect} />
              </>
            )}
            <h3>전후 5분 · 각 10건 이내</h3>
            <Sequence
              rows={detail.nearby.filter((row) => row.incident !== id)}
              selected={id}
              inspect={inspect}
            />
          </>
        )}
      </div>
    </dialog>
  )
}

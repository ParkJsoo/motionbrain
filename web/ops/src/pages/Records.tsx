import { Button, TextField, Select, EmptyState } from '../shared/ui/controls'
import { useEffect, useState } from 'react'
import { ChevronLeft, ChevronRight, ListFilter, RefreshCw, Search } from 'lucide-react'
import { EventBadge, labels, stages } from '../entities/EventBadge'
import { stamp } from '../shared/time'
import type { EventRow, Monitor, Page, Report } from '../../contracts/operations'
import type { Run } from '../features/monitor/useMonitor'

type Props = { data: Monitor; run: Run; inspect: (id: number) => void }
type Query = Extract<Report, { type: 'query' }>
const events = {
  all: '전체 이벤트',
  commands: '명령 전체',
  sent: '전송',
  accepted: '응답',
  verified: '출력 확인',
  session: '연결',
  review: '장애 조치',
}
const faults = { active: '미해결', open: '신규', ack: '처리 중', resolved: '처리 완료', fault: '전체 장애' }

function recordLabel(row: EventRow, incidents: boolean) {
  const status = row.state ? stages[row.state] : labels[row.kind]
  const actor = incidents ? '최근 조치자 ' + (row.reviewer ?? '없음') : '실행자 ' + row.actor
  return [stamp(row.at, true), status, row.action, row.detail, actor].join(', ')
}

export function Records({
  data,
  run,
  inspect,
  incidents,
  revision,
}: Props & { incidents: boolean; revision: number }) {
  const [items, setItems] = useState<Page>()
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')
  const [trail, setTrail] = useState<number[]>([])
  const [at, setAt] = useState(0)
  const [filter, setFilter] = useState<Query['filter']>(incidents ? 'active' : 'all')
  const [text, setText] = useState('')
  const [period, setPeriod] = useState(0)
  const [query, setQuery] = useState<Query>({ type: 'query', filter, text, before: 0, since: 0, until: 0 })
  useEffect(() => {
    let live = true
    setBusy(true)
    setError('')
    run(query)
      .then(
        (result) => {
          if (live) {
            setItems(result)
            setAt(Date.now())
          }
        },
        (e) => {
          if (live) {
            setItems(undefined)
            setError(e.message)
          }
        },
      )
      .finally(() => {
        if (live) setBusy(false)
      })
    return () => {
      live = false
    }
  }, [query, revision, run])
  function reload(next = filter, days = period) {
    setTrail([])
    setQuery({
      type: 'query',
      filter: next,
      text,
      before: 0,
      since: days ? data.now - days * 86400000 : 0,
      until: 0,
    })
  }

  return (
    <>
      <div className="intro">
        <div>
          <h2>{incidents ? '장애 관리' : '운영 이력'}</h2>
          <span>{incidents ? '발생 시각 · 관측 상태 · 조치 이력' : '실행자 · 전송 · 응답 · 출력 확인'}</span>
        </div>
        <Button variant="outline" disabled={busy} onClick={() => reload()}>
          <RefreshCw />
          새로고침
        </Button>
      </div>
      <section className="records">
        <form
          className="filters"
          onSubmit={(e) => {
            e.preventDefault()
            if (!busy) reload()
          }}
        >
          <ListFilter />
          {incidents ? (
            <fieldset className="incidentTabs" aria-label="처리 상태">
              {Object.entries(faults).map(([id, name]) => (
                <button
                  type="button"
                  key={id}
                  aria-pressed={filter === id}
                  disabled={busy}
                  onClick={() => {
                    const value = id as keyof typeof faults
                    setFilter(value)
                    reload(value)
                  }}
                >
                  {name}
                </button>
              ))}
            </fieldset>
          ) : (
            <Select
              label="기록 구분"
              disabled={busy}
              value={filter}
              onChange={(e) => {
                const value = e.target.value as Query['filter']
                setFilter(value)
                reload(value)
              }}
            >
              {Object.entries(events).map(([id, name]) => (
                <option key={id} value={id}>
                  {name}
                </option>
              ))}
            </Select>
          )}
          <Select
            label="조회 기간"
            disabled={busy}
            value={period}
            onChange={(e) => {
              const value = Number(e.target.value)
              setPeriod(value)
              reload(filter, value)
            }}
          >
            {[
              [0, '전체 기간'],
              [1, '24시간'],
              [7, '7일'],
              [30, '30일'],
            ].map(([id, name]) => (
              <option key={id} value={id}>
                {name}
              </option>
            ))}
          </Select>
          <TextField
            label="기록 검색"
            placeholder={incidents ? '최근 조치자, 항목, 원인 검색' : '실행자, 명령, 원인 검색'}
            maxLength={80}
            value={text}
            onChange={(e) => setText(e.target.value)}
          />
          <Button type="submit" variant="primary" disabled={busy}>
            <Search />
            검색
          </Button>
        </form>
        <div aria-hidden="true" className="row headerRow">
          <span>발생 시각</span>
          <span>{incidents ? '처리 상태' : '유형'}</span>
          <span>항목</span>
          <span>상세</span>
          <span>{incidents ? '최근 조치자' : '실행자'}</span>
          <span />
        </div>
        {error && (
          <p role="alert" className="fail">
            {error}
          </p>
        )}
        {busy ? (
          <output>조회 중…</output>
        ) : items && !items.items.length ? (
          <EmptyState>조건에 맞는 기록이 없습니다.</EmptyState>
        ) : (
          items && (
            <ul className="eventList" aria-label={incidents ? '장애 목록' : '이벤트 목록'}>
              {items.items.map((row) => (
                <li key={row.id}>
                  <button
                    type="button"
                    className="row"
                    aria-label={recordLabel(row, incidents)}
                    onClick={() => inspect(row.id)}
                  >
                    <time>{stamp(row.at, true)}</time>
                    <EventBadge row={row} />
                    <b>{row.action}</b>
                    <span>{row.detail}</span>
                    <span>{incidents ? (row.reviewer ?? '—') : row.actor}</span>
                    <ChevronRight />
                  </button>
                </li>
              ))}
            </ul>
          )
        )}
        <footer>
          <small>{at ? stamp(at) + ' 조회' : ''}　최신순 · 최대 40건씩</small>
          <button
            type="button"
            disabled={busy || !trail.length}
            onClick={() => {
              const before = trail.at(-1)
              if (before == null) return
              setQuery({ ...query, before })
              setTrail(trail.slice(0, -1))
            }}
          >
            <ChevronLeft />
            이전
          </button>
          {trail.length + 1}
          <button
            type="button"
            disabled={busy || !items?.more}
            onClick={() => {
              const before = items?.items.at(-1)?.id
              if (before == null) return
              setTrail([...trail, query.before])
              setQuery({ ...query, before })
            }}
          >
            다음
            <ChevronRight />
          </button>
        </footer>
      </section>
    </>
  )
}

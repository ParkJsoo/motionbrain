import { useState } from 'react'
import { ChevronRight, ChevronUp, History, RotateCcw, TriangleAlert } from 'lucide-react'
import { describe, interrupts, type Command, type CommandPage, type CommandQuery } from './simProtocol'
import './commandHistory.css'

const outcomes = {
  applied: '적용', denied: '권한 거부', rejected: '실행 거부', waiting: '기록 대기',
  pending: '응답 대기', active: '출력 시작', gap: '단계 사이 OFF', completed: '모의 완료',
  interrupted: '중단', unknown: '결과 미확인',
}
const roles = { viewer: '조회자', operator: '운영자', admin: '관리자' }
const stages = ['acknowledged','action','resolved'] as const
const labels = { acknowledged: '확인', action: '조치', resolved: '해결' }
const time = new Intl.DateTimeFormat('ko-KR', { month: '2-digit', day: '2-digit', hour: '2-digit',
  minute: '2-digit', second: '2-digit', hourCycle: 'h23' })
const at = (value: string) => time.format(new Date(value))
const incident = (row: Command) => ['rejected','denied','interrupted','unknown'].includes(row.outcome)
const open = (row: Command) => incident(row) && row.reviews.length < 3
const progress = (row: Command) => ['미확인','확인됨','조치됨','해결됨'][row.reviews.length]

function diagnosis(row: Command) {
  switch (row.outcome) {
    case 'denied': return '사용자 역할에 조작 권한이 없어 실행 요청을 거부했습니다.'
    case 'unknown': return '마지막 기록에서 10초 이상 경과했습니다. 중계 연결과 DB 기록을 대조하세요. 실행 여부를 확정할 수 없습니다.'
    case 'interrupted': return row.events.some(e => e.phase === 'active')
      ? '모의 출력 시작 후 중단됐습니다. 마지막 단계와 중단 요청을 확인하세요.'
      : '모의 출력 시작 전에 중단됐습니다.'
    case 'rejected': return '역할 검사를 통과했지만 모의 서버가 실행을 거부했습니다.'
    case 'completed': return '모의 동작 종료가 기록됐습니다. 실물 출력과 파지 성공은 측정하지 않았습니다.'
    case 'applied': return '모의 서버에 적용됐습니다.'
    default: return '조회 시점에 종료 기록이 없습니다. 이력을 새로고침해 확인하세요.'
  }
}

type Props = {
  viewer: boolean
  page: CommandPage | null
  loading: boolean
  unavailable: boolean
  query: (payload: CommandQuery) => void
}

export function CommandHistory({ viewer, page, loading, unavailable, query }: Props) {
  const [mode, setMode] = useState<'all' | 'issues' | null>(null)
  const [selected, setSelected] = useState('')
  const [search, setSearch] = useState('')
  const [openOnly, setOpenOnly] = useState(false)
  const rows = page?.rows ?? []
  const issues = rows.filter(incident)
  const pending = issues.filter(open)
  const visible = (mode === 'issues' ? (openOnly ? pending : issues) : rows).filter(row =>
    [row.actor, row.request_key, describe(row.action), outcomes[row.outcome], row.events.at(-1)?.detail]
      .join(' ').toLowerCase().includes(search.trim().toLowerCase()))
  const current = selected ? visible.find(row => row.request_key === selected) : visible[0]
  const next = current && stages[current.reviews.length]
  function load(before: number | null = null) {
    if (before !== page?.before) setSelected('')
    query({ type: 'commands', before })
  }
  function show(tab: 'all' | 'issues') {
    if (!mode) load()
    setMode(tab)
    setSelected('')
    setSearch('')
    setOpenOnly(false)
  }
  return <section className="cmdPanel" aria-label="모의 명령 기록">
    <fieldset disabled={loading} aria-label="명령 조회와 장애 처리">
    <div className="cmdTools">
      <button aria-pressed={mode === 'all'} onClick={() => show('all')}><History size={17}/>명령 실행 이력</button>
      <button aria-pressed={mode === 'issues'} onClick={() => show('issues')}><TriangleAlert size={17}/>장애 분석</button>
      {mode ? <button aria-label="명령 이력 접기" onClick={() => setMode(null)}><ChevronUp size={18}/></button>
        : <small>모의 서버 · 저장된 기록</small>}
    </div>
    {mode && <>
      <div className="cmdFilters">
        <input type="search" aria-label="현재 목록 검색" placeholder="사용자, 명령, 사유, 요청 키 검색" value={search}
          onChange={event => { setSearch(event.target.value); setSelected('') }}/>
        {mode === 'issues' && <label><input type="checkbox" checked={openOnly}
          onChange={event => setOpenOnly(event.target.checked)}/> 미해결만</label>}
        <button className="outline" disabled={loading} onClick={() => load(page?.before)}>
          <RotateCcw size={15}/>이력 새로고침</button>
      </div>
      <div className="cmdSummary" role="status">
        {loading ? '조회 중' : unavailable ? '저장 또는 조회 결과 미확인 · 새로고침 후 처리 이력을 확인하세요.' :
          page && <>현재 페이지 {rows.length}건　장애 {issues.length}건　미해결 {pending.length}건
            {page.saved && <b className="off">#{page.saved.id} · {labels[page.saved.stage]} 기록 저장됨</b>}</>}
      </div>
      {!unavailable && page && <div className="cmdGrid">
        <div className="cmdList" aria-label="명령 목록">
          {!visible.length && <p className="copy">조건에 맞는 명령이 없습니다.</p>}
          {visible.map(row => <button key={row.request_key} aria-pressed={current === row}
            onClick={() => setSelected(row.request_key)}>
            <span><b>#{row.id}　{describe(row.action)}</b><small>{at(row.recorded_at)} · {row.actor}</small></span>
            <span className={incident(row) ? 'cmdWarn' : 'cmdNormal'}>{outcomes[row.outcome]}
              {incident(row) && <small>{progress(row)}</small>}</span>
            <ChevronRight size={15}/>
          </button>)}
        </div>
        {selected && !current && <p className="cmdDetail" role="status">
          선택한 명령이 현재 목록을 벗어났습니다. 이전 기록이나 검색 조건을 확인하고 다시 선택하세요.
        </p>}
        {current && <div className="cmdDetail" key={current.request_key}>
          <h3>#{current.id}　{describe(current.action)}
            <span className={incident(current) ? 'cmdWarn' : 'cmdNormal'}>{outcomes[current.outcome]}</span></h3>
          <small>{current.actor} · {roles[current.actor_role]}　권한 기록 {at(current.recorded_at)}</small>
          <small>요청 키　{current.request_key}</small>
          <p>{diagnosis(current)}</p>
          <div className="cmdStep"><b>권한 판정</b><span>{current.allowed ? '허용' : '거부'} · {current.actor}</span></div>
          {!!current.events.length && <>
            <h4>실행 시간순 기록</h4>
            <small>중계 수신 후 경과 시간 · 각 단계의 DB 기록 시각</small>
            {interrupts(current.action) && <small>중단 요청은 권한 기록 저장을 기다리지 않고 처리합니다.</small>}
          </>}
          {current.events.map((e, i) => <div className="cmdStep" key={i}>
            <time>+{e.elapsed_ms} ms</time>
            <span>{e.step > 0 && current.action.kind === 'cycle' && e.step + '/3 · '}{e.detail}
              <small>{at(e.recorded_at)}</small>
              {e.cause_key && <small>중단 요청자 {e.cause_actor ?? '미확인'} · {e.cause_key}
                {rows.some(row => row.request_key === e.cause_key) &&
                  <button className="link" onClick={() => {
                    show('all')
                    setSelected(e.cause_key!)
                  }}>중단 요청 보기 <ChevronRight size={13}/></button>}
              </small>}
            </span>
          </div>)}
          {incident(current) && <>
            <h4>장애 처리 · {progress(current)}</h4>
            {current.reviews.map(r => <div className="cmdStep" key={r.stage}>
              <b>{labels[r.stage]}</b><span>{r.note}<small>{r.actor} · {at(r.recorded_at)}</small></span>
            </div>)}
            {viewer ? <small>조회 전용 계정입니다.</small> : next ?
              <form key={next} onSubmit={event => {
                event.preventDefault()
                const note = event.currentTarget.querySelector('input')!.value.trim()
                if (!note) return
                setSelected(current.request_key)
                query({ type: 'commands', before: page.before,
                  review: { target: current.request_key, stage: next, note } })
              }}>
                <input aria-label="장애 처리 메모" required maxLength={320} autoComplete="off"
                  placeholder={labels[next] + ' 내용 입력 · 비밀 정보 제외'} disabled={loading}/>
                <button className="outline" disabled={loading}>{labels[next]} 기록</button>
              </form> : <small>처리 완료 · 원래 명령 결과는 유지됩니다.</small>}
          </>}
        </div>}
      </div>}
      <div className="cmdPager">
        <small>요청 최신순 · 페이지당 최대 20건</small>
        <button className="outline" disabled={!page?.before || loading} onClick={() => load()}>최신</button>
        <button className="outline" disabled={!page?.more || loading} onClick={() => load(rows.at(-1)?.id)}>이전 기록</button>
      </div>
    </>}
    </fieldset>
  </section>
}

import { useEffect, useRef, useState } from 'react'
import { BarChart3, Camera, Clock3, FileUp, RefreshCw, X } from 'lucide-react'
import type { Job } from './protocol'
import { matchedPair, reportSchema, type CommandRow, type Report, type Stat } from './analysis'
import { maxBytes, parseObservations, reasons, type Observation } from './observations'
import './analysis.css'

const sourceName = { recording: '과거 기록', simulation: '모의 작업' }
const phases = { not_sent: '미전송', pending: '대기', validating: '검증 중', dispatching: '전송 중',
  known_terminal: '종료 확인', outcome_unknown: '결과 불명' }
const outcomes = [
  ['succeeded','성공','#60dfc1'], ['failed','실패','#ff908e'], ['aborted','중단','#e593c3'],
  ['not_started','미시작','#8c99b6'], ['held','보류','#f8c870'], ['unresolved','미결','#ff995e'],
  ['ongoing','진행 중','#52d2ff'],
] as const
const ms = (n: number) => (n > 0 ? '+' : '') + n.toLocaleString('ko-KR',{ maximumFractionDigits: 3 }) + ' ms'
const local = (s: string) => new Date(s).toLocaleString('ko-KR', { hour12: false })

function Breakdown({ group }: { group: Stat }) {
  const name = group.device ? group.label + ' · ' + group.device : group.model === 'multiple'
    ? '여러 모델 사용' : group.model === 'none' ? '모델 미기록' : group.model || '전체 시도'
  return <div className="statGroup">
    <div className="analysisLine"><b>{name}</b>
      <span>성공 기록 {group.succeeded} / {group.attempts}회</span></div>
    <div className="statTrack" aria-hidden="true">{outcomes.map(([field,,color]) =>
      <span key={field} style={{ width: group[field] / group.attempts * 100 + '%', background: color }}/>)}</div>
    <div className="statLegend">{outcomes.map(([field, label, color]) =>
      <span key={field}><i style={{ background: color }}/>{label} {group[field]}</span>)}</div>
    <small>보류 이력 {group.had_hold} · 미결 이력 {group.had_unknown} · 개입 명시 {group.interventions}회
      {' · '}개입 미기재 {group.intervention_unreported}회</small>
    <small>관측 {group.observations} · 명령 {group.commands}건 · 출력 기록 없는 성공 {group.success_without_output}회</small>
  </div>
}

function Statistics({ report }: { report: Report }) {
  const [by, setBy] = useState<'device' | 'model'>('device')
  return <>
    <div className="analysisLine analysisPad">
      <div className="analysisTools">
        <button className="outline" aria-pressed={by==='device'} onClick={() => setBy('device')}>장치별</button>
        <button className="outline" aria-pressed={by==='model'} onClick={() => setBy('model')}>검출 모델별</button>
      </div>
      <small>전체 작업 기준 · 대기 작업 {report.queued}건 별도</small>
    </div>
    <small className="analysisHint">할당 1건을 한 시도로 계산합니다. 성공은 운영 기록 기준이며 실물 성능은 별도 검증이 필요합니다. 보류·미결 이력과 개입은 중복될 수 있습니다.
      {by === 'model' && ' 검출 모델을 기록한 시도의 결과이며 제어 성능으로 해석할 수 없습니다.'}</small>
    {!report.statistics.length && <p className="copy">아직 할당된 시도가 없습니다.</p>}
    {(['recording','simulation'] as const).map(source => {
      const rows = report.statistics.filter(g => g.source === source)
      const total = rows.find(g => !g.device && !g.model)
      return total && <div key={source} className="statSource">
        <h3><BarChart3 size={17}/>{sourceName[source]}</h3>
        <Breakdown group={total}/>
        {rows.filter(g => g[by]).map(g => <Breakdown group={g} key={g[by]}/>)}
      </div>
    })}
  </>
}

function Preview({ row, pairs }: {row: CommandRow, pairs: Observation[]}) {
  const [result, setResult] = useState<{ pairs: Observation[], pair?: Observation, error?: string }>()
  useEffect(() => {
    let current = true
    matchedPair(row, pairs).then(match => {
      if (!current) return
      setResult(match ? { pairs, pair: match } :
        { pairs, error: '두 프레임의 ID와 JPEG 해시가 모두 일치하는 관측이 없습니다.' })
    }).catch(() => { if (current) setResult({ pairs, error: '이미지 일치 여부를 확인할 수 없습니다.' }) })
    return () => { current = false }
  }, [row,pairs])
  if (!row.explicit) return <p>명시적으로 연결된 두 관측이 없어 영상 표시를 보류했습니다.</p>
  const { error, pair } = result?.pairs === pairs ? result : {}
  if (error) return <p role="alert">{error}</p>
  if (!pair) return <p>두 프레임 대조 중…</p>
  return <>
    <div className="analysisImages">
      {(['side','near'] as const).map(camera => <figure key={camera}>
        <img src={pair[camera].image} alt={camera === 'side' ? '외부 카메라 연결 프레임' : '집게 위 카메라 연결 프레임'}
          onError={() => setResult({ pairs, error: '영상 디코딩 실패 · 두 프레임을 숨겼습니다.' })}/>
        <figcaption>{camera === 'side' ? '외부 카메라' : '집게 위 카메라'} · {pair[camera].frameId}</figcaption>
      </figure>)}
    </div>
    <small>로컬 관측 검사 기준 · 최대 경과 {ms(pair.ageMs)} · 두 촬영 구간 폭 {ms(pair.skewMs)}
      {reasons(pair).map(message => ' · ' + message)}</small>
  </>
}

function Trace({ row }: { row: CommandRow }) {
  const records = [
    ...(['side','near'] as const).flatMap(camera => {
      const f = row[camera]
      return f ? [{ type: camera === 'side' ? '외부 카메라' : '집게 위 카메라', delta: f.offset_ms,
        raw: f.observed_at, db: f.recorded_at, detail: f.frame_id + ' · #' + f.event_id,
        model: f.model }] : []
    }),
    { type: '명령', delta: 0, raw: row.observed_at, db: row.recorded_at, detail: row.command_id, model: null },
    ...(row.output ? [{ type: '출력 기록', delta: row.output_ms, raw: row.output.observed_at,
      db: row.output_recorded_at!, detail: row.output.response_received ? '응답 수신' : '응답 미수신', model: null }] : []),
  ].sort((a,b) => (a.delta ?? Infinity) - (b.delta ?? Infinity))
  return <>
    <div className="analysisLine"><h3>{row.title} · {row.stage}</h3><b>{phases[row.phase]}</b></div>
    <small>{sourceName[row.source]} · {row.device} · {row.attempt}회차 · 단계 #{row.stage_id} · 명령 #{row.event_id}</small>
    <small>작업 {row.job_id}</small>
    <p>{row.explicit ? '명령에 직접 연결된 두 관측' : '같은 단계의 선행 관측 · 명령과의 직접 연결 미확인'}</p>
    <small>명령 원시각 기준 시간차 · 장치 간 시계 동기화 미검증</small>
    <div className="traceRail">
      {records.map(item => <div key={item.type} className="traceLine" data-focus={item.type === '명령'}>
        <b>{item.delta === null ? '시차 미확인' : ms(item.delta)}</b>
        <div><b>{item.type}</b> · {item.detail}
          <small>원시각 {item.raw}</small><small>DB 기록 {item.db}</small>
          {item.model && <small>검출 모델 {item.model}</small>}</div>
      </div>)}
    </div>
    {(['side','near'] as const).map(k => !row[k] && <small key={k} className="traceMissing">
      {k === 'side' ? '외부 카메라' : '집게 위 카메라'} · {row.ambiguous.includes(k) ? '후보 여러 건으로 선택 보류' : '비교할 관측 없음'}</small>)}
    {row.output ? <div className="signals">{Object.entries({
      '5축 출력 OFF': row.output.five_axes_off, '기계 정지': row.output.mechanical_stop, '장면 안정': row.output.scene_stable,
    }).map(([name,value]) => <span data-confirmed={value} key={name}>{name} · {value === null ? '미측정' : value ? '예' : '아니요'}</span>)}</div>
    : <small className="traceMissing">출력 기록 없음</small>}
  </>
}

const stopName = { hold: '보류', interrupt: '미결', skip: '미시작', abort: '중단', fail: '실패' }

function Stops({ report }: { report: Report }) {
  if (!report.stops.length) return null
  return <div className="traceStops">
    <h3>작업 중단 이력</h3>
    <small>작업 전체 기준 · 직전 단계와 카메라별 마지막 등록 관측입니다. 실제 원인과 입력은 별도 확인이 필요합니다.</small>
    {report.stops.map((item, i) => <article key={item.event_id}>
      <b>{i ? '최근' : '최초'} {stopName[item.kind]} · {item.attempt}회차 · #{item.event_id}</b>
      <small>DB 기록 {item.recorded_at}</small>
      <p>{item.reason === 'service_restart' ? '운영 서버 재시작' : item.reason}</p>
      {item.stage ? <small>단계 #{item.stage_id} · {item.stage} · {item.decision}</small>
        : <small>직전 단계 기록 없음</small>}
      {item.observations.map(o => <small key={o.event_id}>
        {o.camera === 'side' ? '외부 카메라' : '집게 위 카메라'} #{o.event_id} · {o.frame_id} · 원시각 {o.observed_at}
      </small>)}
    </article>)}
  </div>
}

function Timeline({ rows, focus }: { rows: CommandRow[], focus?: string }) {
  const [selected,setSelected] = useState(focus)
  const [pairs,setPairs] = useState<Observation[]>([])
  const [loading,setLoading] = useState(false)
  const [error,setError] = useState('')
  const row = rows.find(item => item.event_id === selected) ?? rows[0]
  async function load(file: File) {
    setPairs([])
    setError('')
    setLoading(true)
    try {
      if (file.size > maxBytes) throw Error()
      setPairs(parseObservations(JSON.parse(await file.text())))
    } catch {
      setError('12 MiB 이하의 유효한 로컬 관측 JSON을 선택하세요.')
    } finally { setLoading(false) }
  }
  if (!row) return <p className="copy">이 범위에 등록된 명령이 없습니다.</p>
  return <div className="timelineGrid">
    <div className="traceList">
      {rows.map(item => <button key={item.event_id} aria-pressed={item === row}
        onClick={() => setSelected(item.event_id)}>
        <b>{item.command_id}</b>
        <small>{item.device} · {item.attempt}회차 · {item.stage}</small>
        <small>{local(item.observed_at)} · {phases[item.phase]}</small>
      </button>)}
    </div>
    <div className="traceBody">
      <Trace row={row}/>
      <div className="analysisTools">
        <label className="outline"><FileUp size={16}/>로컬 관측 대조
          <input type="file" disabled={loading} aria-label="로컬 관측 대조" accept=".json,application/json" onChange={e => {
            const file = e.target.files?.[0]
            e.target.value = ''
            if (file) void load(file)
          }}/>
        </label>
        {!!pairs.length && <button className="outline" onClick={() => setPairs([])}>영상 닫기</button>}
      </div>
      <small>로컬 JSON의 JPEG는 브라우저에서만 대조합니다.</small>
      {error && <p role="alert">{error}</p>}
      {loading && <p>파일 확인 중…</p>}
      {!!pairs.length && <Preview key={row.event_id} row={row} pairs={pairs}/>}
    </div>
  </div>
}

export type AnalysisView = {
  mode: 'stats' | 'timeline'
  job?: string
  context?: Pick<Job, 'device_id' | 'title' | 'source'>
  focus?: string
}

export function Analysis({ view, close }: { view: AnalysisView, close: () => void }) {
  const [before, setBefore] = useState<string>()
  const [refresh, setRefresh] = useState(0)
  const [report,setReport] = useState<Report>()
  const [failed,setFailed] = useState(false)
  const stats = view.mode === 'stats'
  const panel = useRef<HTMLElement>(null)
  useEffect(() => {
    panel.current?.focus({ preventScroll: true })
    panel.current?.scrollIntoView({ block: 'start' })
  }, [])
  useEffect(() => {
    const controller = new AbortController()
    const params = new URLSearchParams()
    if (view.job) params.set('job_id',view.job)
    if (before) params.set('before',before)
    else if (view.focus) params.set('before', String(BigInt(view.focus)+1n))
    setReport(undefined)
    setFailed(false)
    fetch('/analysis?' + params, { headers: { 'X-Ops-Read': 'analysis' }, signal: controller.signal, redirect: 'error' })
      .then(response => { if (!response.ok) throw Error(); return response.json() })
      .then(data => {
        const next = reportSchema.parse(data)
        if (next.job_id !== (view.job ?? null) ||
            (view.focus && !before && next.rows[0]?.event_id !== view.focus)) throw Error()
        if (!controller.signal.aborted) setReport(next)
      }).catch(() => { if (!controller.signal.aborted) setFailed(true) })
    return () => controller.abort()
  }, [view,before,refresh])
  return <section ref={panel} tabIndex={-1} className="analysisPanel" aria-label={stats ? '운영 통계' : '명령 시간축'}
    onKeyDown={event => { if (event.key === 'Escape') close() }}>
    <div className="analysisLine analysisPad">
      <h3>{stats ? <BarChart3 size={18}/> : <Clock3 size={18}/>}{stats ? '운영 통계' : view.job ? '작업별 시간축' : '명령 시간축'}</h3>
      <div className="analysisTools">
        <button className="outline" aria-label="분석 새로고침" onClick={() => setRefresh(r => r+1)}><RefreshCw size={16}/></button>
        <button className="outline" aria-label="분석 닫기" onClick={close}><X size={16}/></button>
      </div>
    </div>
    {view.job && <small className="analysisHint">
      {view.context && <>{sourceName[view.context.source]} · {view.context.device_id} · {view.context.title} · </>}
      작업 {view.job} · 목록 선택과 별도로 유지됩니다.
    </small>}
    {report ? <>
      <small className="analysisHint">조회 시점 {local(report.as_of)} · 수동 새로고침</small>
      {stats ? <Statistics report={report}/> : <>
        {!view.focus && <Stops report={report}/>}
        <Timeline rows={report.rows} focus={view.focus}/>
        <div className="analysisLine analysisPad">
          <small>명령 등록 최신순 · {report.rows.length}건</small>
          <div className="analysisTools">
            <button className="outline" disabled={!before} onClick={() => setBefore(undefined)}>처음</button>
            <button className="outline" disabled={!report.more} onClick={() => setBefore(report.rows.at(-1)?.event_id)}>이전 명령</button>
          </div>
        </div>
      </>}
    </> : <p role="status" className="copy">{failed ? '분석을 불러오지 못했습니다. 운영 서버를 확인하고 새로고침하세요.' : '운영 기록 조회 중…'}</p>}
  </section>
}

export function AnalysisButtons({ open }: { open: (view: AnalysisView) => void }) {
  return <div className="analysisTools analysisNav">
    <button className="outline" onClick={() => open({mode:'timeline'})}><Camera size={16}/>명령 시간축</button>
    <button className="outline" onClick={() => open({mode:'stats'})}><BarChart3 size={16}/>운영 통계</button>
  </div>
}

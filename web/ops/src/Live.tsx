import { useEffect, useRef, useState } from 'react'
import { Activity, Bot, CircleAlert, ClipboardList, History, ListFilter, Radio, RefreshCw,
  Timer, TriangleAlert, Unplug } from 'lucide-react'
import { boardSchema, type Board, type Entry, type Job } from './protocol'
import './live.css'
import { Analysis, AnalysisButtons, type AnalysisView } from './AnalysisPanel'

const labels = {
  queued: '대기', assigned: '할당', checking: '검사 중', held: '보류', running: '실행 중',
  unresolved: '미결', succeeded: '성공', failed: '실패', aborted: '중단', not_started: '미시작',
}
const actions: Record<string, string> = {
  enqueue: '작업 등록', assign: '장치 할당', check: '사전 검사', hold: '작업 보류',
  start: '실행 시작', succeed: '성공', fail: '실패', abort: '실행 중단', skip: '미시작',
  interrupt: '결과 미결', recover: '미결 종결', retry: '다시 대기', stage: '단계 판단',
  observation: '관측', command: '명령 기록', output: '출력 확인',
}
const phase = { pending: '대기', validating: '검증 중', dispatching: '전송 중',
  not_sent: '미전송', known_terminal: '종료 확인', outcome_unknown: '결과 불명' }
const reason = (value: string) => value === 'service_restart' ? '운영 서버 재시작' : value
const formatter = new Intl.DateTimeFormat('en-GB', {
  hour: '2-digit', minute: '2-digit', second: '2-digit', hourCycle: 'h23',
})
const clock = (time: string | number) => formatter.format(new Date(time))
const status = { connecting: '연결 중', online: '동기화됨', offline: '연결 끊김', unavailable: '백엔드 확인 필요' }
type Link = keyof typeof status

function useMonitor(revision: number) {
  const [board, setBoard] = useState<Board>()
  const [link, setLink] = useState<Link>('connecting')
  const [last, setLast] = useState<number>()
  useEffect(() => {
    let socket: WebSocket | undefined, cursor: string | undefined
    let timeout: number, retry: number, failures = 0
    function reset() {
      clearTimeout(timeout)
      clearTimeout(retry)
      const old = socket
      socket = undefined
      cursor = undefined
      old?.close()
    }
    function lost() {
      reset()
      setLink('offline')
      retry = window.setTimeout(connect, Math.min(1500, 250 * 2 ** failures++))
    }
    function watchdog() {
      clearTimeout(timeout)
      timeout = window.setTimeout(lost, 2400)
    }
    function connect() {
      reset()
      if (document.hidden) return
      const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/live')
      socket = ws
      watchdog()
      ws.onclose = () => { if (socket === ws) lost() }
      ws.onmessage = e => {
        if (socket !== ws) return
        try {
          const frame = JSON.parse(e.data)
          if (frame.type === 'unavailable') {
            cursor = undefined
            setLink('unavailable')
            watchdog()
            return
          }
          if (frame.type === 'snapshot') {
            const next = boardSchema.parse(frame.board)
            cursor = next.cursor
            setBoard(next)
          } else if (frame.type !== 'current' || !cursor || frame.cursor !== cursor) {
            throw Error('다시 동기화해야 합니다.')
          }
          failures = 0
          setLast(Date.now())
          setLink('online')
          watchdog()
        } catch { lost() }
      }
    }
    function visibility() {
      setLink('connecting')
      connect()
    }
    visibility()
    document.addEventListener('visibilitychange', visibility)
    return () => {
      document.removeEventListener('visibilitychange', visibility)
      reset()
    }
  }, [revision])
  return { board, link, last }
}

function Badge({ state }: { state: Job['state'] }) {
  return <span className={'stateTag ' + state}>{labels[state]}</span>
}

function Evidence({ entry }: { entry: Entry }) {
  const p = entry.payload
  if (!('kind' in p)) return <p>{p.title}</p>
  if (p.kind === 'stage') return <p>{p.name} · {p.decision}</p>
  if (p.kind === 'observation') return <>
    <p>{p.camera === 'side' ? '외부 카메라' : '집게 위 카메라'} · {p.frame_id}</p>
    {p.detection && <p>기둥 판독 {p.detection.pillarSource} · 모델 {p.detection.modelSha256.slice(0, 12)}</p>}
    <small>관측 {p.observed_at} · 단계 #{p.stage_id}</small>
  </>
  if (p.kind === 'command') return <><p>{phase[p.phase]} · {p.command_id}</p>
    <small>기록 원시각 {p.observed_at} · 단계 #{p.stage_id}</small></>
  if (p.kind === 'output') {
    const states = { '응답 수신': p.response_received, '5축 출력 OFF': p.five_axes_off,
      '기계 정지': p.mechanical_stop, '장면 안정': p.scene_stable }
    return <><p>{p.command_id}</p><div className="signals">
      {Object.entries(states).map(([key, v]) => <span key={key} data-confirmed={v}>
        {key} · {v === null ? '미측정' : v ? '예' : '아니요'}
      </span>)}</div><small>관측 {p.observed_at} · 단계 #{p.stage_id}</small></>
  }
  return <p>{reason(p.reason)}{p.intervention !== undefined &&
    <small>{p.kind === 'retry' ? '재할당 요청 · ' : ''}개입 {p.intervention ? '있음' : '없음'} 명시</small>}</p>
}

function Detail({ job, open }: { job: Job, open: (view: AnalysisView) => void }) {
  const attempt = job.state === 'queued'
    ? (job.attempt ? '재할당 대기 · 이전 ' + job.attempt + '회차' : '할당 전')
    : job.attempt + '회차'
  return <section className="jobDetail" aria-label="선택한 작업 이력">
    <div className="detailHead">
      <div className="jobLine"><small>{job.label} · {job.device_id}</small><Badge state={job.state}/></div>
      <h3>{job.title}</h3>
      <small>{job.source === 'recording' ? '과거 기록' : '모의 작업'} · {attempt} · {job.id}</small>
      {job.attempt > 0 && <small>{job.state === 'queued' ? '이전 시도' : '해당 시도'} ·
        {job.manual === null ? ' 개입 미기재' : job.manual ? ' 개입 있음 명시' : ' 개입 없음 기재'}
        {' · '}{job.has_output ? '출력 기록 있음' : '출력 기록 없음'}</small>}
      {job.state === 'succeeded' && <small>운영자가 기록한 성공 · 실물 성공 검증 별도</small>}
      <button className="link traceJump" onClick={() => open({ mode: 'timeline', job: job.id, context: job })}>이 작업 시간축</button>
      {job.incident && <div className="alarm"><TriangleAlert size={18}/><div>
        <b>열린 장애 #{job.incident}</b><div>{reason(job.reason!)}</div></div></div>}
    </div>
    <div className="panelTitle"><h3><History size={18}/>작업 이력</h3>
      <small>최근 {job.events.length}건 · 최신순</small></div>
    <ol key={job.id}>
      {job.events.map(e => <li key={e.event_id} data-event={e.event_id}>
        <time dateTime={e.recorded_at} title={new Date(e.recorded_at).toLocaleString('ko-KR')}>{clock(e.recorded_at)}</time>
        <div><div className="logTitle"><b>{actions[e.kind]}</b><small>
            {e.attempt ? (e.kind === 'retry' ? '이전 ' : '') + e.attempt + '회차 · ' : ''}#{e.event_id} · {e.actor}
          </small></div>
          <Evidence entry={e}/>
          {e.kind === 'command' && <button className="link traceJump" onClick={() =>
            open({ mode: 'timeline', job: job.id, context: job, focus: e.event_id })}>명령 시점 보기</button>}</div>
      </li>)}
    </ol>
  </section>
}

const filters = ['전체', '실행 중', '열린 장애']
function Dashboard({ board }: { board: Board }) {
  const [filter, setFilter] = useState('전체')
  const [pin, setPin] = useState<string>()
  const [analysis, setAnalysis] = useState<(AnalysisView & { revision: number })>()
  const origin = useRef<HTMLElement | null>(null)
  function open(view: AnalysisView) {
    origin.current = document.activeElement instanceof HTMLElement ? document.activeElement : null
    setAnalysis(previous => ({ ...view, revision: (previous?.revision ?? 0) + 1 }))
  }
  function close() {
    setAnalysis(undefined)
    const target = origin.current
    if (target?.isConnected) target.focus()
    else document.querySelector<HTMLButtonElement>('.analysisNav button')?.focus()
  }
  const { totals, jobs } = board
  const list = jobs.filter(j => filter === '전체' || (filter === '실행 중' ? j.state === 'running' : j.incident))
  const selected = pin ? list.find(j => j.id === pin) : list[0]
  return <>
    <section className="liveCounts" aria-label="전체 운영 현황">
      {([
        ['등록 장치', totals.devices, Bot], ['실행 중', totals.running, Activity],
        ['대기 작업', totals.queued, Timer], ['열린 장애', totals.incidents, CircleAlert],
      ] as const).map(([title, value, Icon]) =>
        <div key={title}><Icon size={20}/><div><small>{title}</small><strong>{value}</strong></div></div>)}
    </section>
    {board.warnings.length > 0 && <section className="commandAlerts" aria-label="확인할 명령">
      <h3 role="status"><TriangleAlert size={18}/>확인할 명령 {totals.warnings}건</h3>
      <small>진행 중이거나 종료·5축 OFF 근거가 부족합니다. 결과 불명 우선 · 최대 30건</small>
      <div>{board.warnings.map(w => <button key={w.event_id} className="outline"
        onClick={() => open({ mode: 'timeline', job: w.job_id, focus: w.event_id })}>
        {w.phase === 'known_terminal' ? '5축 OFF 미확인' : phase[w.phase]} · {w.device_id} · {w.command_id}
      </button>)}</div>
    </section>}
    <AnalysisButtons open={open}/>
    {analysis && <Analysis key={analysis.revision} view={analysis} close={close}/>}
    <div className="liveGrid">
      <section>
        <div className="panelTitle"><h3><ClipboardList size={18}/>작업 현황</h3>
          <small>{list.length} / {totals.jobs}건</small></div>
        <div className="jobFilters"><ListFilter size={17}/>
          {filters.map(f => <button key={f} aria-pressed={filter === f}
            onClick={() => { setFilter(f); setPin(undefined) }}>{f}</button>)}</div>
        {totals.jobs > jobs.length && <small className="windowHint">열린 장애와 진행 작업 우선 · 최대 30건 내 필터</small>}
        <div className="liveList">
          {list.map(job => <button key={job.id} aria-pressed={job.id === selected?.id}
            onClick={() => setPin(job.id)}>
            <div className="jobLine"><b>{job.title}</b><Badge state={job.state}/></div>
            <div className="jobLine"><small>{job.label} · {job.source === 'recording' ? '기록' : '모의'}</small>
              <small>{clock(job.updated_at)}</small></div>
          </button>)}
        </div>
        {!list.length && <p className="liveEmpty">{jobs.length ? '표시할 작업이 없습니다.' : '등록된 작업이 없습니다.'}</p>}
      </section>
      {selected ? <Detail key={selected.id} job={selected} open={open}/> : <section className="liveEmpty">
        <ClipboardList size={28}/>{pin ? '선택한 작업이 현재 목록을 벗어났습니다.' : '작업을 선택하면 단계별 이력이 표시됩니다.'}
        {pin && <button className="outline" onClick={() => { setFilter('전체'); setPin(undefined) }}>전체 목록으로</button>}
      </section>}
    </div>
  </>
}

export function Live() {
  const [revision, setRevision] = useState(0)
  const { board, link, last } = useMonitor(revision)
  const current = link === 'online'
  return <div className="liveBoard" data-link={link}>
    <div className="intro">
      <div><div className="eyebrow">기록 · 모의 작업 전용</div><h2>운영 현황</h2></div>
      <div className="linkInfo">
        <div><span role="status"><Radio size={16}/>{status[link]}</span>
          <small>{last ? '마지막 확인 ' + clock(last) : '수신 대기'}</small></div>
        <button className="outline" aria-label="다시 연결" title="다시 연결" onClick={() => setRevision(r => r + 1)}>
          <RefreshCw size={16}/></button>
      </div>
    </div>
    {!current && <div className="alarm" role="alert"><Unplug size={19}/>
      {board ? '갱신이 중단됐습니다. 마지막으로 확인한 이력입니다.' :
        link === 'connecting' ? '운영 서버에 연결하고 있습니다.' : '운영 서버 연결을 확인하세요. 자동으로 다시 시도합니다.'}
    </div>}
    {board && <Dashboard board={board}/>}
  </div>
}

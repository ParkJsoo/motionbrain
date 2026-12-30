import { createContext, useContext, useEffect, useRef, useState } from 'react'
import { createRoot } from 'react-dom/client'
import {
  Activity, Boxes, ClipboardList, Factory, Route, ArrowRight, Bot, Camera, ChevronRight, CircleAlert, CircleHelp,
  CirclePause, Clock3, Crosshair, Eye, Gauge, History, Joystick, LayoutGrid, ListChecks,
  LockKeyhole, Maximize2, Minimize2, Orbit, PanelLeft, Pause, Play, RotateCcw,
  Radio, ScanEye, ShieldCheck, TriangleAlert, X,
} from 'lucide-react'
import {
  decision, deficit, duration, finalAngle, minimum, retreat,
  stageAt, stages, timestamp, trials,
} from './record'
import './styles.css'
import { Sorting } from './Sorting'
import { Production } from './Production'
import { ArmCell } from './ArmCell'
import { Fleet } from './Fleet'
import { Live } from './Live'
import { Manual } from './Manual'
import { Monitor } from './Monitor'
import { Simulation } from './Simulation'
import { axes } from './simProtocol'

type Services = { sorting?: boolean, production?: boolean, dispatch?: boolean, fleet?: boolean, live: boolean, control: 'authorized' | 'simulation' | null }
const offline: Services = { live: false, control: null }
const ServicesContext = createContext<Services>(offline)

async function capabilities(): Promise<Services> {
  if (location.protocol !== 'http:' || location.hostname !== '127.0.0.1') return offline
  try {
    const response = await fetch('/capabilities', { redirect: 'error', signal: AbortSignal.timeout(3000) })
    if (!response.ok) return offline
    const { live, control, fleet, dispatch, production, sorting } = await response.json()
    if (typeof live === 'boolean' && [null, 'simulation', 'authorized'].includes(control)) return { live, control, sorting: sorting === true, production: production === true, fleet: fleet === true, dispatch: dispatch === true }
  } catch { /* Static record viewers have no gateway. */ }
  return offline
}

function ServiceGuide() {
  return <section className="copy">
    <h3>현재 서버에서 지원하지 않는 화면입니다.</h3>
    <p>운영 백엔드를 준비하고 web/ops에서 <code>npm run console</code>을 실행한 뒤 터미널에 표시된 주소를 여세요.</p>
    <a className="outline" href="#overview">시험 기록 보기</a>
  </section>
}
const pages = [
  { id: 'live', title: '실시간 관제', Icon: Radio },
  { id: 'production', title: '생산 관리', Icon: ClipboardList },
  { id: 'cell', title: '팔 작업장', Icon: Factory },
  { id: 'sorting', title: '분류 평가', Icon: Boxes },
  { id: 'fleet', title: '다중 로봇', Icon: Route },
  { id: 'overview', title: '통합 관제', Icon: LayoutGrid },
  { id: 'monitor', title: '모니터링', Icon: Activity },
  { id: 'control', title: '조작 콘솔', Icon: Joystick },
  { id: 'missions', title: '작업 관리', Icon: ListChecks },
  { id: 'vision', title: '영상 분석', Icon: ScanEye },
  { id: 'incidents', title: '시험 장애', Icon: TriangleAlert },
]

function currentPage() {
  if (location.hash === '#manual') return { id: 'manual', title: '실물 수동 조작', Icon: Gauge }
  if (location.hash === '#authorized') return { id: 'authorized', title: '모의 조작', Icon: Joystick }
  if (location.hash === '#simulation') return { id: 'simulation', title: '모의 조작', Icon: Joystick }
  return pages.find(p => '#' + p.id === location.hash) ?? pages.find(p => p.id === 'overview')!
}

function App() {
  const [page, setPage] = useState(currentPage)
  const services = useContext(ServicesContext)
  const workcell = ['production', 'cell', 'sorting'].includes(page.id)
  const sim = page.id === 'simulation' || page.id === 'authorized'
  const [collapsed, setCollapsed] = useState(false)
  const [position, setPosition] = useState(16)
  const help = useRef<HTMLDialogElement>(null)
  const [manual, setManual] = useState(false)
  useEffect(() => {
    if (services.control === 'authorized' && services.live) {
      fetch('/manual', { method: 'HEAD', redirect: 'error', signal: AbortSignal.timeout(3000) })
        .then(response => setManual(response.status === 204), () => setManual(false))
    }
  }, [services])
  useEffect(() => {
    function navigate() {
      setPage(currentPage())
      window.scrollTo(0, 0)
    }
    window.addEventListener('hashchange', navigate)
    return () => window.removeEventListener('hashchange', navigate)
  }, [])
  useEffect(() => { document.title = 'MotionBrain · ' + page.title }, [page])

  return <div className={collapsed ? 'shell compact' : 'shell'}>
    <aside>
      <a className="brand" href="#overview" aria-label="MotionBrain 홈"><Orbit size={30}/><span>MotionBrain</span></a>
      <nav aria-label="관제 메뉴">
        {pages.filter(item => (item.id !== 'live' || services.live) && (item.id !== 'fleet' || services.fleet) && (item.id !== 'production' || services.production)).map(({ id, title, Icon }) =>
          <a href={'#' + (id === 'control' && services.control ? services.control : id)} key={id} title={title} aria-current={(sim ? 'control' : page.id) === id ? 'page' : undefined}>
            <Icon size={19}/><span>{title}</span>
          </a>)}
        {manual && <a href="#manual" title="실물 수동 조작" aria-current={page.id === 'manual' ? 'page' : undefined}>
          <Gauge size={19}/><span>실물 수동 조작</span>
        </a>}
      </nav>
      <div className="sideFoot">
        <div className="robot"><Bot size={21}/><span>{page.id === 'fleet' ? 'Office · L1' : workcell ? '고정 팔 2대' : '5축 로봇팔'}<small>MotionBrain</small></span></div>
      </div>
    </aside>
    {page.id === 'manual' ? <div className="body">
      <header>
        <button className="icon collapse" aria-label="사이드바 전환" aria-expanded={!collapsed}
          onClick={() => setCollapsed(!collapsed)}><PanelLeft size={18}/></button>
        <h1>{page.title}</h1>
        <span className="mode"><Joystick size={16}/>현장 전용</span>
      </header>
      <main>{manual ? <Manual/> : <section className="copy">이 서버에서는 실물 수동 조작이 꺼져 있습니다.</section>}</main>
    </div> : <div className="body">
      <header>
        <button className="icon collapse" aria-label="사이드바 전환" aria-expanded={!collapsed}
          onClick={() => setCollapsed(!collapsed)}><PanelLeft size={18}/></button>
        <h1>{page.title}</h1>
        {page.id === 'fleet' || workcell ? <span className="mode"><History size={16}/>시뮬레이션 전용</span> : sim ? <a className="mode" href="#control"><History size={16}/>기록 보기</a> :
        page.id === 'live' ? <span className="mode"><Radio size={16}/>운영 서버</span> :
        <button className="mode" onClick={() => help.current?.showModal()} aria-label="기록 모드 안내">
          <History size={16}/>기록 모드<CircleHelp size={14}/>
        </button>}
        <span className="lock"><LockKeyhole size={14}/>{sim || page.id === 'production' ? '실물 미연결' : services.dispatch && page.id === 'fleet' ? '모의 배차' : '읽기 전용'}</span>
      </header>
      <main>
        {page.id === 'sorting' ? <Sorting preload={!!services.sorting}/> :
          page.id === 'production' ? (services.production ? <Production/> : <section className="copy">생산 관리 전용 서버에서 접속하세요.</section>) :
          page.id === 'cell' ? <ArmCell/> : page.id === 'fleet' ? (services.fleet ? <Fleet dispatch={services.dispatch}/> : <section className="copy">Office 기록 전용 서버에서만 재생할 수 있습니다.</section>) :
          (sim && page.id !== services.control) || (page.id === 'live' && !services.live) ? <ServiceGuide/> :
          sim ? <Simulation key={page.id} audited={page.id === 'authorized'}/> : page.id === 'live' ? <Live/> : page.id === 'monitor' ? <Monitor/> : page.id === 'missions' ? <Missions onView={() => setPosition(16)}/> : <>
          <div className="intro">
            <div>
              <div className="eyebrow">전체 팔 개발 시험 <ChevronRight size={14}/> 5회차
                <a className="outcome" href="#incidents"><CircleAlert size={13}/>실패 · 후퇴 종료각 미달</a>
              </div>
              <h2>탁상 물체 집기 및 복귀</h2>
            </div>
            <a className="outline" href="#missions"><ListChecks size={16}/>작업 목록</a>
          </div>
          <Review key={page.id} view={page.id} initial={position} remember={setPosition}/>
        </>}
      </main>
    </div>}
    <dialog ref={help} aria-labelledby="about">
      <div className="panelTitle"><h3 id="about">기록 안내</h3>
        <button className="icon" aria-label="닫기" onClick={() => help.current?.close()}><X size={19}/></button>
      </div>
      <div className="copy">
        <p>모니터링에서는 공개된 두 시점의 편집 영상 또는 직접 선택한 관측 기록을 조회합니다. 알림 확인은 이 화면을 떠나면 초기화됩니다.</p>
        <p>공개된 전체 팔 개발 시험 5건 중 5회차의 외부 카메라 영상을 재생합니다. 사람이 물체와 팔의 시작 자세를 준비했습니다.</p>
        <p>단계는 편집 영상의 자막을 기준으로 표시합니다. 현재 장치 상태를 조회하거나 로봇에 명령을 보내지 않습니다.</p>
        <p>당시 결과를 그대로 유지했습니다. 고정 정책의 반복 성능과 정지 후 3초간 안정성은 확인하지 않았습니다.</p>
      </div>
    </dialog>
  </div>
}

type ReviewProps = {
  view: string
  initial: number
  remember: (at: number) => void
}

function Review({ view, initial, remember }: ReviewProps) {
  const video = useRef<HTMLVideoElement>(null)
  const [time, setTime] = useState(initial)
  const [playing, setPlaying] = useState(false)
  const [expanded, setExpanded] = useState(false)
  const [error, setError] = useState(false)
  const [speed, setSpeed] = useState(1)
  const active = stageAt(time)

  useEffect(() => {
    if (!expanded) return
    const previous = document.body.style.overflow
    document.body.style.overflow = 'hidden'
    const escape = (e: KeyboardEvent) => { if (e.key === 'Escape') setExpanded(false) }
    window.addEventListener('keydown', escape)
    return () => {
      window.removeEventListener('keydown', escape)
      document.body.style.overflow = previous
    }
  }, [expanded])

  function syncTime(t: number) {
    setTime(t)
    remember(t)
  }
  function seek(t: number) {
    const el = video.current
    if (!el || error) return
    el.pause()
    if (el.readyState >= 1) el.currentTime = t
    syncTime(t)
  }
  async function toggle() {
    const el = video.current
    if (!el) return
    if (!el.paused) return el.pause()
    if (time >= duration - 0.001) el.currentTime = 0
    try { await el.play() } catch (e) {
      if (!(e instanceof DOMException && e.name === 'AbortError')) setError(true)
    }
  }

  return <>
    <div className="workspace">
      <section className={'player' + (expanded ? ' expanded' : '')} onKeyDown={e => {
        if (!expanded || e.key !== 'Tab') return
        const controls = e.currentTarget.querySelectorAll<HTMLElement>('button:enabled,input:enabled,select:enabled')
        const first = controls[0], last = controls[controls.length - 1]
        if (e.shiftKey && e.target === first) { e.preventDefault(); last.focus() }
        if (!e.shiftKey && e.target === last) { e.preventDefault(); first.focus() }
      }}>
        <div className="panelTitle">
          <h3><Camera size={18}/>외부 카메라</h3>
          <button className="icon" aria-label={expanded ? '축소' : '영상 확대'} onClick={() => setExpanded(!expanded)}>
            {expanded ? <Minimize2 size={18}/> : <Maximize2 size={18}/>}
          </button>
        </div>
        <div className="picture">
          <video ref={video} muted playsInline preload="auto" src="./whole-arm-cycle.mp4"
            aria-label="5회차 외부 카메라 기록" onLoadedMetadata={e => { e.currentTarget.currentTime = Math.min(time, e.currentTarget.duration) }}
            onTimeUpdate={e => syncTime(e.currentTarget.currentTime)}
            onPlay={() => setPlaying(true)} onPause={() => setPlaying(false)} onError={() => setError(true)}/>
          {error ? <div className="fallback">영상을 재생할 수 없습니다. MP4 파일과 브라우저 지원을 확인하세요.</div> :
            <button className="hit" onClick={toggle} aria-label={playing ? '영상 일시정지' : '영상 재생'}>
              <span className="scene">{playing ? <Activity size={15}/> : <CirclePause size={15}/>}{active.name}</span>
            </button>}
        </div>
        <div className="transport">
          <button className="icon" aria-label={playing ? '일시정지' : '재생'} disabled={error} onClick={toggle}>
            {playing ? <Pause size={17} fill="currentColor"/> : <Play size={17} fill="currentColor"/>}
          </button>
          <button className="icon" aria-label="처음으로" disabled={error} onClick={() => seek(0)}><RotateCcw size={16}/></button>
          <span className="timer">{timestamp(time)} <span>/ {timestamp(duration)}</span></span>
          <input aria-label="영상 위치" type="range" min={0} max={duration} step="any" value={time}
            disabled={error} onChange={e => seek(e.currentTarget.valueAsNumber)}
            style={{background: 'linear-gradient(to right, var(--accent) ' + time/duration*100 + '%, #384554 0)'}}/>
          <select aria-label="재생 속도" value={speed} disabled={error} onChange={e => {
            const value = Number(e.target.value)
            if (video.current) video.current.playbackRate = value
            setSpeed(value)
          }}>
            {[0.5, 1, 1.5, 2].map(n => <option key={n} value={n}>{n}×</option>)}
          </select>
        </div>
      </section>
      {view === 'control' ? <Control/> : view === 'vision' ? <Vision seek={seek} disabled={error}/> :
        <section className="steps">
          <div className="panelTitle"><h3><ListChecks size={19}/>작업 단계</h3><small>단계 시작</small></div>
          <div className="stepList">
            {stages.map((stage, i) =>
              <button key={stage.name} aria-current={!error && active === stage ? 'step' : undefined}
                disabled={error} onClick={() => seek(stage.at)}>
                <span className="number">{active === stage && !error ? <Play size={12} fill="currentColor"/> : '0' + (i + 1)}</span>
                {stage.name}<span className="timer">{timestamp(stage.at)}</span>
              </button>)}
          </div>
        </section>}
    </div>
    {view === 'incidents' ? <Incident disabled={error} seek={seek}/> :
      view === 'overview' ? <Summary/> :
      <section className="note"><h3><Eye size={18}/>{error ? '영상 미확인' : active.name + ' 단계'}</h3>
        <p>{error ? '단계별 기록은 영상을 불러온 뒤 표시됩니다.' : active.detail}</p></section>}
  </>
}

function Summary() {
  return <section className="summary">
    <div className="panelTitle"><h3><Activity size={18}/>작업 결과</h3>
      <a className="link" href="#incidents">판정 근거 보기 <ArrowRight size={15}/></a>
    </div>
    <div className="metrics">
      <div><small>최종 판정</small><strong className="fail"><CircleAlert size={19}/>실패</strong></div>
      <div><small>후퇴 종료 결정각</small><strong>{decision}°</strong></div>
      <div><small>기준 하한</small><strong>{minimum}°</strong></div>
      <div><small>정지 후 5축 출력</small><strong className="off"><ShieldCheck size={19}/>OFF</strong></div>
    </div>
    <div className="notice"><TriangleAlert size={16}/>후퇴 종료를 결정한 각도가 기준보다 {deficit}° 낮았습니다.</div>
  </section>
}

function Incident({ seek, disabled }: { seek: (t: number) => void, disabled: boolean }) {
  return <section className="note">
    <h3 className="fail"><TriangleAlert size={18}/>후퇴 종료각 미달 · 실패</h3>
    <p>어깨각 {decision}°에서 종료를 결정해 시연 하한 {minimum}°에 {deficit}° 못 미쳤습니다.
      최종 측정값 {finalAngle}°와 5축 출력 OFF는 종료 결정 이후의 기록입니다.</p>
    <p>마지막 영상에서 물체는 직립했습니다. 이후 3초간의 안정성은 확인하지 못했습니다.</p>
    <button disabled={disabled} className="outline" onClick={() => seek(retreat.at)}><History size={16}/>후퇴 시작으로 이동</button>
  </section>
}

function Control() {
  const { control } = useContext(ServicesContext)
  return <section>
    <div className="panelTitle"><h3><Joystick size={19}/>축별 제어</h3><small>조작 잠금</small></div>
    <div className="copy">
      <p>기록 모드에서는 조작할 수 없습니다. 출력은 시험 종료 시점의 기록입니다.</p>
      {control ? <a className="outline" href={'#' + control}><Joystick size={16}/>모의 조작 열기<ArrowRight size={14}/></a>
        : <p>모의 조작은 <code>npm run console</code>으로 시작한 통합 서버에서 열 수 있습니다.</p>}
      {axes.map((name, i) =>
        <div className="axis" key={name}><span>M{i + 1}　{name}</span><b>OFF</b>
          <button disabled aria-label={name + ' 음의 방향'}>−</button><button disabled aria-label={name + ' 양의 방향'}>+</button></div>)}
    </div>
  </section>
}

function Vision({ seek, disabled }: { seek: (t: number) => void, disabled: boolean }) {
  return <section>
    <div className="panelTitle"><h3><Crosshair size={18}/>영상 관측</h3></div>
    <div className="copy">
      <p>외부 영상에서 측정한 물체 하단의 위치입니다. 픽셀 차이는 실제 이동 거리와 다릅니다.</p>
      <div className="axis">시작 위치<b>y = 834px</b></div>
      <div className="axis">들어 올린 위치<b>y = 668px</b></div>
      <div className="axis">상승량 / 목표<b>166 / 226.25px</b></div>
      <button className="outline" disabled={disabled} onClick={() => seek(16)}><Clock3 size={16}/>들기 장면 보기</button>
      <p>집게 위 영상과 프레임별 검출 원본은 이 기록에 포함되지 않았습니다.</p>
    </div>
  </section>
}

function Missions({ onView }: { onView: () => void }) {
  const [filter, setFilter] = useState('전체')
  return <>
    <div className="intro"><div><div className="eyebrow">탁상 물체 집기 및 복귀</div><h2>전체 팔 개발 시험</h2></div></div>
    <section>
      <div className="panelTitle"><h3><Gauge size={18}/>모터 구동 {trials.filter(t => t.started).length} / {trials.length}건</h3>
        <select aria-label="작업 결과 필터" value={filter} onChange={e => setFilter(e.target.value)}>
          {['전체', '미시작', '중단', '실패'].map(v => <option key={v}>{v}</option>)}
        </select>
      </div>
      {trials.filter(t => filter === '전체' || t.result === filter).map(t =>
        <div key={t.id} className="row">
          <b>{t.id}회차</b><span className={t.id === 5 ? 'fail' : ''}>{t.result}</span>
          <span>{t.reason}</span>
          {t.id === 5 ? <a className="link" href="#overview" onClick={onView}>기록 보기 <ArrowRight size={15}/></a> : <small>요약만 제공</small>}
        </div>)}
    </section>
    <p>시험마다 정책과 펌웨어가 달라 고정 정책 성공률을 계산하지 않습니다.</p>
  </>
}

void capabilities().then(services => {
  createRoot(document.getElementById('root')!).render(
    <ServicesContext.Provider value={services}><App/></ServicesContext.Provider>)
})

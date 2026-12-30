import { createPortal } from 'react-dom'
import { createRoot } from 'react-dom/client'
import { useEffect, useLayoutEffect, useState } from 'react'
import { LayoutDashboard, SlidersHorizontal, Logs, ShieldAlert, LogOut, Orbit, Radio, KeyRound, CircleUserRound, ExternalLink } from 'lucide-react'
import './styles.css'
import { Manual } from './Manual'
import { useMonitor } from './monitor'
import { Overview, stamp } from './Overview'
import { Inspector, Records } from './Records'
import './platform.css'

const navigation = [
  ['home','운영 현황',LayoutDashboard], ['control','수동 조작',SlidersHorizontal],
  ['events','운영 이력',Logs], ['incidents','장애 관리',ShieldAlert],
] as const
type Destination = typeof navigation[number][0]

function MonitorWindow({ data, locked }: { data: NonNullable<ReturnType<typeof useMonitor>['monitor']>, locked:boolean }) {
  const [target, setTarget] = useState<HTMLElement | null>(null)
  const [blocked, setBlocked] = useState(false)
  useLayoutEffect(()=>{
    const popup = target?.ownerDocument.defaultView
    if (!popup) return
    const close = ()=>setTarget(null)
    const timer = window.setInterval(()=>{ if (popup.closed) close() },500)
    const shutdown = ()=>{ if (!popup.closed) popup.close() }
    window.addEventListener('pagehide',shutdown)
    popup.addEventListener('pagehide',close)
    return ()=>{
      window.removeEventListener('pagehide',shutdown)
      window.clearInterval(timer)
      if (!popup.closed && target?.ownerDocument.defaultView) {
        popup.removeEventListener('pagehide',close)
        popup.close()
      }
    }
  },[target])
  function open() {
    const current = target?.ownerDocument.defaultView
    if (current && !current.closed) return current.focus()
    const popup = window.open('', '_blank', 'popup,width=1130,height=920')
    setBlocked(!popup)
    if (!popup) return
    popup.opener = null
    const doc = popup.document
    doc.title = '운영 현황 · MotionBrain'
    for (const style of document.querySelectorAll('link[rel=stylesheet],style')) doc.head.append(style.cloneNode(true))
    setTarget(doc.body)
  }
  return <>
    <button className="detach" disabled={locked} onClick={open} title="운영 현황을 조회 전용 창에 표시">
      <ExternalLink/>{target?'현황 창 보기':'운영 현황 새 창'}
    </button>
    {blocked && <span role="alert">팝업 차단됨</span>}
    {target && createPortal(<div className="manualShell detached"><main>
      {!data.storage && <div className="banner">운영 기록 저장 불가</div>}
      <Overview data={data}/>
    </main></div>,target)}
  </>
}

function Console() {
  const { monitor, busy, login, failure, leave, credential, run } = useMonitor()
  const [page, setPage] = useState<Destination>('home')
  const [locked, lock] = useState(false)
  const [selected, inspect] = useState<number | null>(null)
  const [revision,refresh] = useState(0)
  const [dirty,setDirty] = useState(false)
  const [available,setAvailable] = useState<boolean>()
  useEffect(()=>{
    const abort = new AbortController()
    fetch('/manual', { method:'HEAD', cache:'no-store', redirect:'error',
      signal: AbortSignal.any([abort.signal,AbortSignal.timeout(3000)]) })
      .then(res=>setAvailable(res.status===204),()=>setAvailable(false))
    return ()=>abort.abort()
  },[])
  useEffect(()=>{
    if (!monitor) {
      setPage('home')
      inspect(null)
      setDirty(false)
      lock(false)
    }
  },[!!monitor])
  const data = monitor
  const canControl = data && data.role !== 'viewer'
  const go = (target: Destination) => {
    if (!data || locked || (target==='control' && !canControl)) return
    setPage(target)
    window.scrollTo(0,0)
  }
  const alert = data?.summary?.active
  return <div className="manualShell">
    <aside>
      <div className="brand"><Orbit/>MotionBrain</div>
      <nav aria-label="관제 메뉴">{navigation.map(([id,title,Icon])=>
        <button key={id} disabled={!data || locked || (id==='control' && !canControl)} aria-current={page===id?'page':undefined}
          onClick={()=>go(id)}><Icon/>{title}{id==='incidents' && !!alert && <b>{alert}</b>}</button>
      )}</nav>
      <div className="station"><Radio/><div>OWI-535<small>로봇팔 · 5축</small></div></div>
    </aside>
    <div className="workspace">
      <header className="topbar">
        <h1>로봇팔 관제</h1>
        <span className="linkState" data-live={!!data}><i/>{data?'관제 연결됨':'연결 대기'}</span>
        {data && <>
          <MonitorWindow data={data} locked={locked}/>
          <time>{stamp(data.now)}</time>
          <span className="account"><CircleUserRound/>{data.actor} · {{viewer:'조회자',operator:'운영자',admin:'관리자'}[data.role]}</span>
          <button aria-label="로그아웃" title="로그아웃" disabled={locked} onClick={()=>leave()}><LogOut/></button>
        </>}
      </header>
      <main className={page==='home'?'dashboard':''}>
        {!data && <section className="signin">
          {!available ? <span className="fail" role="status">{available===undefined?'관제 서버 확인 중':'제어기 미연결 · 현장 서버의 장치 설정을 확인하세요.'}</span> :
            <form onSubmit={e=>{
              e.preventDefault()
              const input=e.currentTarget.elements.namedItem('credential') as HTMLInputElement
              login(input.value)
              input.value=''
            }}>
              <KeyRound/><b>운영자 인증</b>
              <input name="credential" aria-label="운영 토큰" placeholder="운영 토큰" type="password" autoComplete="off" required pattern="[a-f0-9]{64}" disabled={busy}/>
              <button className="primary" disabled={busy}>{busy?'확인 중':'관제 연결'}</button>
              <span className={failure?'fail':''} role="status">{failure || '상태 조회 후 수동 조작에서 제어기를 연결하세요.'}</span>
            </form>}
        </section>}
        {data && !data.storage && <div className="banner" role="alert">기록 저장소 확인 필요 · 새 구동 잠금</div>}
        {data?.health.issue && page!=='control' && <div className="banner" role="alert">제어기 상태 확인 실패 · {data.health.issue}</div>}
        {(!data || page==='home') && <Overview data={data} go={go} inspect={inspect}/>}
        {canControl && <Manual active={page==='control'} overview={page==='home'} onLock={lock} credential={credential} monitor={data}/>}
        {data && (page==='events' || page==='incidents') && <Records key={page} revision={revision} data={data} run={run}
          incidents={page==='incidents'} inspect={inspect}/>}
        {data && selected!=null && <Inspector key={selected} id={selected} data={data} run={run}
          inspect={inspect} changed={()=>setDirty(true)} close={()=>{
            inspect(null)
            if (dirty) refresh(v=>v+1)
            setDirty(false)
          }}/>}
      </main>
    </div>
  </div>
}

if (location.hash) history.replaceState(null, '', location.pathname)
createRoot(document.getElementById('root')!).render(<Console/>)

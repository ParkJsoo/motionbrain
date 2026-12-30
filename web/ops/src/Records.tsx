import { useEffect, useRef, useState } from 'react'
import { ChevronLeft, ChevronRight, ListFilter, RefreshCw, Search, X } from 'lucide-react'
import { Kind, labels, stamp } from './Overview'
import type { Detail, EventRow, Monitor, Page, Report } from './opsProtocol'
import type { Run } from './monitor'

type Props = { data: Monitor, run: Run, inspect: (id:number)=>void }
type Query = Extract<Report, { type:'query' }>
const events = { all:'전체 이벤트', commands:'명령 전체', sent:'전송', accepted:'응답', verified:'출력 확인', session:'연결', review:'장애 조치' }
const faults = { active:'미처리', resolved:'처리 완료', fault:'전체 장애' }

export function Records({ data, run, inspect, incidents, revision }: Props & { incidents: boolean, revision: number }) {
  const [items,setItems] = useState<Page>()
  const [busy,setBusy] = useState(false)
  const [error,setError] = useState('')
  const [trail,setTrail] = useState<number[]>([])
  const [at,setAt] = useState(0)
  const [filter,setFilter] = useState<Query['filter']>(incidents?'active':'all')
  const [text,setText] = useState('')
  const [period,setPeriod] = useState(0)
  const [query,setQuery] = useState<Query>({type:'query',filter,text,before:0,since:0,until:0})
  useEffect(()=>{
    let live = true
    setBusy(true)
    setError('')
    run(query).then(result=>{
      if (live) { setItems(result); setAt(Date.now()) }
    },e=>{ if (live) { setItems(undefined); setError(e.message) } })
      .finally(()=>{ if (live) setBusy(false) })
    return ()=>{ live=false }
  }, [query, revision])
  function reload(next = filter, days = period) {
    setTrail([])
    setQuery({type:'query',filter:next,text,before:0,since:days ? data.now-days*86400000 : 0,until:0})
  }

  return <>
    <div className="intro"><div><h2>{incidents?'장애 관리':'운영 이력'}</h2><span>{incidents?'접수 · 조치 기록 · 처리 완료':'실행자 · 전송 · 응답 · 출력 확인'}</span></div>
      <button className="outline" disabled={busy} onClick={()=>reload()}><RefreshCw/>새로고침</button></div>
    <section className="records">
      <form className="filters" onSubmit={e=>{ e.preventDefault(); if (!busy) reload() }}>
        <ListFilter/>
        <select aria-label="기록 구분" disabled={busy} value={filter} onChange={e=>{
          const value = e.target.value as Query['filter']
          setFilter(value); reload(value)
        }}>{Object.entries(incidents?faults:events).map(([id,name])=><option key={id} value={id}>{name}</option>)}</select>
        <select aria-label="조회 기간" disabled={busy} value={period} onChange={e=>{
          const value=Number(e.target.value)
          setPeriod(value); reload(filter,value)
        }}>{[[0,'전체 기간'],[1,'24시간'],[7,'7일'],[30,'30일']].map(([id,name])=><option key={id} value={id}>{name}</option>)}</select>
        <input aria-label="기록 검색" placeholder="실행자, 명령, 원인 검색" maxLength={80} value={text} onChange={e=>setText(e.target.value)}/>
        <button className="primary" disabled={busy}><Search/>검색</button>
      </form>
      <div className="row headerRow"><span>발생 시각</span><span>{incidents?'처리 상태':'유형'}</span><span>항목</span><span>상세</span><span>실행자</span><span/></div>
      {error && <p className="fail">{error}</p>}
      {busy ? <p>조회 중…</p> : items && !items.items.length ? <p>조건에 맞는 기록이 없습니다.</p> :
        items?.items.map(row=><button key={row.id} className="row" onClick={()=>inspect(row.id)}>
          <time>{stamp(row.at,true)}</time><Kind row={row}/><b>{row.action}</b><span>{row.detail}</span><span>{row.actor}</span><ChevronRight/>
        </button>)}
      <footer><small>{at ? stamp(at)+' 조회' : ''}　최신순 · 최대 40건씩</small>
        <button disabled={busy || !trail.length} onClick={()=>{
          setQuery({...query,before:trail.at(-1)!});setTrail(trail.slice(0,-1))
        }}><ChevronLeft/>이전</button>{trail.length+1}
        <button disabled={busy || !items?.more} onClick={()=>{
          setTrail([...trail,query.before]);setQuery({...query,before:items!.items.at(-1)!.id})
        }}>다음<ChevronRight/></button>
      </footer>
    </section>
  </>
}

function Sequence({ rows, selected, inspect }: { rows: EventRow[], selected: number, inspect: Props['inspect'] }) {
  return <div className="sequence">{rows.map(r=><button key={r.id} aria-current={selected===r.id} onClick={()=>inspect(r.id)}>
    <time title={stamp(r.at,true)}>{stamp(r.at,true).slice(11)}</time><span>{labels[r.kind]}</span>
    <span><b>{r.action}</b><small>{r.detail} · {r.actor}{r.duration!=null?' · '+r.duration+' ms':''}</small></span>
  </button>)}</div>
}

export function Inspector({ data, run, inspect, id, close, changed }: Props & { id:number, close:()=>void, changed:()=>void }) {
  const ref=useRef<HTMLDialogElement>(null)
  const [detail,setDetail]=useState<Detail | null>(null)
  const [error,setError]=useState('')
  const [note,setNote]=useState('')
  const [busy,setBusy]=useState(true)
  const [version,setVersion]=useState(0)
  useEffect(()=>{
    const dialog=ref.current!
    dialog.showModal()
    return ()=>dialog.close()
  },[])
  useEffect(()=>{
    let live=true
    setBusy(true)
    run({type:'inspect',id}).then(result=>{
      if (!live) return
      setDetail(result)
      if (!result) setError('기록을 찾을 수 없습니다.')
    }, e=>{ if(live) setError(e.message) }).finally(()=>{ if (live) setBusy(false) })
    return ()=>{ live=false }
  },[id,version])

  async function review() {
    if (busy || !note.trim()) return
    setBusy(true)
    setError('')
    try {
      const result=await run({ type:'review', id, note, state:detail?.event.state==='open'?'ack':'resolved' })
      if (result.blocked) return setError('새 제어기 상태를 확인한 후 종결할 수 있습니다.')
      if (result.conflict) setError('다른 담당자가 상태를 변경했습니다. 현재 상태를 확인하세요.')
      setNote('')
      setVersion(v=>v+1)
      changed()
    } catch (e) { setError((e as Error).message) }
    finally { setBusy(false) }
  }
  const event=detail?.event
  const context=event?.context
  const sample=context?.sample
  return <dialog className="inspector" ref={ref} onCancel={e=>{e.preventDefault();if(!busy)close()}}>
    <div className="panelTitle"><h3>기록 상세　#{id}</h3><button aria-label="상세 닫기" disabled={busy} onClick={close}><X/></button></div>
    <div className="detailBody">
      {busy && <p>조회 중…</p>}
      {error && <p className="fail" role="alert">{error}</p>}
      {!busy && detail && event && <>
        <Kind row={event}/><h2>{event.action}</h2><p>{event.detail}</p>
        <dl>
          <dt>기록 시각</dt><dd>{stamp(event.at,true)}</dd>
          <dt>실행자</dt><dd>{event.actor}</dd>
          {event.request && <><dt>명령 ID</dt><dd>{event.request}</dd></>}
          {event.session && <><dt>조작 연결</dt><dd>{event.session}</dd></>}
          {event.duration!=null && <><dt>응답 대기</dt><dd>{event.duration} ms</dd></>}
          {context && <>
            <dt>직전 관측</dt><dd>{sample ? stamp(sample.at,true)+' · '+sample.reading.state : '미확인'}</dd>
            <dt>5축 PWM</dt><dd>{sample?.reading.pwm.join(' / ') ?? '미확인'}</dd>
            <dt>M4 어깨</dt><dd>{sample?.reading.angle!=null?sample.reading.angle.toFixed(2)+'°':'미확인'}</dd>
            {(['external','gripper'] as const).map(k=>{
              const frame=context.cameras[k]
              return <div key={k}><dt>{k==='external'?'외부':'집게 위'} 영상</dt><dd>{frame?'#'+frame.sequence+' · '+(event.at-frame.at)+' ms 전':'미확인'}</dd></div>
            })}
          </>}
        </dl>
        {event.state && event.state!=='resolved' && data.role!=='viewer' &&
          <form className="review" onSubmit={e=>{e.preventDefault();void review()}}>
            <label>조치 내용<textarea required maxLength={300} value={note} onChange={e=>setNote(e.target.value)} placeholder="확인한 원인과 조치 내용을 입력하세요."/></label>
            <button className="primary" disabled={!note.trim() || /[a-f0-9]{64}/i.test(note)}>{event.state==='open'?'장애 접수':'처리 완료'}</button>
            <small>처리 상태만 변경됩니다. 장치를 재가동하지 않습니다.</small>
          </form>}
        {detail.related.length>0 && <><h3>{event.request?'동일 명령':'관련 조치'}</h3>
          <Sequence rows={detail.related} selected={id} inspect={inspect}/></>}
        <h3>전후 5분 · 각 10건 이내</h3>
        <Sequence rows={detail.nearby} selected={id} inspect={inspect}/>
      </>}
    </div>
  </dialog>
}

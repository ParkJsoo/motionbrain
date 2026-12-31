import { isCurrentObservation } from '../contracts/incident'
import { useEffect, useState } from 'react'
import { Activity, ArrowRight, Camera, CheckCircle2, ChevronRight, Cpu, Database, Timer, Radio, TriangleAlert, SlidersHorizontal } from 'lucide-react'
import { ObserverFeeds } from './ManualFeed'
import { joints, cameraLimitMs, cameraNames } from '../contracts/manual'
import type { EventRow, Monitor, Sample } from '../contracts/operations'

export const labels = { intent: '준비', sent: '전송', accepted: '응답', verified: '출력 확인', session: '연결', fault: '장애', review: '조치' }
export const stages = { open: '신규', ack: '처리 중', resolved: '처리 완료' }
export function stamp(at: number, full = false) {
  const date = new Date(at)
  return (full ? date.toLocaleDateString('sv-SE') + ' ' : '') + date.toTimeString().slice(0,8) +
    (full ? '.' + String(at % 1000).padStart(3,'0') : '')
}
export function Kind({ row }: { row: EventRow }) {
  return <span className="kind" data-kind={row.state || row.kind}>{row.state ? stages[row.state] : labels[row.kind]}</span>
}
type Props = {
  data: Monitor | null
  go?: (page: 'control'|'events'|'incidents') => void
  inspect?: (id: number) => void
}
function current(data: Monitor | null) {
  const phase = data?.health.phase
  if (phase && !['idle', 'armed', 'running'].includes(phase)) return null
  const sample = data?.health.sample
  return data && sample && !data.health.issue && isCurrentObservation(data.now, sample.at) ? sample : null
}
function Trend({ samples }: { samples: Sample[] }) {
  const [timing, setTiming] = useState(false)
  const points = samples.map(s => ({ at: s.at, y: timing ? s.elapsed : s.reading.angle }))
  const values = points.flatMap(p => p.y == null ? [] : [p.y])
  const unit = timing ? ' ms' : '°'
  const low = timing || !values.length ? 0 : Math.floor(Math.min(...values) - 0.2)
  const high = values.length ? Math.ceil(Math.max(...values) + (timing ? 5 : 0.2)) : 1
  const span = Math.max(high-low,1)
  const left = points[0]?.at, right = points.at(-1)?.at ?? 0
  let path = '', line = false
  for (const [i,p] of points.entries()) {
    if (p.y == null) { line = false; continue }
    const gap = p.at - (points[i-1]?.at ?? p.at)
    const x = (p.at-left) / Math.max(1,right-left) * 600
    const y = 106 - (p.y-low) / span * 100
    path += (line && gap >= 0 && gap < 2400 ? 'L' : 'M') + x + ',' + y + ' '
    line = true
  }
  return <section className="trend">
    <div className="panelTitle"><h3><Activity/>상태 추이</h3>
      <div className="switch">{['M4 어깨각','상태 확인 시간'].map((name,i)=>
        <button key={name} aria-pressed={timing === !!i} onClick={()=>setTiming(!!i)}>{name}</button>)}</div>
    </div>
    {values.length < 2 ? <div className="empty">수신한 관측이 두 건 이상이면 추이가 표시됩니다.</div> : <>
      <div className="chart">
        <div><span>{high}{unit}</span><span>{low}{unit}</span></div>
        <svg viewBox="0 0 600 112" preserveAspectRatio="none" role="img" aria-label={timing?'상태 확인 시간 추이':'M4 어깨각 추이'}>
          {[6,31,56,81,106].map(y=><path key={y} d={'M0 '+y+' H600'} stroke="#27394b" vectorEffect="non-scaling-stroke"/>)}
          <path d={path} stroke="#58dbca" strokeWidth="2" fill="none" vectorEffect="non-scaling-stroke"/>
        </svg>
      </div>
      <footer><span>{stamp(left)}</span>최근 {points.length}건 · {timing?'조회 또는 명령 시작부터 상태 확인까지':'M4 각도 센서'}<span>{stamp(right)}</span></footer>
    </>}
  </section>
}

export function Devices({ data }: Pick<Props,'data'>) {
  const sample = current(data)
  const health = data?.health
  const read = sample?.reading
  return <section className="devicePanel">
    <div className="panelTitle"><h3><Cpu/>장치 상태</h3><small>{sample ? stamp(sample.at)+' 기준' : '현재값 미확인'}</small></div>
    <div className="hardware">
      <div><Cpu/><b>ESP32 제어기</b><span className={read?'ok':health?.issue?'fail':''}>{read?.state || health?.issue || '확인 대기'}</span></div>
      <div><Activity/><b>M4 각도 센서</b><span>{read?.angle == null?'미확인':read.angle.toFixed(2)+'°'}</span></div>
      {(['external','gripper'] as const).map(key=>{
        const frame = health?.cameras[key]
        const age = frame && data ? data.now-frame.at : null
        const fresh = age != null && age >= 0 && age < cameraLimitMs
        return <div key={key}><Camera/><b>{cameraNames[key]}</b>
          <span className={fresh?'ok':frame?'fail':''}>{frame ? (fresh?'수신 ':'지연 ')+'#'+frame.sequence+' · '+age+' ms' : health?.videoFault?'영상 중단':data?'수신 안 함':'미확인'}</span>
        </div>
      })}
      <div><Database/><b>운영 기록</b><span className={data?.storage?'ok':data?'fail':''}>{data?data.storage?'저장 가능':'저장 불가':'미확인'}</span></div>
    </div>
    {health?.videoFault && <p className="fail">{health.videoFault}</p>}
    <div className="axes">{joints.map(({name},i)=>{
      const pwm=read?.pwm[i]
      return <div key={name}><small>M{i+1} {name}</small><b>{pwm ?? '—'}</b><i style={{width: Math.abs(pwm || 0)/255*100+'%'}}/></div>
    })}</div>
    <small className="footnote">축별 PWM · −255 ~ 255　/　카메라 시간은 마지막 수신 영상의 경과 시간</small>
  </section>
}

function List({ rows, inspect, empty }: { rows?: EventRow[], inspect: Props['inspect'], empty: string }) {
  if (!rows?.length) return <div className="empty">{rows ? <><CheckCircle2/>{empty}</> : '기록 조회 대기'}</div>
  return <div className="digest">{rows.map(row=><button key={row.id} disabled={!inspect} onClick={()=>inspect?.(row.id)}>
    <Kind row={row}/><span><b>{row.action}</b><small>{row.detail}</small></span>
    <time title={stamp(row.at,true)}>{new Date(row.at).toDateString()===new Date().toDateString()?stamp(row.at):stamp(row.at,true).slice(5,16)}</time>{inspect && <ChevronRight/>}
  </button>)}</div>
}

function useClock(packet: Monitor | null) {
  const [, repaint] = useState(0)
  useEffect(() => {
    if (!packet) return
    const tick = window.setInterval(() => repaint(n=>n+1), 80)
    return () => window.clearInterval(tick)
  }, [!!packet])
  return packet && { ...packet, now: Math.max(Date.now(), packet.now + Math.floor(performance.now() - packet.received)) }
}

export function ControllerResponse({ packet, since }: { packet: Monitor, since: number }) {
  const data = useClock(packet)!
  const sample = data.health.sample
  return <div className="faultHealth">
    <b>제어기 통신</b>
    {data.health.issue ? <span className="fail">{data.health.issue}</span> :
      sample && sample.at>since && isCurrentObservation(data.now, sample.at) ?
        <span className="ok">응답 확인 · {stamp(sample.at)}</span> : <span>새 응답 대기</span>}
  </div>
}

export function LivePanel({ packet }: { packet: Monitor }) {
  const data = useClock(packet)!
  const summary = data.summary
  const issue = summary?.issues[0]
  const sample = current(data)
  return <div className="livePanel" aria-label="운영 현황">
    <section>
      <div className="panelTitle"><h3><Activity/>운영 현황</h3><small>{sample ? stamp(sample.at) : '현재값 미확인'}</small></div>
      <div className="liveStats">
        <span>상태 확인<b>{sample ? sample.elapsed+' ms' : '—'}</b></span>
        <span>24시간 응답<b>{summary ? summary.accepted+'건' : '—'}</b></span>
        <span>미해결 장애<b className={summary?.active?'fail':''}>{summary ? summary.active+'건' : '—'}</b></span>
      </div>
      {(data.health.issue || issue) && <div className="liveFault">{data.health.issue || issue?.action+' · '+issue?.detail}</div>}
    </section>
    <Trend samples={data.samples}/>
  </div>
}

export function Overview({ data: packet, go, inspect }: Props) {
  const data = useClock(packet)
  const sample = current(data)
  const read = sample?.reading
  const stats = data?.summary
  const owner = data?.health.operator
  const phase = data?.health.phase
  const transition = phase && ['arming','pressing','releasing','ending'].includes(phase)
  return <>
    <div className="intro">
      <div><h2>운영 현황</h2><span>OWI-535　/　5축 로봇팔</span></div>
      {go ? <button className="primary" disabled={!data || data.role==='viewer'} onClick={()=>go('control')}><SlidersHorizontal/>수동 조작<ArrowRight/></button> :
        <span>조회 전용　{data && stamp(data.now)}</span>}
    </div>
    <div className="tiles">
      <section><h3><Radio/>제어기</h3><strong className={read?'ok':''}>{read?.state || (transition?'전환 중':'미확인')}</strong><small>{owner?'조작자 '+owner:data?'조작권 미점유':'인증 대기'}</small></section>
      <section><h3><Activity/>모터 출력</h3><strong>{read? read.off?'5축 OFF':'출력 감지':'—'}</strong><small>M4 어깨　{read?.angle==null?'미확인':read.angle.toFixed(2)+'°'}</small></section>
      <section><h3><Timer/>명령 응답 · 24시간</h3><strong>{stats?.accepted ?? '—'} <em>건　전송 {stats?.sent ?? '—'}건</em></strong><small>평균 응답　{stats?.latency == null?'—':stats.latency+' ms'}</small></section>
      <section><h3><TriangleAlert/>미해결 장애</h3><strong className={stats?.active?'fail':''}>{stats?.active ?? '—'} <em>건</em></strong><small>최근 24시간 발생　{stats?.faults ?? '—'}건</small></section>
    </div>
    {!go && data?.observerKey && <ObserverFeeds access={data.observerKey}/>}
    <div className="overviewGrid">
      <div>
        <Devices data={data}/>
        <Trend samples={data?.samples ?? []}/>
      </div>
      <div>
        <section>
          <div className="panelTitle"><h3><TriangleAlert/>대응 필요</h3>{go && <button disabled={!data} onClick={()=>go('incidents')}>장애 관리 <ArrowRight/></button>}</div>
          <List rows={stats?.issues} empty="미해결 장애가 없습니다." inspect={inspect}/>
        </section>
        <section>
          <div className="panelTitle"><h3><Activity/>최근 활동</h3>{go && <button disabled={!data} onClick={()=>go('events')}>전체 이력 <ArrowRight/></button>}</div>
          <List rows={stats?.recent} empty="저장된 이벤트가 없습니다." inspect={inspect}/>
        </section>
      </div>
    </div>
  </>
}

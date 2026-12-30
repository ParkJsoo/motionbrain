import { useEffect, useRef, useState } from 'react'
import { Bot, CheckCircle2, ChevronRight, DoorOpen, History, Map, Pause, Play, Radio, RotateCcw, Route } from 'lucide-react'
import { advance, doors, fleetFrame, missionAt, position, robots } from './fleetProtocol'
import type { Door, FleetEvent, Recording, Robot, Snapshot } from './fleetProtocol'
import { Dispatch } from './Dispatch'
import type { DispatchView } from './dispatchProtocol'
import './fleet.css'

const colors = { tinyRobot1: '#50dcfc', tinyRobot2: '#ffc36a' }
const missions = ['delivery', 'patrol'] as const
const titles = { delivery: '배송', patrol: '순찰' }
const labels = {
  requested: '배차 요청', accepted: '접수', dispatched: '플릿 확정', queued: '배정 대기',
  underway: '수행 중', standby: '대기', completed: '완료', canceled: '취소', failed: '실패', door: '문 상태', session: '문 세션',
}
const doorLabel = { coe_door: 'COE', main_door: '중앙', hardware_door: '장비실' }
const modes = ['닫힘', '이동 중', '열림']
const clock = (ms: number) => [Math.floor(ms / 60000), Math.floor(ms / 1000) % 60]
  .map(n => String(n).padStart(2, '0')).join(':') + '.' + String(Math.floor(ms % 1000 / 10)).padStart(2, '0')

function useReplay() {
  const [snapshot, set] = useState<Snapshot>()
  const [online, connect] = useState(false)
  useEffect(() => {
    let active = true, socket: WebSocket | undefined, retry: number, watchdog: number
    let last: Snapshot | undefined
    function open() {
      const ws = socket = new WebSocket('ws://' + location.host + '/fleet')
      const lost = () => {
        if (!active || socket !== ws) return
        socket = undefined
        clearTimeout(watchdog)
        ws.close()
        connect(false)
        retry = window.setTimeout(open, 700)
      }
      const arm = () => {
        clearTimeout(watchdog)
        watchdog = window.setTimeout(lost, 2500)
      }
      arm()
      ws.onmessage = event => {
        if (!active || ws !== socket || ws.readyState !== WebSocket.OPEN) return
        arm()
        try {
          const value = JSON.parse(event.data)
          if (value.unavailable) return connect(false)
          last = advance(last, fleetFrame.parse(value))
          set(last)
          connect(true)
        } catch { lost() }
      }
      ws.onclose = lost
    }
    open()
    return () => { active = false; clearTimeout(retry); clearTimeout(watchdog); socket?.close() }
  }, [])
  return { snapshot, online }
}

function doorState(events: FleetEvent[], door: Door) {
  const state = events.filter(e => e.type === 'door' && e.door === door).at(-1)
  const session = events.filter(e => e.type === 'session' && e.door === door).at(-1)
  return { mode: state?.type === 'door' ? state.mode : undefined,
    owners: session?.type === 'session' ? session.owners : [] }
}

function explain(event: FleetEvent) {
  if (event.type === 'door') return doorLabel[event.door] + ' 문 · ' + modes[event.mode]
  if (event.type === 'session') return doorLabel[event.door] + ' 문 · ' +
    (event.owners.length ? event.owners.join(', ') + ' 세션' : '세션 해제')
  return titles[event.mission] + ' · ' + labels[event.type] + ('robot' in event ? ' · ' + event.robot : '')
}

const x = (m: number) => 34 + (m - 4) * 43
const y = (m: number) => (-m - 1) * 43
const points = (path: number[][]) => path.map(([a, b]) => x(a) + ',' + y(b)).join(' ')
const places: Record<string, string> = { pantry: 'Pantry', coe: 'COE', lounge: 'Lounge', hardware_2: '장비실',
  supplies: 'Supplies' }

function Office({ data, at, selected, select, events, through }: {
  data: Recording, at: number, selected: Robot, select: (r: Robot) => void, events: FleetEvent[], through: number
}) {
  const { vertices, lanes, doors: gates } = data.graph
  const edges = lanes.map(([a, b]) => 'M' + points([vertices[a].point, vertices[b].point])).join(' ')
  const order = robots.filter(r => r !== selected).concat(selected)
  return <svg className="officeMap" viewBox="0 0 840 490" aria-label="Office 1층 주행 그래프와 이동로봇 관측 위치">
    <defs>
      <pattern id="fleetGrid" width="43" height="43" patternUnits="userSpaceOnUse">
        <path d="M0 43V0H43" fill="none" stroke="#223343" strokeWidth="1"/>
        <circle r="2.2" fill="#35495b"/>
      </pattern>
    </defs>
    <rect width="840" height="490" fill="url(#fleetGrid)"/>
    <g fill="none" strokeLinecap="round" strokeLinejoin="round">
      <path d={edges} stroke="#304458" strokeWidth="27"/>
      <path d={edges} stroke="#1c3041" strokeWidth="24"/>
      <path d={edges} stroke="#53677a" strokeDasharray="4 7"/>
    </g>
    {vertices.map(({ point: [a, b], name }, i) => <g key={i} transform={`translate(${x(a)} ${y(b)})`}>
      <circle r={places[name] ? 6 : 3.4} fill={places[name] ? '#9eb6ce' : '#516980'} stroke="#142232" strokeWidth="2"/>

    </g>)}
    {order.map(r => {
      const { trails, plan } = position(data, r, at, through)
      return <g key={r} fill="none" stroke={colors[r]} strokeWidth="4.5" strokeLinecap="round" strokeLinejoin="round"
        opacity={r === selected ? 1 : .53}>
        {trails.map((path, i) => <polyline key={i} points={points(path)}/>)}
        {plan?.paths.map((path, i) => {
          const start = path.findIndex(p => p[0] >= at)
          if (start < 0) return null
          const remaining = path.slice(Math.max(0, start - 1)).map(([, a, b]) => [a, b])
          return <polyline key={'p' + i} points={points(remaining)} strokeDasharray="8 9" strokeWidth="3"/>
        })}
      </g>
    })}
    {vertices.map(({ point: [a, b], name }) => places[name] &&
      <text key={name} x={x(a)} y={y(b) - 29} textAnchor="middle">{places[name]}</text>)}
    {doors.map(d => {
      const { mode } = doorState(events, d)
      const color = mode === 2 ? '#4be0a9' : mode === 1 ? '#ffd583' : mode === 0 ? '#fb918b' : '#728298'
      return <g key={d} stroke={color} strokeWidth="4">
        <title>{doorLabel[d]} 문 · {modes[mode ?? -1] ?? '미관측'}</title>
        <polyline points={points(gates[d])} strokeDasharray={mode === 2 ? '3 8' : undefined}/>
        {gates[d].map(([a, b], i) => <circle key={i} cx={x(a)} cy={y(b)} r="4" fill="#142638"/>)}
      </g>
    })}
    {order.map(r => {
      const { last, stale } = position(data, r, at, through)
      if (!last) return null
      const [a, b, yaw] = last.pose
      const color = stale ? '#8494aa' : colors[r]
      return <g key={r} transform={`translate(${x(a)} ${y(b)})`} onClick={() => select(r)} style={{ cursor: 'pointer' }}>
        <title>{r}</title>
        <circle r="28" fill={color} fillOpacity=".15" stroke={color} strokeOpacity={selected === r ? .65 : 0}/>
        <path d="M29 0 17 -7 17 7Z" fill={color} transform={`rotate(${-yaw * 180 / Math.PI})`}/>
        <circle r="17" fill={color} stroke="#0e1a27" strokeWidth="3"/>
        <text className="robotNumber" textAnchor="middle" y="6">{r.slice(-1)}</text>
      </g>
    })}
    <path stroke="#9fb5c6" strokeWidth="2" d="M24 457v7h86v-7"/>
    <text x="67" y="452" textAnchor="middle" className="scale">2 m</text>
  </svg>
}

function Player({ snapshot, online, live }: { snapshot: Snapshot, online: boolean, live?: DispatchView }) {
  const { recording: data } = snapshot
  const ended = live?.mission && !['queued','dispatching','accepted','executing','cancel_pending'].includes(live.mission.state)
  const expired = live && (!online || !live.fresh || ended)
  const [selected, select] = useState<Robot>('tinyRobot2')
  const [local, seek] = useState<number>()
  const [speed, rate] = useState(1)
  const [running, play] = useState(false)
  const [eventId, focus] = useState<number>()
  const at = local ?? snapshot.at
  const playing = online && at < data.duration && (local === undefined || running)
  const list = useRef<HTMLDivElement>(null)
  const through = data.events.find(e => e.id === eventId)?.seq ?? Infinity
  const events = data.events.filter(e => e.at <= at && (eventId === undefined || e.id <= eventId))
  const latestId = events.at(-1)?.id
  useEffect(() => {
    const box = list.current
    if (!box || (!playing && !live) || box.matches(':hover,:focus-within')) return
    const item = box.querySelector<HTMLElement>('[aria-current="step"]')
    box.scrollTop = item ? item.offsetTop - box.clientHeight / 2 + item.offsetHeight / 2 : 0
  }, [latestId, playing, !!live])
  const missionsNow = missions.map(name => missionAt(events, name, at))
  useEffect(() => {
    if (!running || !online) return
    let previous = performance.now()
    const timer = setInterval(() => {
      const now = performance.now(), delta = Math.round((now - previous) * speed)
      previous = now
      seek(value => Math.min(data.duration, (value ?? 0) + delta))
    }, 200)
    return () => clearInterval(timer)
  }, [speed, running, data.duration, online])
  function go(ms: number, autoplay = false, id?: number) { seek(ms); play(autoplay); focus(id) }
  return <div className="fleet">
    <div className="intro">
      <div><div className="eyebrow">Gazebo Office <ChevronRight size={13}/> L1 <ChevronRight size={13}/>
        <span title={snapshot.run_id}>실행 {snapshot.run_id.slice(0, 8)}</span></div>
        <h2>이동로봇 관제</h2></div>
      <div className="fleetMeta"><span className={online ? 'connected' : 'lost'} role="status">
        <Radio size={15}/>{!online ? '연결 끊김 · 재접속 중' : !live ? '기록 연결됨' : ended ? '마지막 기록' : expired ? '관측 중단' : '모의 실시간'}</span>
        <time>{clock(at)}</time></div>
    </div>
    <div className="fleetGrid">
      <section className="floor">
        <div className="panelTitle"><h3><Map size={18}/>주행 지도</h3>
          <div className="fleetKey"><i/>관측<i className="planned"/>계획</div></div>
        <Office data={data} at={at} selected={selected} select={select} events={events} through={through}/>
        {!live && <div className="fleetTransport">
          <button className="icon" title="처음으로" aria-label="처음으로" onClick={() => go(0)}><RotateCcw size={16}/></button>
          <button className="fleetPlay" aria-label={playing ? '일시 정지' : '재생'} disabled={!online}
            onClick={() => go(at >= data.duration ? 0 : at, !playing)}>{playing ? <Pause size={15}/> : <Play size={15}/>}</button>
          <input aria-label="모의 시간" type="range" min={0} max={data.duration} step={1} value={at}
            aria-valuetext={clock(at)} onChange={e => go(+e.target.value)}/>
          <span className="timer">{clock(data.duration)}</span>
          <select aria-label="재생 속도" value={speed} onChange={e => { rate(+e.target.value); go(at, playing) }}>
            {[.5, 1, 2, 4, 8, 16].map(s => <option key={s} value={s}>{s}×</option>)}</select>
          <button className="syncClock" aria-pressed={local === undefined} disabled={!online}
            onClick={() => { seek(undefined); play(false); rate(1); focus(undefined) }}>공유 시계</button>
        </div>}
      </section>
      <div className="fleetSide">
        <section><div className="panelTitle"><h3><Bot size={19}/>이동로봇</h3><small>tinyRobot · 2대</small></div>
          {robots.map(r => {
            const { stale, last, age, plan } = position(data, r, at, through)
            const index = missionsNow.findIndex(m => m.robot === r && !['completed', 'canceled', 'failed'].includes(m.status ?? ''))
            return <button className="fleetRobot" key={r} aria-pressed={selected === r} onClick={() => select(r)}>
              <span className="fleetLine"><b style={{ color: colors[r] }}>{r.slice(-1)}</b>{r}
                <span className={stale || expired ? 'lost' : 'fresh'}>{expired ? '마지막 관측' : !last ? '미관측' : stale ? '관측 만료' : index < 0 ? '임무 없음' :
                  titles[missions[index]] + ' · ' + labels[missionsNow[index].status!]}</span></span>
              <small>{last ? last.pose.slice(0, 2).map(v => v.toFixed(2)).join(', ') + ' m' : '위치 대기'}
                {age !== undefined && ' · ' + (age / 1000).toFixed(2) + '초 전'}</small>
              {selected === r && <small>{plan ? '계획 ' + plan.plan_id + ' · 일정 버전 ' + plan.itinerary_version : '수신한 계획 없음'}</small>}
            </button>
          })}
          <div className="fleetDetail">관측 만료 기준 2초 · 폐기 {data.dropped}건</div>
        </section>
        <section><div className="panelTitle"><h3><DoorOpen size={18}/>자동문</h3><small>3곳</small></div>
          {doors.map(d => {
            const { mode, owners } = doorState(events, d)
            return <div className="fleetDoor" key={d} title={d}><div>{doorLabel[d]}<small>{d}</small></div><small>{owners.join(' · ')}</small>
              <span className={'doorMode m' + mode}>{modes[mode ?? -1] ?? '미관측'}</span></div>
          })}
          <div className="fleetDetail">문 세션의 요청 기체를 함께 표시합니다.</div>
        </section>
      </div>
    </div>
    <div className="fleetBottom">
      <section><div className="panelTitle"><h3><Route size={18}/>임무 배정</h3>
        {live ? <small>RMF 관측 상태</small> : <small>{missionsNow.filter(m => m.status === 'completed').length} / 2 완료</small>}</div>
        {missions.map((name, i) => {
          if (live && live.mission?.scenario_id !== 'office_' + name) return null
          const m = missionsNow[i]
          const missing = ended && !['completed', 'canceled', 'failed'].includes(m.status ?? '')
          return <div className="fleetMission" key={name}>
            <div><b>{titles[name]}</b> {i ? 'COE ↔ Lounge · 3회' : 'Pantry → Hardware 2'}
              <small>{m.booking ?? (ended ? '예약 미확인' : m.status ? '접수 대기' : '요청 전')} {m.robot && ' · ' + m.robot}</small></div>
            <span className={m.status === 'completed' ? 'fresh' : ''}>{m.status === 'completed' && <CheckCircle2 size={14}/>}
              {missing ? '종료 미관측' : m.status ? labels[m.status] : '예정'}</span></div>
        })}
      </section>
      <section><div className="panelTitle"><h3><History size={18}/>사건 타임라인</h3><small>{live ? '수신 순서' : '선택한 시점으로 이동'}</small></div>
        <div ref={list} className="fleetEvents">{data.events.map(e =>
          <button disabled={!!live} key={e.id} aria-pressed={eventId === e.id}
            aria-current={latestId === e.id ? 'step' : undefined} className={e.id > (latestId ?? 0) ? 'upcoming' : ''}
            onClick={() => { go(e.at, false, e.id); if ('robot' in e) select(e.robot) }}>
            <time>{clock(e.at)}</time>{explain(e)}<ChevronRight size={14}/></button>)}</div>
      </section>
    </div>
  </div>
}

export function Fleet({ dispatch }: { dispatch?: boolean }) {
  return dispatch ? <Dispatch render={(snapshot, online, live) =>
    <Player key={snapshot.instance} snapshot={snapshot} online={online} live={live}/>}/> : <Replay/>
}

function Replay() {
  const { snapshot, online } = useReplay()
  return snapshot ? <Player key={snapshot.instance} snapshot={snapshot} online={online}/> :
    <section className="copy" role="status">Office 기록 연결 대기 중 · 서버와 실행 기록을 확인하세요.</section>
}

import { useCallback, useEffect, useLayoutEffect, useRef, useState } from 'react'
import type { PointerEvent, RefObject } from 'react'
import {
  Activity, ArrowDown, ArrowLeft, ArrowRight, ArrowUp, ChevronsLeftRight, ChevronsRightLeft,
  History, Lightbulb, OctagonX, Power, ShieldAlert, Unplug, Video,
} from 'lucide-react'
import { ManualFeed, ObserverFeeds } from './ManualFeed'
import { LivePanel } from './Overview'
import type { Monitor } from '../contracts/operations'
import { joints, manualView, type Camera, type Displayed, type ManualEntry, type ManualView } from '../contracts/manual'
import './manual.css'

const phases = {
  lighting: '라이트 확인 중', recovery: '이전 ARM 감지 · STOP 필요', checking: '제어기 확인 중',
  idle: '조작 대기', arming: 'ARM 확인 중', armed: '방향 입력 대기', pressing: '누름 확인 중',
  running: '수동 명령 승인', releasing: '출력 확인 중', ending: '종료 확인 중', failed: '요청 결과 미확인',
}
type Hold = { id: string, axis: number, side: number, source: number | string, percent: number }

function time(at: number) {
  return new Date(at).toTimeString().slice(0, 8) + '.' + String(at % 1000).padStart(3, '0')
}

function HistoryPanel({ entries }: { entries: ManualEntry[] }) {
  const [faults, setFaults] = useState(false)
  const visible = faults ? entries.filter(row => row.kind === 'fault') : entries
  return <section className="manualHistory">
    <div className="feedTitle">
      <h3><History size={17}/>명령 이력</h3>
      <small>중계 서버 시각 · 최근 100건</small>
      <button aria-pressed={faults} onClick={() => setFaults(!faults)}>장애만 보기</button>
    </div>
    <div className="manualLog" tabIndex={0}>
      {!visible.length && <p>{faults ? '기록된 장애가 없습니다.' : '세션에서 확인한 명령이 없습니다.'}</p>}
      {visible.map(row => <div key={row.id} data-kind={row.kind}>
        <time>{time(row.at)}</time><b>{row.action}</b><span>{row.detail}</span>
      </div>)}
    </div>
  </section>
}

type Props = { active: boolean, overview: boolean, credential: RefObject<string>, onLock: (value: boolean) => void, monitor: Monitor }

export function Manual({ active, overview, credential, onLock, monitor }: Props) {
  const socket = useRef<WebSocket | null>(null)
  const held = useRef<Hold | null>(null)
  const stickPointer = useRef<number | null>(null)
  const ticket = useRef('')
  const frames = useRef<Displayed>({ external: null, gripper: null })
  const [framesReady, setReady] = useState(false)
  const [entries, setEntries] = useState<ManualEntry[]>([])
  const acknowledge = useCallback((camera: Camera, frameKey: string | null) => {
    frames.current[camera] = frameKey
    setReady(!!frames.current.external && !!frames.current.gripper)
  }, [])
  const [view, setView] = useState<ManualView | null>(null)
  const [message, setMessage] = useState('')
  const [connecting, setConnecting] = useState(false)
  const [switching, setSwitching] = useState(false)
  const [arming, setArming] = useState(false)
  const control = useRef(active)
  const idle = useRef(false)
  const focused = useRef(document.hasFocus())
  const [inFocus, setInFocus] = useState(focused.current)
  useLayoutEffect(()=>{
    idle.current = !arming && view?.phase==='idle' && view.reading?.state==='IDLE' && view.reading.off
  }, [view, arming])
  useLayoutEffect(() => {
    control.current = active
    frames.current = { external: null, gripper: null }
    setReady(false)
  }, [active])
  const [speed, setSpeed] = useState(50)
  const [stick, setStick] = useState(false)
  const [press, setPress] = useState<Hold | null>(null)

  function send(data: object) {
    if (socket.current?.readyState === WebSocket.OPEN) socket.current.send(JSON.stringify(data))
  }

  function clearHold() {
    held.current = null
    stickPointer.current = null
    setPress(null)
  }

  function interrupt(type: 'release' | 'disarm' | 'stop') {
    clearHold()
    send({ type })
  }

  function leave(reason: string) {
    const ws = socket.current
    socket.current = null
    if (ws && ws.readyState < WebSocket.CLOSING) ws.close()
    clearHold()
    frames.current = { external: null, gripper: null }
    setReady(false)
    setArming(false)
    setSwitching(false)
    setView(null)
    setMessage(reason)
    setConnecting(false)
  }

  useEffect(() => {
    const close = () => {
      if (socket.current) leave('연결 종료 · 제어기 상태와 5축 출력 OFF를 다시 확인하세요.')
    }
    const hidden = () => { if (document.hidden) close() }
    const escape = (event: KeyboardEvent) => {
      if (control.current && socket.current && event.key === 'Escape' && !event.repeat) interrupt('stop')
    }
    function focus(value: boolean) {
      focused.current = value
      setInFocus(value)
      frames.current = { external: null, gripper: null }
      setReady(false)
    }
    const blur = () => {
      focus(false)
      if (!idle.current || held.current) close()
    }
    const resume = () => focus(true)
    window.addEventListener('blur', blur)
    window.addEventListener('focus', resume)
    const navigate = () => {
      close()
      history.replaceState(null, '', location.pathname)
    }
    window.addEventListener('hashchange', navigate)
    window.addEventListener('pagehide', close)
    window.addEventListener('keydown', escape)
    document.addEventListener('visibilitychange', hidden)
    return () => {
      window.removeEventListener('blur', blur)
      window.removeEventListener('focus', resume)
      window.removeEventListener('hashchange', navigate)
      window.removeEventListener('pagehide', close)
      window.removeEventListener('keydown', escape)
      document.removeEventListener('visibilitychange', hidden)
      close()
    }
  }, [])

  function login() {
    if (!active || !focused.current || !credential.current || socket.current || document.hidden) return
    const ws = new WebSocket('ws://' + location.host + '/manual')
    socket.current = ws
    setConnecting(true)
    setMessage('권한과 제어기 상태 확인 중')
    let previewRequested = false
    let received = performance.now()
    const watchdog = window.setInterval(() => {
      if (socket.current !== ws) return window.clearInterval(watchdog)
      if (performance.now() - received > (ticket.current ? 400 : 4500)) {
        leave('상태 수신 중단 · 출력 미확인')
      }
    }, 100)
    ticket.current = ''
    ws.onopen = () => {
      if (socket.current === ws) send({ type: 'login', token: credential.current })
    }
    ws.onmessage = event => {
      if (socket.current !== ws) return
      try {
        const data = manualView.parse(JSON.parse(event.data))
        if ((!focused.current && (data.phase!=='idle' || !data.reading?.off || data.reading.state!=='IDLE')) ||
            document.hidden || location.hash || (ticket.current && performance.now() - received >= 400)) {
          return leave('상태 갱신 지연 · 출력 미확인')
        }
        received = performance.now()
        if (!ticket.current) setEntries(data.entries)
        else if (data.entries.length) setEntries(previous => [...data.entries, ...previous].slice(0, 100))
        ticket.current = data.ticket
        if (data.phase === 'failed') {
          return leave(data.reading?.off ? '요청 실패 · IDLE 및 5축 OFF 확인' : '요청 실패 · 종료 상태와 출력 미확인')
        }
        if (['ending','releasing','checking','lighting'].includes(data.phase)) clearHold()
        if (data.inputRejected || !['idle','armed'].includes(data.phase)) setSwitching(false)
        if (data.phase !== 'idle' || data.inputRejected) setArming(false)
        setView(data)
        setConnecting(false)
        send({ type: 'pulse', ticket: data.ticket, held: held.current?.id ?? null,
          percent: held.current?.percent ?? 1, displayed: control.current && focused.current ? frames.current : { external: null, gripper: null } })
        if (!previewRequested && data.phase === 'idle' && data.cameras === 'off') {
          previewRequested = true
          send({ type: 'preview' })
        }
      } catch {
        leave('응답 형식 오류 · 출력 미확인')
      }
    }
    ws.onclose = event => {
      window.clearInterval(watchdog)
      if (socket.current === ws) leave(ticket.current ? '연결 끊김 · 출력 미확인' :
        event.reason || '연결 보류 · 운영 권한, 다른 콘솔의 점유와 제어기 상태를 확인하세요.')
    }
  }

  function start(axis: number, side: number, source: number | string, percent: number) {
    if (switching || !focused.current || !ready || view?.phase !== 'armed' || held.current) return
    const id = crypto.randomUUID()
    held.current = { axis, side, source, id, percent }
    setPress(held.current)
    send({ type: 'press', ticket: ticket.current, id, axis, side })
  }

  function up(source: number | string) {
    if (stickPointer.current === source) stickPointer.current = null
    if (held.current?.source === source) interrupt('release')
  }

  function slide(event: PointerEvent<HTMLButtonElement>, axis: number) {
    if (stickPointer.current !== event.pointerId || !event.currentTarget.hasPointerCapture(event.pointerId)) return
    const rect = event.currentTarget.getBoundingClientRect()
    const offset = Math.round(200 * (event.clientX - rect.left) / rect.width - 100)
    const side = offset < 0 ? 0 : 1
    const percent = Math.min(100, Math.abs(offset))
    const current = held.current
    if (!current) {
      if (percent > 5) start(axis, side, event.pointerId, percent)
    } else if (current.source === event.pointerId) {
      if (percent <= 5 || side !== current.side) {
        event.currentTarget.releasePointerCapture(event.pointerId)
        up(event.pointerId)
      } else {
        current.percent = percent
        setPress({ ...current })
      }
    }
  }

  const ready = active && inFocus && framesReady && view?.displayConfirmed
  const armed = !switching && view?.phase === 'armed' && ready
  const busy = switching || arming || (!!view && view.phase !== 'idle' && view.phase !== 'checking')
  const reading = view?.reading
  const canLight = !switching && inFocus && monitor.storage && !arming && !press && reading?.off &&
    reading.light != null && (view?.phase === 'idle' || armed)
  const latestFault = entries.find(row => row.kind === 'fault')
  const mediaKey = view?.cameras === 'started' ? view.mediaKey : undefined
  useLayoutEffect(() => {
    onLock(busy || connecting)
    return () => onLock(false)
  }, [busy, connecting, onLock])
  const warning = view?.cameraFault || (view?.phase==='checking' ?
    '제어기 상태 미확인 · 새 관측 전까지 조작 잠금' : view?.holdReason) || (!inFocus && active ? '조회 중 · 조작 창으로 돌아오면 새 영상을 확인합니다.' :
    mediaKey && active && !ready ? '두 영상 확인 전까지 조작 잠금' : '')
  const receiving = active ? ready : framesReady
  const showFeeds = active || (overview && !!view)
  if (!view && !connecting && monitor.health.operator && (overview || active)) {
    return <div className="watching">
      {message && <div className="banner" role="alert">{message}</div>}
      <div className="intro"><h2>실시간 모니터링</h2><span>조회 전용 · 조작자 {monitor.health.operator}</span></div>
      {monitor.observerKey && <ObserverFeeds access={monitor.observerKey}/>}
      {active && <LivePanel packet={monitor}/>}
    </div>
  }
  if (!active && !view) return message && !connecting ? <div className="banner" role="status">{message}</div> : null
  return <div className={active ? 'manualBoard' : 'connectedDevices'}>
    {active && <div className="manualBar">
      <h2 role="status"><Activity size={18}/>{view ? phases[view.phase] : '연결 대기'}</h2>
      <div className="manualSummary">
        <span>제어기 <b>{reading?.state ?? '미확인'}</b></span>
        <span>출력 <b className={reading?.off ? 'off' : ''}>{!reading ? '미확인' : reading.off ? '5축 OFF' : '출력 감지'}</b></span>
        <span>M4 어깨 <b>{reading?.angle == null ? '미확인' : reading.angle.toFixed(2) + '°'}</b></span>
      </div>
      <div className="manualActions">
        <button className="outline" disabled={!monitor.storage || !ready || busy || view?.phase!=='idle'} onClick={() => {
          if (!focused.current || !document.hasFocus()) return
          idle.current = false
          setArming(true)
          send({ type: 'arm', ticket: ticket.current })
        }}><Power size={16}/>ARM</button>
        <button className="outline" disabled={!busy || view?.phase === 'recovery' || view?.phase === 'ending'} onClick={() => interrupt('disarm')}>DISARM</button>
        <button className="manualStop" disabled={!view} onClick={() => interrupt('stop')}><OctagonX size={21}/>STOP</button>
      </div>
    </div>}
    <div className="manualSession">
      {view ? <>
        <span className="feedState"><Video size={16}/>{view.cameraFault ? '영상 중단' :
          receiving ? '영상 수신 중' : '영상 확인 중'}</span>
        <span className={warning ? 'fail' : ''} role="status">{warning || (active
          ? ready ? '카메라별 독립 수신 · 집게 영상은 요청 시각 기준' : '두 영상을 확인하고 있습니다.'
          : '제어기 연결됨 · 이 창에서 조작권 보유')}</span>
        <button className="outline" onClick={() => leave(busy || !reading?.off ? '연결 종료 · 제어기 상태와 출력 OFF를 다시 확인하세요.' : '')}><Unplug size={15}/>연결 종료</button>
      </> : <>
        <button className="outline" disabled={connecting} onClick={login}>제어기·카메라 연결</button>
        <span role="status">{message || '현장에서 팔의 이동 여유를 확인한 뒤 연결하세요.'}</span>
      </>}
    </div>
    <div className="manualWorkspace" hidden={!showFeeds}>
      <div className="manualFeeds">
        {(['external', 'gripper'] as const).map(camera => <ManualFeed key={camera + mediaKey}
          view={camera} mediaKey={mediaKey} acknowledge={acknowledge}/>)}
      </div>
      {active && <section className="manualControls">
        <div className="manualLight">
          <Lightbulb size={17} aria-hidden="true" data-on={reading?.light === true}/>
          <strong>라이트</strong>
          <small role="status">{view?.phase === 'lighting' ? '확인 중' :
            reading?.light == null ? '미확인' : reading.light ? '켜짐' : '꺼짐'}</small>
          {[true,false].map(on => <button key={String(on)} className="outline"
            aria-label={on ? '라이트 켜기' : '라이트 끄기'}
            disabled={!canLight || reading?.light===on}
            onClick={() => {
              if (!focused.current || !document.hasFocus() || held.current) return
              setSwitching(true)
              send({type:'light',ticket:ticket.current,on})
            }}>{on ? '켜기' : '끄기'}</button>)}
        </div>
        <div className="manualOptions">
          <select aria-label="입력 방식" value={stick ? 'stick' : 'buttons'} disabled={!view || !!press || (busy && !armed)}
            onChange={event => setStick(event.target.value === 'stick')}>
            <option value="buttons">방향 버튼</option><option value="stick">조이스틱</option>
          </select>
          {stick ? <small>중앙에서 원하는 방향으로 미세요. 중립이나 반대 방향에서 멈춥니다.</small> :
            <label>출력 설정<input type="range" min="1" max="100" value={speed} disabled={!view || !!press}
              onChange={event => setSpeed(Number(event.target.value))}/><b>{speed}%</b></label>}
        </div>
        {joints.map(({ joint, name, labels }, index) => {
          const axis = index + 1
          const selected = press?.axis === axis
          const disabled = !selected && (!armed || !!press)
          const icons = axis === 1 ? [ChevronsLeftRight, ChevronsRightLeft] : axis === 5 ? [ArrowLeft, ArrowRight] : [ArrowUp, ArrowDown]
          const pointerEvents = {
            onPointerMove: (e: PointerEvent<HTMLButtonElement>) => {
              if (!(e.buttons & 1)) {
                if (e.currentTarget.hasPointerCapture(e.pointerId)) e.currentTarget.releasePointerCapture(e.pointerId)
                up(e.pointerId)
              } else if (stick) slide(e, axis)
            },
            onContextMenu: (e: React.MouseEvent) => e.preventDefault(),
            onPointerUp: (e: PointerEvent) => up(e.pointerId),
            onPointerCancel: (e: PointerEvent) => up(e.pointerId),
            onLostPointerCapture: (e: PointerEvent) => up(e.pointerId),
          }
          return <div key={joint} className="manualJoint">
            <div><small>M{axis}</small><b>{name}</b></div>
            {stick ? <button className="manualStick" disabled={disabled} aria-label={name + ' 조이스틱'}
              {...pointerEvents} onPointerDown={event => {
                if (!armed || held.current || stickPointer.current !== null || event.button !== 0) return
                stickPointer.current = event.pointerId
                event.currentTarget.setPointerCapture(event.pointerId)
                slide(event, axis)
              }}>
              <span>{labels[0]}</span><span>{labels[1]}</span>
              <b style={{ left: 50 + (selected ? (press.side ? 1 : -1) * press.percent * .4 : 0) + '%' }}>{selected ? press.percent : 0}%</b>
            </button> : labels.map((label, side) => {
              const Icon = icons[side]
              return <button className="manualDirection" key={side} disabled={disabled || (selected && press.side !== side)}
                aria-label={name + ' ' + label} aria-pressed={selected && press.side === side}
                {...pointerEvents} onPointerDown={event => {
                  if (!armed || held.current || event.button !== 0) return
                  event.currentTarget.setPointerCapture(event.pointerId)
                  start(axis, side, event.pointerId, speed)
                }} onKeyDown={event => {
                  if (event.key === ' ' || event.key === 'Enter') {
                    event.preventDefault()
                    if (!event.repeat) start(axis, side, event.key, speed)
                  }
                }} onKeyUp={event => up(event.key)} onBlur={() => {
                  if (typeof held.current?.source === 'string') up(held.current.source)
                }}><Icon size={18}/>{label}</button>
            })}
            <div><small>PWM</small><b>{reading?.pwm[index] ?? '—'}</b></div>
          </div>
        })}
        <p>한 축씩 누르는 동안만 구동 · 전체 정지 Esc<br/>5축 OFF 후 기계 정지와 장면 안정은 현장에서 확인하세요.</p>
      </section>}
      {active && <div className="manualRecords">
        <LivePanel packet={monitor}/>
        <div className="manualIncident" data-fault={!!latestFault}>
          <ShieldAlert size={17}/><b>최근 장애</b>
          {latestFault ? <><time>{time(latestFault.at)}</time><span>{latestFault.action} · {latestFault.detail}</span></> :
            <span>{view ? '기록된 장애 없음' : '연결 후 이력 확인'}</span>}
        </div>
        <HistoryPanel entries={entries}/>
      </div>}
    </div>
  </div>
}

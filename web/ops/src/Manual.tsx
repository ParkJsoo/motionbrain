import { useEffect, useRef, useState } from 'react'
import type { FormEvent, PointerEvent } from 'react'
import { ArrowDown, ArrowLeft, ArrowRight, ArrowUp, ChevronsLeftRight, ChevronsRightLeft, OctagonX, Power, Unplug } from 'lucide-react'
import { joints, manualView, type ManualView } from './manualProtocol'
import './manual.css'

const phases = {
  recovery: '이전 ARM 감지 · STOP 필요',
  idle: '조작 대기', arming: 'ARM 확인 중', armed: '방향 입력 대기', pressing: '누름 확인 중',
  running: '수동 명령 승인', releasing: '출력 확인 중', ending: '종료 확인 중', failed: '요청 결과 미확인',
}
type Hold = { id: string, axis: number, side: number, source: number | string, percent: number }

export function Manual() {
  const socket = useRef<WebSocket | null>(null)
  const held = useRef<Hold | null>(null)
  const stickPointer = useRef<number | null>(null)
  const ticket = useRef('')
  const [view, setView] = useState<ManualView | null>(null)
  const [message, setMessage] = useState('현장에서 팔의 이동 여유를 확인한 뒤 연결하세요.')
  const [connecting, setConnecting] = useState(false)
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
      if (event.key === 'Escape' && !event.repeat) interrupt('stop')
    }
    window.addEventListener('blur', close)
    window.addEventListener('pagehide', close)
    window.addEventListener('keydown', escape)
    document.addEventListener('visibilitychange', hidden)
    return () => {
      window.removeEventListener('blur', close)
      window.removeEventListener('pagehide', close)
      window.removeEventListener('keydown', escape)
      document.removeEventListener('visibilitychange', hidden)
      close()
    }
  }, [])

  function login(event: FormEvent<HTMLFormElement>) {
    event.preventDefault()
    if (socket.current || document.hidden) return
    const field = event.currentTarget.elements.namedItem('credential') as HTMLInputElement
    let token = field.value
    field.value = ''
    const ws = new WebSocket('ws://' + location.host + '/manual')
    socket.current = ws
    setConnecting(true)
    setMessage('권한과 제어기 상태 확인 중')
    let received = performance.now()
    const watchdog = window.setInterval(() => {
      if (socket.current !== ws) return window.clearInterval(watchdog)
      if (performance.now() - received > (ticket.current ? 400 : 4500)) {
        leave('상태 수신 중단 · 출력 미확인')
      }
    }, 100)
    ticket.current = ''
    ws.onopen = () => {
      if (socket.current === ws) send({ type: 'login', token })
      token = ''
    }
    ws.onmessage = event => {
      if (socket.current !== ws) return
      try {
        const data = manualView.parse(JSON.parse(event.data))
        if (document.hidden || location.hash !== '#manual' || (ticket.current && performance.now() - received >= 400)) {
          return leave('상태 갱신 지연 · 출력 미확인')
        }
        received = performance.now()
        ticket.current = data.ticket
        if (data.phase === 'failed') {
          return leave(data.reading?.off ? '요청 실패 · IDLE 및 5축 OFF 확인' : '요청 실패 · 종료 상태와 출력 미확인')
        }
        if (data.phase === 'ending' || data.phase === 'releasing') clearHold()
        setView(data)
        setConnecting(false)
        send({ type: 'pulse', ticket: data.ticket, held: held.current?.id ?? null, percent: held.current?.percent ?? 1 })
      } catch {
        leave('응답 형식 오류 · 출력 미확인')
      }
    }
    ws.onclose = () => {
      window.clearInterval(watchdog)
      if (socket.current === ws) leave(ticket.current ? '연결 끊김 · 출력 미확인' :
        '연결 보류 · 운영 권한, 다른 콘솔의 점유와 제어기 상태를 확인하세요.')
    }
  }

  function start(axis: number, side: number, source: number | string, percent: number) {
    if (view?.phase !== 'armed' || held.current) return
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

  if (!view) return <section className="manualLogin panel">
    <h2>실물 로봇팔 연결</h2>
    <p role="status">{message}</p>
    <form onSubmit={login}>
      <label>운영 토큰<input name="credential" type="password" autoComplete="off" required pattern="[a-f0-9]{64}" disabled={connecting}/></label>
      <button className="outline" disabled={connecting}>실물 조작 연결</button>
    </form>
  </section>

  const armed = view.phase === 'armed'
  const busy = view.phase !== 'idle'
  const reading = view.reading
  return <div className="manualBoard">
    <div className="manualBar">
      <h2 role="status">{phases[view.phase]}</h2>
      <button className="outline" disabled={busy} onClick={() => send({ type: 'arm', ticket: ticket.current })}><Power size={16}/>ARM</button>
      <button className="outline" disabled={!busy || view.phase === 'recovery' || view.phase === 'ending'} onClick={() => interrupt('disarm')}>DISARM</button>
      <button className="manualStop" onClick={() => interrupt('stop')}><OctagonX size={21}/>STOP</button>
    </div>
    <div className="manualSummary">
      <span>제어기 <b>{reading?.state ?? '확인 중'}</b></span>
      <span>출력 <b>{!reading ? '미확인' : reading.off ? '5축 OFF' : '출력 감지'}</b></span>
      <span>어깨 각도 <b>{reading?.angle == null ? '미확인' : reading.angle.toFixed(2) + '°'}</b></span>
      <button className="outline" onClick={() => leave('연결 종료 · 제어기 상태와 출력 OFF를 다시 확인하세요.')}><Unplug size={15}/>연결 종료</button>
    </div>
    <section className="panel">
      <div className="manualOptions">
        <select aria-label="입력 방식" value={stick ? 'stick' : 'buttons'} disabled={!!press || !(armed || !busy)}
          onChange={event => setStick(event.target.value === 'stick')}>
          <option value="buttons">방향 버튼</option><option value="stick">조이스틱</option>
        </select>
        {stick ? <small>중앙에서 원하는 방향으로 미세요. 중립이나 반대 방향에서 멈춥니다.</small> :
          <label>출력 설정<input type="range" min="1" max="100" value={speed} disabled={!!press}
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
    </section>
    <p>한 번에 한 축만 누르고 있는 동안 움직입니다. 전체 정지는 STOP 또는 Esc를 누르세요.</p>
  </div>
}

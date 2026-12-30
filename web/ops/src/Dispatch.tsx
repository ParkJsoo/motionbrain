import { useEffect, useRef, useState } from 'react'
import { LockKeyhole, Send } from 'lucide-react'
import { advance, type Snapshot } from './fleetProtocol'
import { officeView, reply, type DispatchView } from './dispatchProtocol'

const states = {
  queued: 'Office 준비 중', dispatching: '배차 확인 중', accepted: 'RMF 접수', executing: '임무 수행 중',
  cancel_pending: '취소 확인 중', cancelled: '취소 확정', succeeded: '검증 완료', failed: '실패',
  rejected: '배차 거절', held: '발행 보류', unresolved: '결과 미확인', aborted: '중단 종결',
}
type Role = 'operator' | 'admin' | 'viewer'
type View = DispatchView & { snapshot?: Snapshot }

function useOffice() {
  const [view, show] = useState<View>()
  const [online, connect] = useState(false)
  useEffect(() => {
    let active = true, retry: number, watchdog: number, ws: WebSocket | undefined
    let last: View | undefined
    function open() {
      const current = ws = new WebSocket('ws://' + location.host + '/fleet')
      function lost() {
        if (!active || ws !== current) return
        ws = undefined
        clearTimeout(watchdog)
        current.close()
        connect(false)
        retry = window.setTimeout(open, 800)
      }
      function arm() {
        clearTimeout(watchdog)
        watchdog = window.setTimeout(lost, 3200)
      }
      arm()
      current.onclose = lost
      current.onmessage = e => {
        if (!active || ws !== current) return
        try {
          arm()
          const msg = JSON.parse(e.data)
          if (msg.unavailable) return connect(false)
          const data = officeView.parse(msg)
          if (last?.run_id === data.run_id && (last.mission?.version ?? 0) > (data.mission?.version ?? 0)) return lost()
          const snapshot = data.frame ? advance(last?.snapshot, data.frame) : undefined
          last = { ...data, snapshot }
          show(last)
          connect(true)
        } catch { lost() }
      }
    }
    open()
    return () => { active = false; clearTimeout(watchdog); clearTimeout(retry); ws?.close() }
  }, [])
  return { view, online }
}

function Actions({ view, online }: { view: View, online: boolean }) {
  const [role, authorize] = useState<Role>()
  const [notice, message] = useState('')
  const [busy, wait] = useState(false)
  const socket = useRef<WebSocket | undefined>(undefined)
  const pending = useRef<string | undefined>(undefined)
  const [scenario, choose] = useState('office_delivery')
  const m = view.mission
  useEffect(() => () => { const old = socket.current; socket.current = undefined; old?.close() }, [])
  function login(token: string) {
    const current = socket.current = new WebSocket('ws://' + location.host + '/fleet-control')
    wait(true)
    current.onopen = () => {
      if (socket.current === current) current.send(JSON.stringify({ type: 'login', token }))
      token = ''
    }
    current.onclose = () => {
      if (socket.current !== current) return
      authorize(undefined)
      wait(false)
      message(pending.current ? '응답 미확인 · 원장 상태를 확인하세요.' : '인증 연결 종료')
      pending.current = undefined
    }
    current.onmessage = e => {
      if (socket.current !== current) return
      try {
        const result = reply.parse(JSON.parse(e.data))
        if (result.type === 'identity') { authorize(result.user.role); message('') }
        if (result.type === 'receipt') {
          if (result.key !== pending.current) throw Error()
          message('저장 확인 · 버전 ' + result.receipt.version)
        }
        if (result.type === 'error') message(result.status === 409 ? '상태가 변경됐습니다.' : '응답 미확인 · 원장 상태를 확인하세요.')
        pending.current = undefined
        wait(false)
      } catch { current.close() }
    }
  }
  function send(type: 'register' | 'cancel' | 'resolve') {
    if (!online || busy || pending.current || socket.current?.readyState !== WebSocket.OPEN) return
    wait(true)
    const key = pending.current = crypto.randomUUID()
    const payload = type === 'register' ? { run_id: view.run_id, scenario_id: scenario } :
      { mission: m?.mission_id, version: m?.version, ...(type === 'resolve' && { reason: 'outcome_unknown' }) }
    socket.current.send(JSON.stringify({ type, key, ...payload }))
  }
  const allowed = online && !busy && (role === 'admin' || role === 'operator')
  return <section className="dispatchBox">
    <div className="panelTitle"><h3><Send size={17}/>Office 모의 배차</h3>
      <small>{online ? '원장 연결됨' : '연결 확인 중'} · 실행 {view.run_id.slice(0, 8)}</small></div>
    <div className="dispatchForm">
      {!role ? <form autoComplete="off" onSubmit={e => {
        e.preventDefault()
        const input = e.currentTarget.elements.namedItem('token') as HTMLInputElement
        login(input.value)
        input.value = ''
      }}>
        <input aria-label="배차 계정 토큰" type="password" name="token" placeholder="배차 계정 토큰" autoComplete="off"
          pattern="[a-f0-9]{64}" required disabled={busy || !online}/>
        <button className="outline" disabled={busy || !online}><LockKeyhole size={14}/>인증</button>
      </form> : <button className="outline" onClick={() => socket.current?.close()}>{role} · 로그아웃</button>}
      {!m ? <>
        <select aria-label="모의 임무" onChange={e => choose(e.target.value)} disabled={!allowed} value={scenario}>
          <option value="office_delivery">배송 · Pantry → Hardware 2</option>
          <option value="office_patrol">순찰 · COE ↔ Lounge 3회</option>
        </select>
        <button className="outline issue" disabled={!allowed} onClick={() => send('register')}>배차 등록</button>
      </> : <>
        <b data-state={m.state}>{states[m.state]}</b>
        <span>{m.scenario_id === 'office_delivery' ? '배송' : '순찰'} · {m.robot ?? '담당 미확정'}</span>
        {['queued','executing'].includes(m.state) &&
          <button className="outline" disabled={!allowed} onClick={() => send('cancel')}>취소 요청</button>}
        {role === 'admin' && ['unresolved','held'].includes(m.state) &&
          <button className="outline" disabled={!allowed} onClick={() => send('resolve')}>미확인 상태로 중단 종결</button>}
      </>}
      <small role="status">{role === 'viewer' ? '조회 전용' : notice}</small>
    </div>
    {view.observation_error && <p role="alert">지도 관측을 검증할 수 없습니다. 원장 상태만 표시합니다.</p>}
    <div className="fleetDetail">{m ? <>
      <div>{view.events.map(e => states[e.state]).join(' → ')}</div>
      <small>임무 {m.mission_id} · 요청 {m.request_id ?? '발행권 미소진'} · 예약 {m.booking_id ?? '미확인'}</small>
      {['unresolved','held','aborted','rejected','failed'].includes(m.state) &&
        <span>마지막 근거 {view.events.at(-1)?.reason} · 자동 재전송 없음</span>}
    </> : '실행당 임무 한 건 · 등록 후 격리된 Gazebo가 시작됩니다.'}</div>
  </section>
}

export function Dispatch({ render }: { render: (s: Snapshot, online: boolean, view: DispatchView) => React.ReactNode }) {
  const { view, online } = useOffice()
  if (!view) return <section className="copy" role="status">모의 배차 원장 연결 대기 중</section>
  return <><Actions key={view.run_id} view={view} online={online}/>
    {view.snapshot && render(view.snapshot, online, view)}</>
}

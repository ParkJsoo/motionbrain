import { useEffect, useRef, useState } from 'react'
import { ArrowRight, Bot, ClipboardList, History, KeyRound, Play, ScanLine } from 'lucide-react'
import { message, type Board, type Command, type User } from './productionProtocol'
import { ProductionStats } from './ProductionStats'
import './production.css'

const labels = { queued: '대기', assigned: '배정', running: '수행 중', cancelling: '취소 요청',
  unresolved: '미결', cancelled: '취소', aborted: '중단 종결', completed: '완료' }
const reasons: Record<string, string> = {
  registered: '주문 등록', fixture: '지정 팔 배정', least_assigned: '최소 배정 팔 선택',
  dispatch_consumed: '발행권 소진', prepare_granted: '준비 허가', inspect_granted: '검사 허가',
  return_granted: '복귀 허가', step_verified: '복귀 확인 · 다음 공정 대기', return_verified: '복귀 확인 · 주문 완료',
  cancel_requested: '취소 요청', cancel_after_dispatch: '실행 중 취소 · 결과 미확인',
  operator_closed_unknown: '미결 중단 종결', storage_interrupted: '원장 연결 중단', api_restarted: '서버 재시작',
  invalid_report: '실행 근거 불일치', process_failed: '실행기 오류', execution_interrupted: '실행 중단',
}
const arms = { arm_a: '팔 A', arm_b: '팔 B' }
type Order = Board['orders'][number]
const active = (o: Order) => ['assigned', 'running', 'cancelling', 'unresolved'].includes(o.status)
const role = { admin: '관리자', operator: '운영자', viewer: '조회자' }

function useProduction() {
  const [user, identify] = useState<User>()
  const [data, update] = useState<Board>()
  const [busy, setBusy] = useState(false)
  const [notice, inform] = useState('')
  const socket = useRef<WebSocket | null>(null)
  const pending = useRef<string | null>(null)
  useEffect(() => () => { socket.current?.close(); socket.current = null }, [])

  function reset(reason: string) {
    socket.current?.close()
    socket.current = pending.current = null
    identify(undefined)
    update(undefined)
    setBusy(false)
    inform(reason)
  }
  function login(token: string) {
    if (socket.current) return
    setBusy(true)
    inform('')
    const ws = new WebSocket('ws://' + location.host + '/production')
    socket.current = ws
    let last: Board | undefined
    let awaiting = 0
    let watchdog: number
    const lost = () => {
      if (socket.current === ws) reset('연결이 끊겼습니다. 다시 인증해 원장을 확인하세요. 요청은 재전송되지 않습니다.')
    }
    function refresh() {
      clearTimeout(watchdog)
      watchdog = window.setTimeout(lost, 6000)
    }
    refresh()
    ws.onopen = () => {
      if (socket.current === ws) ws.send(JSON.stringify({ type: 'login', token }))
      token = ''
    }
    ws.onclose = () => { clearTimeout(watchdog); lost() }
    ws.onmessage = event => {
      if (socket.current !== ws) return
      try {
        const msg = message.parse(JSON.parse(event.data))
        if (msg.type === 'error') {
          if (msg.status !== 409) return reset(msg.status === 401 ? '토큰을 확인하세요.' : '응답 미확인 · 재인증 후 원장을 확인하세요.')
          pending.current = null
          setBusy(false)
          inform('요청 거절 · 중복 번호, 주문 한도, 점유 또는 변경된 상태를 확인하세요.')
        } else if (msg.type === 'identity') {
          identify(msg.user)
        } else if (msg.type === 'receipt') {
          if (pending.current !== msg.key) return lost()
          pending.current = null
          awaiting = msg.receipt.cursor
          inform(msg.receipt.code + ' · 요청 반영 #' + awaiting)
        } else {
          const site = msg.type === 'snapshot' ? msg.data : msg
          if (last && (site.run !== last.run || site.epoch !== last.epoch || site.cursor < last.cursor)) return lost()
          if (msg.type === 'snapshot') {
            last = msg.data
            update(last)
          } else if (last?.cursor !== site.cursor) return lost()
          refresh()
        }
        if (last && last.cursor >= awaiting && !pending.current) setBusy(false)
      } catch { lost() }
    }
  }
  function issue(body: Command) {
    const ws = socket.current
    if (busy || pending.current || ws?.readyState !== WebSocket.OPEN) return
    const key = crypto.randomUUID()
    pending.current = key
    setBusy(true)
    inform('원장 응답 대기 중')
    ws.send(JSON.stringify({ type: 'command', body, key }))
  }
  return { user, data, notice, busy, login, issue, logout: () => reset('') }
}

export function Production() {
  const { user, data, notice, busy, login, issue, logout } = useProduction()
  if (!user || !data) return <div className="prod">
    <section className="prodLogin">
      <div className="eyebrow"><KeyRound size={16}/>고정 팔 작업장 · 전용 계정</div>
      <h2>생산 관리에 로그인</h2>
      <p>두 가상 팔의 검사 순서와 공용 설비를 관리합니다. 이 작업장의 actors.json에서 역할에 맞는 토큰을 입력하세요.</p>
      <form onSubmit={event => {
        event.preventDefault()
        const input = event.currentTarget.elements.namedItem('token') as HTMLInputElement
        login(input.value)
        input.value = ''
      }}>
        <input type="password" aria-label="생산 계정 토큰" placeholder="생산 계정 토큰" name="token" autoComplete="off"
          pattern="[a-f0-9]{64}" required disabled={busy}/>
        <button className="prodGo" disabled={busy}>{busy ? '연결 중' : '인증'}<ArrowRight size={16}/></button>
      </form>
      <p role="status">{notice}</p>
    </section>
  </div>

  const { orders, events, steps, offer, run, epoch } = data
  const owner = orders.find(active)
  const canWrite = user.role !== 'viewer' && !busy
  const queue = orders.filter(o => o.status === 'queued')
  const sorted = [...(owner ? [owner] : []), ...queue, ...orders.filter(o => !active(o) && o.status !== 'queued')]
  const newest = events.slice().reverse()
  const reason = (o: Order) => newest.find(e => e.code === o.code)?.reason
  return <div className="prod" data-cursor={data.cursor}>
    <div className="intro">
      <div>
        <div className="eyebrow">고정 팔 작업장 · {run.slice(0, 8)} · 원장 #{data.cursor}</div>
        <h2>검사 공정 <span>대기 {queue.length} · 완료 {orders.filter(o => o.status === 'completed').length}</span></h2>
      </div>
      <button className="outline" onClick={logout}>{role[user.role]} · 로그아웃</button>
    </div>
    <section className="prodLine">
      {(['arm_a', 'arm_b'] as const).map(a => {
        const item = owner?.arm === a ? owner : undefined
        return <div key={a} data-state={item?.status}>
          <h3><Bot size={20}/>{arms[a]}</h3>
          <b>{item ? item.code + ' · ' + labels[item.status] : '미배정'}</b>
          <small>{item ? reasons[reason(item)!] : '누적 배정 ' + steps.filter(s => s.arm === a).length + '회'}</small>
        </div>
      })}
      <div data-state={owner?.status}><h3><ScanLine size={19}/>공용 검사 설비</h3>
        <b>{owner?.arm ? arms[owner.arm] + ' 점유' : '사용 가능'}</b>
        <small>{owner ? '점유 세대 ' + owner.generation : '동시 사용 한도 1대'}</small></div>
    </section>
    <section className="prodNext">
      <div><h3>다음 공정 <em>{offer ? offer.code + ' · ' + offer.step + '공정 → ' + arms[offer.arm] : '대기 없음'}</em></h3>
        <p>긴급 우선 · 같은 우선순위는 등록순{offer && (offer.rule === 'fixture' ? ' · 지정 순서 A → B' : ' · 누적 배정 최소, 동률 시 A')}</p>
      </div>
      <button key={[run, epoch, data.cursor].join()} className="prodGo" disabled={!canWrite || !offer || !!owner}
        onClick={() => offer && issue({ run, epoch, code: offer.code, action: 'start', cursor: data.cursor })}>
        <Play size={15}/>{owner ? '점유 해제 대기' : '공정 시작'}</button>
    </section>
    {owner?.status === 'unresolved' && <p className="prodWarn">결과 미확인 · 자동 재실행과 설비 반납을 보류했습니다. 관리자가 실행 종료를 확인한 뒤 중단으로 종결할 수 있습니다.</p>}
    <ProductionStats data={data} reasons={reasons}/>
    <div className="prodGrid">
      <section>
        <div className="panelTitle"><h3><ClipboardList size={17}/>생산 주문</h3><small>{orders.length} / 50건</small></div>
        <form onSubmit={event => {
          event.preventDefault()
          const form = new FormData(event.currentTarget)
          issue({ run, epoch, action: 'register', code: String(form.get('code')),
            recipe: form.get('recipe') === 'paired' ? 'paired' : 'standard', priority: form.get('priority') === '1' ? 1 : 0 })
        }}>
          <label>주문 번호<input name="code" placeholder="LOT-001" pattern="[A-Z0-9][A-Z0-9\-]{0,23}" maxLength={24}
            required disabled={!canWrite} autoComplete="off" title="영문 대문자, 숫자, 붙임표 최대 24자"/></label>
          <label>공정 방식<select name="recipe" disabled={!canWrite}><option value="standard">단일 검사</option><option value="paired">연속 A → B</option></select></label>
          <label>우선순위<select name="priority" disabled={!canWrite}><option value="0">일반</option><option value="1">긴급</option></select></label>
          <button className="outline" disabled={!canWrite || orders.length >= 50}>주문 등록</button>
        </form>
        <p role="status">{notice || (user.role === 'viewer' ? '조회 전용 계정입니다.' : '공정마다 시작을 승인하세요. 실행 중 취소하면 결과가 미결로 남습니다.')}</p>
        <div className="prodList">
          {!orders.length && <p>등록된 주문이 없습니다.</p>}
          {sorted.map(o => <div className="prodOrder" data-code={o.code} data-state={o.status} key={[o.code, o.version].join()}>
            <div><b>{o.code}</b> {!!o.priority && <em>긴급</em>}
              <small>등록 #{o.position} · {o.recipe === 'paired' ? '연속 ' + o.step + '/2' : '단일 검사'}{o.arm && ' · ' + arms[o.arm]}</small>
              {steps.filter(s => s.code === o.code && s.job_id).map(s =>
                <small key={s.step} title={s.job_id!}>{s.step}공정 · {arms[s.arm!]} · 작업 {s.job_id!.slice(0, 8)}{s.state === 'succeeded' && ' · 복귀 확인'}</small>)}
            </div>
            <span>{labels[o.status]}</span>
            {['queued','assigned','running'].includes(o.status) && <button className="outline" disabled={!canWrite}
              onClick={() => issue({ run, epoch, code: o.code, action: 'cancel', version: o.version })}>취소</button>}
            {o.status === 'unresolved' && user.role === 'admin' && <button className="outline" disabled={busy}
              onClick={() => { if (confirm(o.code + '의 결과를 미확인으로 남기고 점유를 해제할까요?'))
                issue({ run, epoch, code: o.code, action: 'abort', version: o.version }) }}>중단 종결</button>}
          </div>)}
        </div>
      </section>
      <section>
        <div className="panelTitle"><h3><History size={17}/>공정 이력</h3><small>최신순</small></div>
        <div className="prodList">
          {!events.length && <p>첫 주문을 기다리고 있습니다.</p>}
          {newest.map(e => <div className="prodEvent" key={e.cursor} tabIndex={-1} id={'prod-event-' + e.cursor}>
            <small>#{e.cursor} · {new Date(e.recorded_at).toLocaleTimeString('ko-KR', { hour12: false })} · {e.actor}</small>
            <b>{e.code}</b> · {e.step}공정 · {reasons[e.reason] ?? e.reason}
            {e.detail.duration_ms && <small>모의 경과 {e.detail.duration_ms} ms</small>}
          </div>)}
        </div>
      </section>
    </div>
    <p>허가는 원장에 기록한 발행 권한입니다. 완료는 모의 관절 복귀까지 확인한 상태이며 물체 판정은 포함하지 않습니다.</p>
  </div>
}

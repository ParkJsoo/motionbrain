import {
  Activity, Bot, CircleStop, History, Joystick, LockKeyhole, Minus, Plus,
  Power, Radio, RotateCcw, ShieldCheck, Unplug, UserRound,
} from 'lucide-react'
import { axes, modes, type Action, type Mode } from './simProtocol'
import { useSimulation } from './useSimulation'
import './simulation.css'

const clock = new Intl.DateTimeFormat('ko-KR', { hour: '2-digit', minute: '2-digit', second: '2-digit', hourCycle: 'h23' })

function describe(action: Action) {
  if (action.kind === 'claim') return modes[action.mode] + ' 조작권 요청'
  if (action.kind === 'jog') return 'M' + action.axis + (action.direction > 0 ? ' +' : ' −')
  return { arm: 'ARM', disarm: 'DISARM', stop: 'STOP', release: '반납', intervene: '현장 개입', cycle: '자율 주기' }[action.kind]
}

export function Simulation({ audited }: { audited: boolean }) {
  const { view, busy, status, request, reconnect, login, logout, refresh, history } = useSimulation(audited)
  if (audited && (!view || !history)) return <section className="sim">
    <div className="panelTitle"><h3><LockKeyhole size={18}/>모의 조작 로그인</h3></div>
    <div className="copy">
      <p>신뢰하는 이 컴퓨터에서 직접 시작한 npm run sim:ops 서버의 주소를 확인한 뒤 개인별 운영 토큰을 입력하세요.</p>
      <form className="simLogin" autoComplete="off" onSubmit={event => {
        event.preventDefault()
        const field = event.currentTarget.querySelector('input')!
        login(field.value)
        field.value = ''
      }}>
        <input aria-label="운영 토큰" type="password" autoComplete="off" placeholder="운영 토큰" required
          pattern="[0-9a-f]{64}" maxLength={64}/>
        <button className="outline" disabled={status === '연결 중' || location.hostname !== '127.0.0.1'}>로그인</button>
      </form>
      <p role="status">{status}</p>
      <small>연결이 종료되면 다시 로그인해야 합니다. 응답을 받지 못한 요청은 권한 이력을 확인하세요. 자동 재전송은 없습니다.</small>
    </div>
  </section>
  if (!view) return <section className="sim">
    <div className="panelTitle"><h3><Unplug size={18}/>{status}</h3></div>
    <div className="copy">
      <p>조작권과 출력 상태를 확인할 수 없습니다. 다시 연결해도 이전 요청은 자동으로 재전송되지 않습니다.</p>
      <p>로컬 모의 서버가 필요합니다. web/ops에서 <code>npm run build</code> 후 <code>npm run sim</code>을 실행하고 터미널에 표시된 주소를 여세요.</p>
      <button className="outline" disabled={status === '연결 중'} onClick={reconnect}><RotateCcw size={16}/>다시 연결</button>
    </div>
  </section>

  const { owner, client, mode, stopped, armed, motion } = view
  const viewer = history?.user.role === 'viewer'
  const mine = !viewer && owner === client
  const ready = mine && armed && !stopped && !motion && !busy
  const automatic = mode === 'automatic'
  const active = motion?.phase === 'active'
  const hint = viewer ? '조회 전용 계정입니다. 조작하려면 운영자 계정으로 로그인하세요.' :
    stopped ? 'STOP 잠금 상태입니다. DISARM 후 다시 ARM하세요.' :
    !owner ? '운전 모드를 선택해 조작권을 획득하세요.' :
    !mine ? '다른 콘솔이 조작 중입니다. 중단 요청은 가능합니다.' :
    !armed ? 'ARM을 눌러 모의 출력을 허용하세요.' : '모드 변경은 조작권 반납 후 가능합니다.'
  return <div className="sim" onKeyDown={event => {
    if (event.repeat && (event.key === 'Enter' || event.key === ' ')) event.preventDefault()
  }}>
    {history && <div className="simAccount">
      <b>{history.user.actor} · {viewer ? '조회 전용' : history.user.role === 'admin' ? '관리자' : '운영자'}</b>
      <button className="outline" onClick={logout}>로그아웃</button>
    </div>}
    <div className="simBar">
      <div>
        <div className="eyebrow"><Radio size={15}/>연결됨 · 내 콘솔 {client}</div>
        <h2>가상 로봇팔</h2>
      </div>
      <div className="simActions">
        <button className="outline" disabled={viewer || !owner} onClick={() => request({ kind: 'disarm' })}><Power size={17}/>DISARM</button>
        <button className="outline simStop" disabled={viewer || !owner} onClick={() => request({ kind: 'stop' })}><CircleStop size={18}/>STOP</button>
      </div>
    </div>
    <section className="metrics">
      <div><small>조작권</small><strong>{mine ? '내 콘솔' : owner ? '콘솔 ' + owner : '비어 있음'}</strong></div>
      <div><small>운전 모드</small><strong>{mode ? modes[mode] : '미선택'}</strong></div>
      <div><small>{stopped ? (armed ? 'ARM 유지' : 'DISARM 상태') : '출력 허용 상태'}</small><strong className={stopped ? 'fail' : armed ? 'off' : ''}>{stopped ? 'STOP 잠금' : armed ? 'ARM' : 'DISARM'}</strong></div>
      <div><small>모의 출력 · 누적 {view.outputs}회</small><strong className={active ? 'energized' : ''}>
        {active ? 'M' + motion.axis + (motion.direction > 0 ? ' + ON' : ' − ON') : '5축 OFF'}
      </strong></div>
    </section>

    <div className="simGrid">
      <section>
        <div className="panelTitle"><h3><UserRound size={18}/>조작권 관리</h3><small>유지 기한 750ms</small></div>
        <div className="copy">
          <div className="simModes">
            {(Object.keys(modes) as Mode[]).map(key => <button key={key} className="outline"
              aria-pressed={mode === key} disabled={viewer || !!owner || busy} onClick={() => request({ kind: 'claim', mode: key })}>
              {modes[key]}
            </button>)}
          </div>
          <p>{hint}</p>
          <div className="simActions">
            <button className="outline simArm" disabled={!mine || armed || stopped || busy}
              onClick={() => request({ kind: 'arm' })}><Power size={16}/>ARM</button>
            <button className="outline" disabled={!mine} onClick={() => request({ kind: 'release' })}>
              조작권 반납
            </button>
          </div>
          <p className="simReply" role="status"><Activity size={16}/>{status}</p>
          <small>화면을 떠나거나 탭을 숨기면 연결이 종료됩니다. 둘 이상의 창에서 조작권 경쟁과 중단을 시험할 수 있습니다.</small>
        </div>
      </section>
      <section>
        <div className="panelTitle"><h3><Joystick size={19}/>축별 모의 출력</h3><small>1회 500ms</small></div>
        <div className="simAxes">
          {axes.map((name, i) => {
            const on = active && motion.axis === i + 1
            return <div className="axis" key={name}>
              <span>M{i + 1}　{name}</span>
              <b className={on ? 'energized' : ''}>{on ? (motion.direction > 0 ? '+ ON' : '− ON') : 'OFF'}</b>
              {([-1, 1] as const).map(direction => <button key={direction} disabled={!ready || automatic}
                aria-label={name + (direction === 1 ? ' 양의 방향' : ' 음의 방향')}
                onClick={() => request({ kind: 'jog', axis: i + 1, direction })}>
                {direction === 1 ? <Plus size={17}/> : <Minus size={17}/>}
              </button>)}
            </div>
          })}
        </div>
      </section>
    </div>

    <section>
      <div className="panelTitle"><h3><Bot size={19}/>자율 주기</h3>
        <small>{automatic && motion ? motion.step + '/3 · ' + motion.name +
          (active ? ' 출력 중' : motion.phase === 'gap' ? ' 종료 · OFF' : ' 응답 대기') : '대기'}</small>
      </div>
      <div className="simCycle">
        <div>접근 → 집기 → 들기<small>고정 순서 · 단계 사이 최소 300ms OFF</small></div>
        <div className="simActions">
          <button className="outline" disabled={!automatic || !ready} onClick={() => request({ kind: 'cycle' })}>1주기 실행</button>
          <button className="outline" disabled={viewer || !automatic || !motion} onClick={() => request({ kind: 'intervene' })}>현장 수동 개입 모의</button>
        </div>
      </div>
    </section>
    <section>
      <div className="panelTitle"><h3><ShieldCheck size={18}/>실물 검증</h3><small>장치 미연결</small></div>
      <div className="simEvidence">
        {['실물 5축 출력 OFF', '기계 정지', '장면 안정'].map(item =>
          <div key={item}><LockKeyhole size={14}/>{item}<small>미측정</small></div>)}
      </div>
    </section>
    {history && <section>
      <div className="panelTitle"><h3><LockKeyhole size={18}/>조작 권한 이력</h3>
        <button className="outline" onClick={refresh}><RotateCcw size={14}/>새로고침</button>
      </div>
      <small className="copy">로그인 또는 새로고침 시점의 최근 {history.rows.length}건입니다. 권한 허용만으로 실행 여부를 알 수 없습니다.</small>
      {history.rows.map(row => <div className="simAudit" key={row.id}>
        <time>{new Date(row.recorded_at).toLocaleString('ko-KR')}</time>
        <span>{row.actor} · {row.actor_role}</span><span>{describe(row.action)}</span>
        <b className={row.allowed ? 'off' : 'fail'}>{row.allowed ? '허용' : '거부'}</b>
      </div>)}
    </section>}
    <section>
      <div className="panelTitle"><h3><History size={18}/>모의 동작 이력</h3><small>최근 16건 · 최신순</small></div>
      {view.log.length === 0 && <small className="copy">아직 모의 동작이 없습니다.</small>}
      {view.log.map(item => <div className="simEntry" key={item.revision}>
        <small>#{item.revision}</small><time>{clock.format(item.time)}</time>{item.message}
      </div>)}
    </section>
  </div>
}

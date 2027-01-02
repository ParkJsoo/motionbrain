import { Button, TextField } from '../shared/ui/controls'
import { useEffect, useState } from 'react'
import {
  LayoutDashboard,
  SlidersHorizontal,
  Logs,
  Film,
  ShieldAlert,
  LogOut,
  Orbit,
  Radio,
  KeyRound,
  CircleUserRound,
} from 'lucide-react'
import { Manual } from '../pages/Manual'
import { useMonitor } from '../features/monitor/useMonitor'
import { Overview } from '../pages/Overview'
import { stamp } from '../shared/time'
import { Inspector } from '../features/records/Inspector'
import { Recordings } from '../pages/Recordings'
import { Records } from '../pages/Records'
import { MonitorWindow } from './MonitorWindow'

const navigation = [
  ['home', '운영 현황', LayoutDashboard],
  ['control', '수동 조작', SlidersHorizontal],
  ['replay', '시연 기록', Film],
  ['events', '운영 이력', Logs],
  ['incidents', '장애 관리', ShieldAlert],
] as const
type Destination = (typeof navigation)[number][0]

export function Console() {
  const { monitor, busy, login, failure, leave, credential, run } = useMonitor()
  const [page, setPage] = useState<Destination>('home')
  const [locked, lock] = useState(false)
  const [selected, inspect] = useState<number | null>(null)
  const [revision, refresh] = useState(0)
  const [dirty, setDirty] = useState(false)
  const [available, setAvailable] = useState<boolean>()
  useEffect(() => {
    const abort = new AbortController()
    fetch('/manual', {
      method: 'HEAD',
      cache: 'no-store',
      redirect: 'error',
      signal: AbortSignal.any([abort.signal, AbortSignal.timeout(3000)]),
    }).then(
      (res) => setAvailable(res.status === 204),
      () => setAvailable(false),
    )
    return () => abort.abort()
  }, [])
  const connected = !!monitor
  useEffect(() => {
    if (!connected) {
      setPage('home')
      inspect(null)
      setDirty(false)
      lock(false)
    }
  }, [connected])
  const data = monitor
  const canControl = data && data.role !== 'viewer'
  const go = (target: Destination) => {
    if (target === 'replay' && !data?.recordingKey) return
    if (!data || locked || (target === 'control' && !canControl)) return
    setPage(target)
    window.scrollTo(0, 0)
  }
  const alert = data?.summary?.active
  return (
    <div className="manualShell">
      <aside>
        <div className="brand">
          <Orbit />
          MotionBrain
        </div>
        <nav aria-label="관제 메뉴">
          {navigation
            .filter(([id]) => id !== 'replay' || !!data?.recordingKey)
            .map(([id, title, Icon]) => (
              <button
                type="button"
                key={id}
                disabled={!data || locked || (id === 'control' && !canControl)}
                aria-current={page === id ? 'page' : undefined}
                onClick={() => go(id)}
              >
                <Icon />
                {title}
                {id === 'incidents' && !!alert && <b>{alert}</b>}
              </button>
            ))}
        </nav>
        <div className="station">
          <Radio />
          <div>
            OWI-535<small>로봇팔 · 5축</small>
          </div>
        </div>
      </aside>
      <div className="workspace">
        <header className="topbar">
          <h1>로봇팔 관제</h1>
          <span className="linkState" data-live={!!data}>
            <i />
            {data ? '관제 연결됨' : '연결 대기'}
          </span>
          {data && (
            <>
              <MonitorWindow data={data} locked={locked} />
              <time>{stamp(data.now)}</time>
              <span className="account">
                <CircleUserRound />
                {data.actor} · {{ viewer: '조회자', operator: '운영자', admin: '관리자' }[data.role]}
              </span>
              <button
                type="button"
                aria-label="로그아웃"
                title="로그아웃"
                disabled={locked}
                onClick={() => leave()}
              >
                <LogOut />
              </button>
            </>
          )}
        </header>
        <main className={page === 'home' ? 'dashboard' : ''}>
          {!data && (
            <section className="signin">
              {!available ? (
                <output className="fail">
                  {available === undefined
                    ? '관제 서버 확인 중'
                    : '제어기 미연결 · 현장 서버의 장치 설정을 확인하세요.'}
                </output>
              ) : (
                <form
                  onSubmit={(e) => {
                    e.preventDefault()
                    const input = e.currentTarget.elements.namedItem('credential') as HTMLInputElement
                    login(input.value)
                    input.value = ''
                  }}
                >
                  <KeyRound />
                  <b>운영자 인증</b>
                  <TextField
                    name="credential"
                    label="운영 토큰"
                    placeholder="운영 토큰"
                    type="password"
                    autoComplete="off"
                    required
                    pattern="[a-f0-9]{64}"
                    disabled={busy}
                  />
                  <Button type="submit" variant="primary" disabled={busy}>
                    {busy ? '확인 중' : '관제 연결'}
                  </Button>
                  <output className={failure ? 'fail' : ''}>
                    {failure || '상태 조회 후 수동 조작에서 제어기를 연결하세요.'}
                  </output>
                </form>
              )}
            </section>
          )}
          {data && !data.storage && (
            <div className="banner" role="alert">
              기록 저장소 확인 필요 · 새 구동 잠금
            </div>
          )}
          {data?.health.issue && page !== 'control' && (
            <div className="banner" role="alert">
              제어기 상태 확인 실패 · {data.health.issue}
            </div>
          )}
          {(!data || page === 'home') && <Overview data={data} go={go} inspect={inspect} />}
          {canControl && (
            <Manual
              active={page === 'control'}
              overview={page === 'home'}
              onLock={lock}
              credential={credential}
              monitor={data}
            />
          )}
          {data?.recordingKey && page === 'replay' && <Recordings access={data.recordingKey} />}
          {data && (page === 'events' || page === 'incidents') && (
            <Records
              key={page}
              revision={revision}
              data={data}
              run={run}
              incidents={page === 'incidents'}
              inspect={inspect}
            />
          )}
          {data && selected != null && (
            <Inspector
              key={selected}
              id={selected}
              data={data}
              run={run}
              inspect={inspect}
              changed={() => setDirty(true)}
              close={() => {
                inspect(null)
                if (dirty) refresh((v) => v + 1)
                setDirty(false)
              }}
            />
          )}
        </main>
      </div>
    </div>
  )
}

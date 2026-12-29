import { useEffect, useRef, useState } from 'react'
import { commandPage, type CommandPage, type CommandQuery, audit, type Audit, interrupts, receipt, state, ticketFor, type Action, type Simulation } from './simProtocol'

type Send = (view: Simulation, action: Action) => void

export function useSimulation(audited: boolean) {
  const [history, setHistory] = useState<Audit | null>(null)
  const [page, setPage] = useState<CommandPage | null>(null)
  const [loading, setLoading] = useState(false)
  const [unavailable, setUnavailable] = useState(false)
  const querying = useRef(false)
  const token = useRef('')
  const channel = useRef<WebSocket | null>(null)
  const [attempt, setAttempt] = useState(0)
  const [view, setView] = useState<Simulation | null>(null)
  const [status, setStatus] = useState(audited ? '계정 인증' : '연결 중')
  const [busy, setBusy] = useState(false)
  const send = useRef<Send | null>(null)

  useEffect(() => {
    const credential = token.current
    token.current = ''
    if (audited && !credential) return
    if (document.hidden) {
      setStatus('화면 비활성 · 연결 종료')
      return
    }
    const path = audited ? '/authorized' : '/simulation'
    const ws = new WebSocket('ws://' + location.host + path)
    channel.current = ws
    if (audited) ws.onopen = () => {
      ws.send(JSON.stringify({ type: 'login', token: credential }))
      ws.onopen = null
    }
    let closed = false, seq = 0, pending = 0
    let lastState = performance.now(), sent = 0
    let confirm: string | undefined
    let latest: Simulation | undefined

    function close(reason: string) {
      if (closed) return
      closed = true
      clearInterval(timer)
      send.current = null
      channel.current = null
      setHistory(null)
      setPage(null)
      querying.current = false
      setLoading(false)
      setUnavailable(false)
      ws.close()
      setView(null)
      setBusy(false)
      setStatus(pending ? '응답 미확인 · 연결 종료' : reason)
    }
    function leave() { close('화면 이탈 · 연결 종료') }
    function visibility() { if (document.hidden) leave() }
    function alive() {
      if (closed) return false
      const now = performance.now()
      if (document.hidden || location.hash !== (audited ? '#authorized' : '#simulation')) leave()
      else if (pending && now - sent >= 350) close('응답 만료')
      else if (now - lastState >= (latest ? 600 : 3000)) close('상태 수신 만료')
      return !closed
    }
    const timer = window.setInterval(alive, 50)
    document.addEventListener('visibilitychange', visibility)
    window.addEventListener('pagehide', leave)
    ws.onclose = ws.onerror = () => close(audited ? '인증 또는 운영 서버 연결 종료' : '모의 서버 연결 끊김')
    ws.onmessage = event => {
      if (!alive()) return
      try {
        const packet = JSON.parse(event.data)
        if (audited && (packet.type === 'commands' || packet.type === 'commands-unavailable')) {
          if (packet.type === 'commands') setPage(commandPage.parse(packet))
          setUnavailable(packet.type !== 'commands')
          querying.current = false
          setLoading(false)
          return
        }
        if (audited && packet.type === 'audit') {
          setHistory(audit.parse(packet))
          return
        }
        if (packet.type === 'receipt') {
          const result = receipt.parse(packet)
          // An interrupt can supersede a pending request. Never confirm the old reply.
          if (result.seq !== pending) return
          pending = 0
          confirm = result.ok ? result.confirm : undefined
          setStatus(confirm ? '응답 수신 · 동작 요청 접수' :
            (result.ok ? '응답 수신 · ' : '거부 · ') + result.message)
          return
        }
        const next = state.parse(packet)
        if (!latest) setStatus('요청 없음')
        lastState = performance.now()
        latest = next
        setView(next)
        setBusy(Boolean(pending))
        if (next.owner === next.client) {
          ws.send(JSON.stringify({ type: 'pulse', ticket: next.ticket, confirm }))
        }
        confirm = undefined
      } catch {
        close('모의 응답 오류')
      }
    }
    send.current = (snapshot, action) => {
      if (!alive() || ws.readyState !== WebSocket.OPEN || !latest) return
      if (!interrupts(action) && (pending || confirm)) return
      const ticket = ticketFor(snapshot, action)
      if (!ticket) return
      confirm = undefined
      pending = ++seq
      sent = performance.now()
      setBusy(true)
      setStatus('응답 대기')
      ws.send(JSON.stringify({ type: 'request', ticket, seq, action }))
    }
    return () => {
      document.removeEventListener('visibilitychange', visibility)
      window.removeEventListener('pagehide', leave)
      leave()
    }
  }, [attempt, audited])

  return { view, busy, status, history,
    report: { page, loading, unavailable, query: (payload: CommandQuery) => {
      if (querying.current || channel.current?.readyState !== WebSocket.OPEN) return
      querying.current = true
      setLoading(true)
      channel.current.send(JSON.stringify(payload))
    } },
    refresh: () => channel.current?.send(JSON.stringify({ type: 'history' })),
    logout: () => channel.current?.close(),
    login: (value: string) => {
      token.current = value
      setStatus('연결 중')
      setAttempt(i => i + 1)
    },
    request: (action: Action) => view && send.current?.(view, action),
    reconnect: () => { setStatus('연결 중'); setAttempt(i => i + 1) } }
}

import { observationLimitMs } from '../../../contracts/incident'
import { useCallback, useEffect, useRef, useState } from 'react'
import {
  operationsPacket,
  type Monitor,
  type Report,
  type ReportResults,
  type Packet,
} from '../../../contracts/operations'

type Job = { complete: (packet: Packet) => void; reject: (reason: Error) => void }

export function useMonitor() {
  const [monitor, setMonitor] = useState<Monitor | null>(null)
  const [busy, setBusy] = useState(false)
  const [failure, setFailure] = useState('')
  const socket = useRef<WebSocket | null>(null)
  const credential = useRef('')
  const job = useRef<Job | null>(null)
  const signed = useRef(false)
  const timer = useRef<number | undefined>(undefined)
  const leave = useCallback((reason = '') => {
    const ws = socket.current
    socket.current = null
    credential.current = ''
    window.clearInterval(timer.current)
    ws?.close()
    job.current?.reject(Error('관제 연결 종료'))
    job.current = null
    setMonitor(null)
    setFailure(
      reason && signed.current
        ? reason + ' · 조작 중이었다면 DISARM과 5축 출력 OFF를 다시 확인하세요.'
        : reason,
    )
    signed.current = false
    setBusy(false)
  }, [])
  useEffect(() => {
    const exit = () => leave()
    window.addEventListener('pagehide', exit)
    return () => {
      window.removeEventListener('pagehide', exit)
      exit()
    }
  }, [leave])
  function login(token: string) {
    if (socket.current) return
    const ws = new WebSocket('ws://' + location.host + '/operations')
    socket.current = ws
    credential.current = token
    setFailure('')
    setBusy(true)
    let received = performance.now(),
      last = 0
    timer.current = window.setInterval(() => {
      if (performance.now() - received > (signed.current ? 3500 : 6000))
        leave('관제 상태 수신 중단 · 다시 연결하세요.')
    }, 400)
    ws.onopen = () => {
      if (ws === socket.current) ws.send(JSON.stringify({ type: 'login', token: credential.current }))
    }
    ws.onmessage = (event) => {
      if (socket.current !== ws) return
      try {
        const packet = operationsPacket.parse(JSON.parse(event.data))
        if (packet.type === 'monitor' || packet.type === 'metrics') {
          const delay = Date.now() - packet.now
          if (packet.now < last || delay < 0 || delay >= observationLimitMs) return
          last = packet.now
          const arrival = performance.now()
          packet.now += delay
          if (packet.type === 'metrics') {
            setMonitor(
              (previous) =>
                previous && {
                  ...previous,
                  health: packet.health,
                  observerKey: packet.observerKey,
                  now: packet.now,
                  received: arrival,
                },
            )
            return
          }
          received = arrival
          signed.current = true
          setMonitor({ ...packet, received })
          setBusy(false)
          return
        }
        const active = job.current
        if (!active) throw Error()
        job.current = null
        active.complete(packet)
      } catch {
        leave('관제 응답 확인 실패')
      }
    }
    ws.onclose = () => {
      if (socket.current === ws)
        leave(
          signed.current
            ? '관제 연결 종료 · 권한과 서버 상태를 확인하세요.'
            : '운영 토큰 또는 인증 서버를 확인하세요.',
        )
    }
  }
  const run = useCallback(<T extends Report>(request: T): Promise<ReportResults[T['type']]> => {
    return new Promise((resolve, reject) => {
      if (job.current || socket.current?.readyState !== WebSocket.OPEN)
        return reject(Error('이전 요청이 끝난 후 다시 조회하세요.'))
      job.current = {
        reject,
        complete(packet) {
          if (packet.type === 'error') return reject(Error(packet.message))
          if (packet.type !== request.type || !('result' in packet)) return reject(Error('응답 확인 실패'))
          // The discriminator above binds this result to the outstanding request.
          resolve(packet.result as ReportResults[T['type']])
        },
      }
      socket.current.send(JSON.stringify(request))
    })
  }, [])
  return { monitor, busy, failure, login, leave, credential, run }
}
export type Run = ReturnType<typeof useMonitor>['run']

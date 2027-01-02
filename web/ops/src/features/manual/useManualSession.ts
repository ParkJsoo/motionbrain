import { useManualLifecycle } from './useManualLifecycle'
import { useCallback, useLayoutEffect, useRef, useState, type RefObject } from 'react'
import {
  manualView,
  type ManualInput,
  type Camera,
  type Displayed,
  type ManualEntry,
  type ManualView,
} from '../../../contracts/manual'
import { useManualInput } from './useManualInput'

type Options = {
  active: boolean
  storage: boolean
  credential: RefObject<string>
  onLock: (locked: boolean) => void
}

export function useManualSession({ active, credential, onLock, storage }: Options) {
  const socket = useRef<WebSocket | null>(null)
  const ticket = useRef('')
  const frames = useRef<Displayed>({ external: null, gripper: null })
  const [framesReady, setReady] = useState(false)
  const [entries, setEntries] = useState<ManualEntry[]>([])
  const acknowledge = useCallback((camera: Camera, frameKey: string | null) => {
    frames.current[camera] = frameKey
    setReady(!!frames.current.external && !!frames.current.gripper)
    const ws = socket.current
    if (
      ws?.readyState === WebSocket.OPEN &&
      ticket.current &&
      control.current &&
      focused.current &&
      document.hasFocus() &&
      !document.hidden
    ) {
      const update: ManualInput = { type: 'display', ticket: ticket.current, displayed: frames.current }
      ws.send(JSON.stringify(update))
    }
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
  useLayoutEffect(() => {
    idle.current = !arming && view?.phase === 'idle' && view.reading?.state === 'IDLE' && view.reading.off
  }, [view, arming])
  useLayoutEffect(() => {
    control.current = active
    frames.current = { external: null, gripper: null }
    setReady(false)
  }, [active])
  const ready = !!(active && inFocus && framesReady && view?.displayConfirmed)
  const armed = !switching && view?.phase === 'armed' && ready
  const { held, clearHold, controls } = useManualInput({
    enabled: armed,
    focused: () => focused.current,
    sendPress: ({ id, axis, side }) => send({ type: 'press', ticket: ticket.current, id, axis, side }),
    release: () => send({ type: 'release' }),
  })

  function send(data: ManualInput | { type: 'login'; token: string }) {
    if (socket.current?.readyState === WebSocket.OPEN) socket.current.send(JSON.stringify(data))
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

  useManualLifecycle({
    close() {
      if (socket.current) leave('연결 종료 · 제어기 상태와 5축 출력 OFF를 다시 확인하세요.')
    },
    stop() {
      if (control.current && socket.current) interrupt('stop')
    },
    focus(value) {
      focused.current = value
      setInFocus(value)
      frames.current = { external: null, gripper: null }
      setReady(false)
    },
    canBlur: () => idle.current && !held.current,
  })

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
    ws.onmessage = (event) => {
      if (socket.current !== ws) return
      try {
        const data = manualView.parse(JSON.parse(event.data))
        if (
          (!focused.current &&
            (data.phase !== 'idle' || !data.reading?.off || data.reading.state !== 'IDLE')) ||
          document.hidden ||
          location.hash ||
          (ticket.current && performance.now() - received >= 400)
        ) {
          return leave('상태 갱신 지연 · 출력 미확인')
        }
        received = performance.now()
        if (!ticket.current) setEntries(data.entries)
        else if (data.entries.length) setEntries((previous) => [...data.entries, ...previous].slice(0, 100))
        ticket.current = data.ticket
        if (data.phase === 'failed') {
          return leave(
            data.reading?.off ? '요청 실패 · IDLE 및 5축 OFF 확인' : '요청 실패 · 종료 상태와 출력 미확인',
          )
        }
        if (['ending', 'releasing', 'checking', 'lighting'].includes(data.phase)) clearHold()
        if (data.inputRejected || !['idle', 'armed'].includes(data.phase)) setSwitching(false)
        if (data.phase !== 'idle' || data.inputRejected) setArming(false)
        setView(data)
        setConnecting(false)
        send({
          type: 'pulse',
          ticket: data.ticket,
          held: held.current?.id ?? null,
          percent: held.current?.percent ?? 1,
          displayed: control.current && focused.current ? frames.current : { external: null, gripper: null },
        })
        if (!previewRequested && data.phase === 'idle' && data.cameras === 'off') {
          previewRequested = true
          send({ type: 'preview' })
        }
      } catch {
        leave('응답 형식 오류 · 출력 미확인')
      }
    }
    ws.onclose = (event) => {
      window.clearInterval(watchdog)
      if (socket.current === ws)
        leave(
          ticket.current
            ? '연결 끊김 · 출력 미확인'
            : event.reason || '연결 보류 · 운영 권한, 다른 콘솔의 점유와 제어기 상태를 확인하세요.',
        )
    }
  }

  const busy = switching || arming || (!!view && view.phase !== 'idle' && view.phase !== 'checking')
  const reading = view?.reading
  const canLight =
    !switching &&
    inFocus &&
    storage &&
    !arming &&
    !controls.press &&
    reading?.off &&
    reading.light != null &&
    (view?.phase === 'idle' || armed)
  const mediaKey = view?.cameras === 'started' ? view.mediaKey : undefined
  useLayoutEffect(() => {
    onLock(busy || connecting)
    return () => onLock(false)
  }, [busy, connecting, onLock])
  const warning =
    view?.cameraFault ||
    (view?.phase === 'checking' ? '제어기 상태 미확인 · 새 관측 전까지 조작 잠금' : view?.holdReason) ||
    (!inFocus && active
      ? '조회 중 · 조작 창으로 돌아오면 새 영상을 확인합니다.'
      : mediaKey && active && !ready
        ? '두 영상 확인 전까지 조작 잠금'
        : '')
  const receiving = active ? ready : framesReady

  function arm() {
    if (!focused.current || !document.hasFocus()) return
    idle.current = false
    setArming(true)
    send({ type: 'arm', ticket: ticket.current })
  }

  function setLight(on: boolean) {
    if (!focused.current || !document.hasFocus() || held.current) return
    setSwitching(true)
    send({ type: 'light', ticket: ticket.current, on })
  }

  return {
    controls,
    view,
    reading,
    armed,
    busy,
    canLight,
    mediaKey,
    acknowledge,
    warning,
    receiving,
    entries,
    message,
    connecting,
    login,
    leave,
    arm,
    setLight,
    interrupt,
    canArm: storage && ready && !busy && view?.phase === 'idle',
  }
}

export type ManualSession = ReturnType<typeof useManualSession>

import { useRef, useState, type PointerEvent } from 'react'

type Hold = { id: string; axis: number; side: number; source: number | string; percent: number }

type InputOptions = {
  focused: () => boolean
  enabled: boolean
  sendPress: (hold: Hold) => void
  release: () => void
}

export function useManualInput({ enabled, focused, sendPress, release }: InputOptions) {
  const held = useRef<Hold | null>(null)
  const stickPointer = useRef<number | null>(null)
  const [speed, setSpeed] = useState(50)
  const [stick, setStick] = useState(false)
  const [press, setPress] = useState<Hold | null>(null)

  function clearHold() {
    held.current = null
    stickPointer.current = null
    setPress(null)
  }

  function start(axis: number, side: number, source: number | string, percent: number) {
    if (!enabled || !focused() || held.current) return
    const id = crypto.randomUUID()
    held.current = { axis, side, source, id, percent }
    setPress(held.current)
    sendPress(held.current)
  }

  function up(source: number | string) {
    if (stickPointer.current === source) stickPointer.current = null
    if (held.current?.source === source) {
      clearHold()
      release()
    }
  }

  function slide(event: PointerEvent<HTMLButtonElement>, axis: number) {
    if (stickPointer.current !== event.pointerId || !event.currentTarget.hasPointerCapture(event.pointerId))
      return
    const rect = event.currentTarget.getBoundingClientRect()
    const offset = Math.round((200 * (event.clientX - rect.left)) / rect.width - 100)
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

  function beginSlide(event: PointerEvent<HTMLButtonElement>, axis: number) {
    if (!enabled || held.current || stickPointer.current !== null || event.button !== 0) return
    stickPointer.current = event.pointerId
    event.currentTarget.setPointerCapture(event.pointerId)
    slide(event, axis)
  }

  function beginPress(event: PointerEvent<HTMLButtonElement>, axis: number, side: number) {
    if (!enabled || held.current || event.button !== 0) return
    event.currentTarget.setPointerCapture(event.pointerId)
    start(axis, side, event.pointerId, speed)
  }

  function releaseKey() {
    if (typeof held.current?.source === 'string') up(held.current.source)
  }

  return {
    held,
    clearHold,
    controls: {
      press,
      stick,
      setStick,
      speed,
      setSpeed,
      start,
      up,
      slide,
      beginSlide,
      beginPress,
      releaseKey,
    },
  }
}

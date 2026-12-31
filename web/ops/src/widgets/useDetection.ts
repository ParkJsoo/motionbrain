import { useCallback, useEffect, useRef, useState } from 'react'
import { detectionPacket, type DetectionState } from '../../contracts/detection'
import { cameraLimitMs } from '../../contracts/manual'

type Ready = Extract<DetectionState, { status: 'ready' }>
export type Observation = Ready & { sequence: number; source: number; expires: number; image: ImageBitmap }
export type DetectionStatus = DetectionState['status'] | 'waiting'
export type DetectionInput = {
  headers: Record<string, string>
  response: Headers
  blob: Blob
  source: number
  sequence: number
  expires: number
}
function stale(frame: Pick<Observation, 'source' | 'expires'>) {
  const age = Date.now() - frame.source
  return age < 0 || age >= cameraLimitMs || performance.now() >= frame.expires
}
export function useDetection(visible: boolean) {
  const [enabled, setEnabled] = useState(false)
  const [state, setState] = useState<Observation | Exclude<DetectionStatus, 'ready'>>('waiting')
  const pending = useRef<AbortController | null>(null)
  const clear = useCallback(() => {
    pending.current?.abort()
    pending.current = null
    setState('waiting')
  }, [])
  useEffect(() => {
    if (!visible) clear()
    return () => pending.current?.abort()
  }, [visible, clear])
  useEffect(() => {
    if (typeof state === 'string') return
    const expire = () => {
      if (stale(state)) setState((current) => (current === state ? 'expired' : current))
    }
    const timer = window.setInterval(expire, 30)
    expire()
    return () => {
      window.clearInterval(timer)
      state.image.close()
    }
  }, [state])
  async function analyze(frame: DetectionInput) {
    if (!enabled || !visible || pending.current || stale(frame)) return
    const id = frame.response.get('X-Detection-Id')
    if (!id) {
      setState(frame.response.get('X-Detection-Status') === 'busy' ? 'busy' : 'unavailable')
      return
    }
    const task = new AbortController()
    pending.current = task
    try {
      const response = await fetch('/manual/detection', {
        headers: { ...frame.headers, 'X-Detection-Id': id },
        cache: 'no-store',
        redirect: 'error',
        signal: AbortSignal.any([task.signal, AbortSignal.timeout(cameraLimitMs)]),
      })
      if (task.signal.aborted) return
      if (!response.ok || response.status === 204) {
        setState(response.status === 204 ? 'expired' : 'unavailable')
        return
      }
      const packet = detectionPacket.safeParse(await response.json())
      if (task.signal.aborted) return
      if (
        !packet.success ||
        packet.data.id !== id ||
        packet.data.sequence !== frame.sequence ||
        packet.data.sourceMs !== frame.source
      ) {
        setState('invalid')
        return
      }
      const value = packet.data.state
      if (value.status !== 'ready') {
        setState(value.status)
        return
      }
      const image = await createImageBitmap(frame.blob)
      if (task.signal.aborted) {
        image.close()
        return
      }
      const [w, h] = value.result.imageSize
      if (image.width !== w || image.height !== h || stale(frame)) {
        image.close()
        setState(stale(frame) ? 'expired' : 'invalid')
        return
      }
      setState({ ...value, sequence: frame.sequence, source: frame.source, expires: frame.expires, image })
    } catch {
      if (!task.signal.aborted) setState('unavailable')
    } finally {
      if (pending.current === task) pending.current = null
    }
  }
  return {
    enabled: enabled && visible,
    available: () => enabled && visible && !pending.current,
    toggle() {
      clear()
      setEnabled(!enabled)
    },
    clear,
    analyze,
    state,
  }
}

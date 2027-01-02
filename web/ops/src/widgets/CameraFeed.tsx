import { Button } from '../shared/ui/controls'
import { type DetectionInput, useDetection } from './useDetection'
import { DetectionPanel } from './DetectionPanel'
import { useEffectEvent, useEffect, useRef, useState } from 'react'
import { ScanLine, VideoOff, Video } from 'lucide-react'
import { cameraLimitMs, cameraNames, type Camera } from '../../contracts/manual'

type Props = {
  detector?: ReturnType<typeof useDetection>
  view: Camera
  mediaKey?: string
  acknowledge?: (view: Camera, frameKey: string | null) => void
}

function CameraFeed({ view, mediaKey, acknowledge, detector }: Props) {
  const detectionRequested = useEffectEvent(() => detector?.available() ?? false)
  const analyze = useEffectEvent((frame: DetectionInput) => detector?.analyze(frame))
  const clearDetection = useEffectEvent(() => detector?.clear())
  const canvas = useRef<HTMLCanvasElement>(null)
  const [sample, setSample] = useState<{ source: number; ingress: number; sequence: number } | null>(null)
  const [problem, setProblem] = useState('')
  const [age, setAge] = useState(0)

  useEffect(() => {
    if (!mediaKey) return
    const key = mediaKey
    const request = new AbortController()
    const surface = canvas.current
    const drawing = surface?.getContext('2d')
    if (!surface || !drawing) {
      acknowledge?.(view, null)
      setProblem('영상 표시 불가')
      return
    }
    const target = surface
    const context = drawing
    let latest = -1,
      source = 0,
      expires = 0,
      stopped = false
    let poll: number
    let fast = false
    function clear(reason: string) {
      source = 0
      fast = false
      clearDetection()
      acknowledge?.(view, null)
      context.clearRect(0, 0, target.width, target.height)
      setSample(null)
      setProblem(reason)
    }
    const clock = window.setInterval(() => {
      if (!source) return
      const elapsed = Date.now() - source
      if (elapsed < 0 || elapsed >= cameraLimitMs || performance.now() >= expires) clear('영상 지연')
      else setAge(elapsed)
    }, 40)

    async function next() {
      let delay = 75
      try {
        const headers = { [acknowledge ? 'X-Preview-Session' : 'X-Observe-Session']: key }
        const detect = detectionRequested()
        const response = await fetch('/manual/' + view, {
          headers: {
            ...headers,
            ...(detect ? { 'X-Detect': '1' } : {}),
            'X-Last-Sequence': String(latest),
          },
          redirect: 'error',
          cache: 'no-store',
          signal: AbortSignal.any([request.signal, AbortSignal.timeout(cameraLimitMs)]),
        })
        if (response.status === 204) {
          if (fast) delay = 15
          return
        }
        const frameKey = response.headers.get('X-Frame-Key')
        const sequence = Number(response.headers.get('X-Sequence'))
        const at = Number(response.headers.get('X-Source-Ms'))
        const ingress = Number(response.headers.get('X-Ingress-Ms'))
        if (!response.ok || (acknowledge && !frameKey) || !Number.isSafeInteger(sequence) || !at)
          throw Error()
        if (sequence <= latest) {
          await response.body?.cancel()
          return
        }
        const blob = await response.blob()
        const frame = await createImageBitmap(blob)
        try {
          if (stopped) return
          const elapsed = Date.now() - at
          if (elapsed < 0 || elapsed >= cameraLimitMs) return clear('영상 지연')
          target.width = frame.width
          target.height = frame.height
          context.drawImage(frame, 0, 0)
          latest = sequence
          // Only tighten polling after two fast samples on the operator feed.
          fast = !!acknowledge && source > 0 && at > source && at - source < 170
          source = at
          expires = performance.now() + cameraLimitMs - elapsed
          setSample({ source, ingress, sequence })
          setAge(elapsed)
          acknowledge?.(view, frameKey)
          if (fast) delay = 35
          if (detect) void analyze({ response: response.headers, headers, blob, sequence, source, expires })
        } finally {
          frame.close()
        }
      } catch {
        if (!stopped) clear('영상 수신 또는 해독 실패')
      } finally {
        if (!stopped) poll = window.setTimeout(next, delay)
      }
    }
    void next()
    return () => {
      stopped = true
      request.abort()
      window.clearTimeout(poll)
      window.clearInterval(clock)
      acknowledge?.(view, null)
    }
  }, [view, mediaKey, acknowledge])

  return (
    <section className="manualFeed">
      <div className="feedTitle">
        <h3>
          <Video size={17} />
          {cameraNames[view]}
        </h3>
        {detector && mediaKey && (
          <Button
            className="detectToggle"
            aria-label="외부 영상 객체 검출"
            aria-pressed={detector.enabled}
            onClick={detector.toggle}
            title="같은 Mac의 추론 서버에서 외부 영상을 분석합니다"
          >
            <ScanLine size={14} />
            검출
          </Button>
        )}
        <span className={sample ? 'off' : problem ? 'fail' : ''}>
          {sample ? age + ' ms 전' : problem || (mediaKey ? '수신 대기' : '꺼짐')}
        </span>
      </div>
      <div className="manualFrame">
        <canvas ref={canvas} aria-label={cameraNames[view] + ' 영상'} hidden={!sample} />
        {!sample && <VideoOff size={29} />}
        {sample && (
          <span>
            #{sample.sequence}　수신까지 {sample.ingress} ms
          </span>
        )}
      </div>
    </section>
  )
}

export function CameraFeeds({
  mediaKey,
  acknowledge,
  visible = true,
}: Pick<Props, 'mediaKey' | 'acknowledge'> & { visible?: boolean }) {
  const detector = useDetection(!!mediaKey && visible)
  return (
    <>
      <div className={acknowledge ? 'manualFeeds' : 'manualFeeds observerFeeds'}>
        <CameraFeed view="external" mediaKey={mediaKey} acknowledge={acknowledge} detector={detector} />
        <CameraFeed view="gripper" mediaKey={mediaKey} acknowledge={acknowledge} />
      </div>
      {detector.enabled && <DetectionPanel state={detector.state} />}
    </>
  )
}
export function ObserverFeeds({ access }: { access: string }) {
  return <CameraFeeds key={access} mediaKey={access} />
}

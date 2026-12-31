import { useEffect, useLayoutEffect, useRef, useState } from 'react'
import { ScanLine } from 'lucide-react'
import type { DetectionBox } from '../../contracts/detection'
import type { Observation, DetectionStatus } from './useDetection'
import './detection.css'

const messages = {
  display: '분석 영상 표시 불가',
  waiting: '첫 검출 대기 중',
  busy: '추론 서버 사용 중',
  unavailable: '추론 서버 연결 확인 필요',
  expired: '검출 기한 초과',
  invalid: '검출 결과 불일치',
  unsupported: '지원하지 않는 영상 규격',
}
function percent(score: number) {
  return Math.round(score * 100) + '%'
}
function Marker({ box, scale, height }: { box: DetectionBox; scale: number; height: number }) {
  const [x, y, w, h] = box.xywh.map((n) => n * scale)
  const pink = box.label === 'pink_pillar'
  const title = (pink ? '기둥' : '집게') + ' ' + percent(box.score)
  const side = pink && x >= 120
  const left = side ? x - 120 : Math.min(x, 524)
  const top = side ? Math.min(y, height - 32) : y >= 34 ? y - 34 : Math.min(y + h + 2, height - 32)
  return (
    <g className={pink ? 'pillar' : 'gripper'}>
      <rect x={x} y={y} width={w} height={h} fill="none" stroke="currentColor" strokeWidth="3" />
      <rect x={left} y={top} width="116" height="32" rx="5" fill="currentColor" />
      <text x={left + 8} y={top + 23}>
        {title}
      </text>
    </g>
  )
}

function MatchedFrame({
  observation,
  failed,
}: {
  observation: Observation
  failed: (sequence: number) => void
}) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const { image, result } = observation
  const [width, height] = result.imageSize
  const scale = 640 / width
  const selected = result.pillar
  const boxes = result.boxes.filter((box) => box.label === 'gripper')
  if (selected) boxes.unshift(selected)
  useLayoutEffect(() => {
    const surface = canvas.current
    const lost = () => failed(observation.sequence)
    try {
      const context = surface?.getContext('2d')
      if (!surface || !context || context.isContextLost()) return lost()
      context.drawImage(image, 0, 0)
      surface.addEventListener('contextlost', lost)
      return () => surface.removeEventListener('contextlost', lost)
    } catch {
      lost()
    }
  }, [image, observation.sequence, failed])
  return (
    <div className="matchedFrame">
      <canvas ref={canvas} width={width} height={height} aria-label="분석한 외부 영상" />
      <svg viewBox={'0 0 640 ' + height * scale} role="img" aria-label="검출 영역">
        {boxes.map((box) => (
          <Marker key={box.label + box.xywh.join(',')} box={box} scale={scale} height={height * scale} />
        ))}
      </svg>
    </div>
  )
}

function Details({ observation }: { observation: Observation }) {
  const { sequence, result, provider, source } = observation
  const [, tick] = useState(0)
  useEffect(() => {
    const timer = window.setInterval(() => tick((n) => n + 1), 80)
    return () => window.clearInterval(timer)
  }, [])
  const grippers = result.boxes.filter((b) => b.label === 'gripper')
  return (
    <>
      <div className="detectionStamp">
        #{sequence} · {Math.max(0, Date.now() - source)} ms 전
      </div>
      <dl>
        <div className="pillar">
          <dt>분홍 기둥</dt>
          <dd>
            {result.pillar
              ? percent(result.pillar.score)
              : result.pillarSource === 'missing'
                ? '미검출'
                : '선택 보류'}
          </dd>
        </div>
        <div className="gripper">
          <dt>집게 후보</dt>
          <dd>
            {grippers.length === 0
              ? '미검출'
              : grippers.length === 1
                ? percent(grippers[0].score)
                : grippers.length + '개'}
          </dd>
        </div>
      </dl>
      <div className="detectorInfo" title={result.modelSha256}>
        {provider === 'CoreMLExecutionProvider' ? 'Core ML' : 'CPU'} · {result.modelSha256.slice(0, 8)} · 추론{' '}
        {Math.round(result.timingMs.inference)} ms
      </div>
    </>
  )
}

export function DetectionPanel({
  state: sample,
}: {
  state: Observation | Exclude<DetectionStatus, 'ready'>
}) {
  const [failed, setFailed] = useState<number>()
  const state = typeof sample !== 'string' && failed === sample.sequence ? 'display' : sample
  return (
    <section className="detectionPanel" aria-label="외부 영상 객체 검출">
      {typeof state === 'string' ? (
        <div className="detectionPlaceholder">
          <ScanLine size={32} />
        </div>
      ) : (
        <MatchedFrame observation={state} failed={setFailed} />
      )}
      <div className="detectionSummary">
        <h3>
          객체 검출 <small>관측 전용</small>
        </h3>
        {typeof state === 'string' ? <output>{messages[state]}</output> : <Details observation={state} />}
      </div>
    </section>
  )
}

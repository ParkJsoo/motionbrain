import { PanelHeader, EmptyState } from '../shared/ui/controls'
import { memo, useState } from 'react'
import { Activity } from 'lucide-react'
import { stamp } from '../shared/time'
import { current, useClock } from '../entities/observation'
import { isCurrentObservation } from '../../contracts/incident'
import type { Monitor, Sample } from '../../contracts/operations'

export const Trend = memo(function Trend({ samples }: { samples: Sample[] }) {
  const [timing, setTiming] = useState(false)
  const points = samples.map((s) => ({ at: s.at, y: timing ? s.elapsed : s.reading.angle }))
  const values = points.flatMap((p) => (p.y == null ? [] : [p.y]))
  const unit = timing ? ' ms' : '°'
  const low = timing || !values.length ? 0 : Math.floor(Math.min(...values) - 0.2)
  const high = values.length ? Math.ceil(Math.max(...values) + (timing ? 5 : 0.2)) : 1
  const span = Math.max(high - low, 1)
  const left = points[0]?.at,
    right = points.at(-1)?.at ?? 0
  let path = '',
    line = false
  for (const [i, p] of points.entries()) {
    if (p.y == null) {
      line = false
      continue
    }
    const gap = p.at - (points[i - 1]?.at ?? p.at)
    const x = ((p.at - left) / Math.max(1, right - left)) * 600
    const y = 106 - ((p.y - low) / span) * 100
    path += (line && gap >= 0 && gap < 2400 ? 'L' : 'M') + x + ',' + y + ' '
    line = true
  }
  return (
    <section className="trend">
      <PanelHeader icon={<Activity />} title="상태 추이">
        <div className="switch">
          {['M4 어깨각', '상태 확인 시간'].map((name, i) => (
            <button type="button" key={name} aria-pressed={timing === !!i} onClick={() => setTiming(!!i)}>
              {name}
            </button>
          ))}
        </div>
      </PanelHeader>
      {values.length < 2 ? (
        <EmptyState>수신한 관측이 두 건 이상이면 추이가 표시됩니다.</EmptyState>
      ) : (
        <>
          <div className="chart">
            <div>
              <span>
                {high}
                {unit}
              </span>
              <span>
                {low}
                {unit}
              </span>
            </div>
            <svg
              viewBox="0 0 600 112"
              preserveAspectRatio="none"
              role="img"
              aria-label={timing ? '상태 확인 시간 추이' : 'M4 어깨각 추이'}
            >
              {[6, 31, 56, 81, 106].map((y) => (
                <path
                  key={y}
                  d={'M0 ' + y + ' H600'}
                  stroke="var(--line)"
                  vectorEffect="non-scaling-stroke"
                />
              ))}
              <path
                d={path}
                stroke="var(--accent)"
                strokeWidth="2"
                fill="none"
                vectorEffect="non-scaling-stroke"
              />
            </svg>
          </div>
          <footer>
            <span>{stamp(left)}</span>최근 {points.length}건 ·{' '}
            {timing ? '조회 또는 명령 시작부터 상태 확인까지' : 'M4 각도 센서'}
            <span>{stamp(right)}</span>
          </footer>
        </>
      )}
    </section>
  )
})

export function ControllerResponse({ packet, since }: { packet: Monitor; since: number }) {
  const data = useClock(packet)
  const sample = data.health.sample
  return (
    <div className="faultHealth">
      <b>제어기 통신</b>
      {data.health.issue ? (
        <span className="fail">{data.health.issue}</span>
      ) : sample && sample.at > since && isCurrentObservation(data.now, sample.at) ? (
        <span className="ok">응답 확인 · {stamp(sample.at)}</span>
      ) : (
        <span>새 응답 대기</span>
      )}
    </div>
  )
}

export function LivePanel({ packet }: { packet: Monitor }) {
  const data = useClock(packet)
  const summary = data.summary
  const issue = summary?.issues[0]
  const sample = current(data)
  return (
    <section className="livePanel" aria-label="운영 현황">
      <section>
        <PanelHeader icon={<Activity />} title="운영 현황">
          <small>{sample ? stamp(sample.at) : '현재값 미확인'}</small>
        </PanelHeader>
        <div className="liveStats">
          <span>
            상태 확인<b>{sample ? sample.elapsed + ' ms' : '—'}</b>
          </span>
          <span>
            24시간 응답<b>{summary ? summary.accepted + '건' : '—'}</b>
          </span>
          <span>
            미해결 장애
            <b className={summary?.active ? 'fail' : ''}>{summary ? summary.active + '건' : '—'}</b>
          </span>
        </div>
        {(data.health.issue || issue) && (
          <div className="liveFault">{data.health.issue || issue?.action + ' · ' + issue?.detail}</div>
        )}
      </section>
      <Trend samples={data.samples} />
    </section>
  )
}

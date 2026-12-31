import { Button, PanelHeader, EmptyState } from '../shared/ui/controls'
import {
  Activity,
  ArrowRight,
  CheckCircle2,
  ChevronRight,
  Timer,
  Radio,
  TriangleAlert,
  SlidersHorizontal,
} from 'lucide-react'
import { ObserverFeeds } from '../widgets/CameraFeed'
import { Devices } from '../widgets/Devices'
import { Trend } from '../widgets/Telemetry'
import { current, useClock } from '../entities/observation'
import { EventBadge } from '../entities/EventBadge'
import { stamp } from '../shared/time'
import type { EventRow, Monitor } from '../../contracts/operations'

type Props = {
  data: Monitor | null
  go?: (page: 'control' | 'events' | 'incidents') => void
  inspect?: (id: number) => void
}
function List({ rows, inspect, empty }: { rows?: EventRow[]; inspect: Props['inspect']; empty: string }) {
  if (!rows?.length)
    return (
      <EmptyState>
        {rows ? (
          <>
            <CheckCircle2 />
            {empty}
          </>
        ) : (
          '기록 조회 대기'
        )}
      </EmptyState>
    )
  return (
    <div className="digest">
      {rows.map((row) => (
        <button type="button" key={row.id} disabled={!inspect} onClick={() => inspect?.(row.id)}>
          <EventBadge row={row} />
          <span>
            <b>{row.action}</b>
            <small>{row.detail}</small>
          </span>
          <time title={stamp(row.at, true)}>
            {new Date(row.at).toDateString() === new Date().toDateString()
              ? stamp(row.at)
              : stamp(row.at, true).slice(5, 16)}
          </time>
          {inspect && <ChevronRight />}
        </button>
      ))}
    </div>
  )
}

function OverviewSummary({ data: packet, go }: Props) {
  const data = useClock(packet)
  const sample = current(data)
  const read = sample?.reading
  const stats = data?.summary
  const owner = data?.health.operator
  const phase = data?.health.phase
  const transition = phase && ['arming', 'pressing', 'releasing', 'ending'].includes(phase)
  return (
    <>
      <div className="intro">
        <div>
          <h2>운영 현황</h2>
          <span>OWI-535　/　5축 로봇팔</span>
        </div>
        {go ? (
          <Button variant="primary" disabled={!data || data.role === 'viewer'} onClick={() => go('control')}>
            <SlidersHorizontal />
            수동 조작
            <ArrowRight />
          </Button>
        ) : (
          <span>조회 전용　{data && stamp(data.now)}</span>
        )}
      </div>
      <div className="tiles">
        <section>
          <h3>
            <Radio />
            제어기
          </h3>
          <strong className={read ? 'ok' : ''}>{read?.state || (transition ? '전환 중' : '미확인')}</strong>
          <small>{owner ? '조작자 ' + owner : data ? '조작권 미점유' : '인증 대기'}</small>
        </section>
        <section>
          <h3>
            <Activity />
            모터 출력
          </h3>
          <strong>{read ? (read.off ? '5축 OFF' : '출력 감지') : '—'}</strong>
          <small>M4 어깨　{read?.angle == null ? '미확인' : read.angle.toFixed(2) + '°'}</small>
        </section>
        <section>
          <h3>
            <Timer />
            명령 응답 · 24시간
          </h3>
          <strong>
            {stats?.accepted ?? '—'} <em>건　전송 {stats?.sent ?? '—'}건</em>
          </strong>
          <small>평균 응답　{stats?.latency == null ? '—' : stats.latency + ' ms'}</small>
        </section>
        <section>
          <h3>
            <TriangleAlert />
            미해결 장애
          </h3>
          <strong className={stats?.active ? 'fail' : ''}>
            {stats?.active ?? '—'} <em>건</em>
          </strong>
          <small>최근 24시간 발생　{stats?.faults ?? '—'}건</small>
        </section>
      </div>
    </>
  )
}

function LiveDevices({ data }: Pick<Props, 'data'>) {
  return <Devices data={useClock(data)} />
}

export function Overview({ data, go, inspect }: Props) {
  const stats = data?.summary
  return (
    <>
      <OverviewSummary data={data} go={go} />
      {!go && data?.observerKey && <ObserverFeeds access={data.observerKey} />}
      <div className="overviewGrid">
        <div>
          <LiveDevices data={data} />
          <Trend samples={data?.samples ?? []} />
        </div>
        <div>
          <section>
            <PanelHeader icon={<TriangleAlert />} title="대응 필요">
              {go && (
                <button type="button" disabled={!data} onClick={() => go('incidents')}>
                  장애 관리 <ArrowRight />
                </button>
              )}
            </PanelHeader>
            <List rows={stats?.issues} empty="미해결 장애가 없습니다." inspect={inspect} />
          </section>
          <section>
            <PanelHeader icon={<Activity />} title="최근 활동">
              {go && (
                <button type="button" disabled={!data} onClick={() => go('events')}>
                  전체 이력 <ArrowRight />
                </button>
              )}
            </PanelHeader>
            <List rows={stats?.recent} empty="저장된 이벤트가 없습니다." inspect={inspect} />
          </section>
        </div>
      </div>
    </>
  )
}

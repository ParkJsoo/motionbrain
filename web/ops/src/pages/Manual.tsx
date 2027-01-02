import { Button } from '../shared/ui/controls'
import type { RefObject } from 'react'
import { ShieldAlert, Unplug, Video } from 'lucide-react'
import { CameraFeeds, ObserverFeeds } from '../widgets/CameraFeed'
import { LivePanel } from '../widgets/Telemetry'
import type { Monitor } from '../../contracts/operations'
import { time } from '../shared/time'
import { useManualSession } from '../features/manual/useManualSession'
import { StatusBar } from '../features/manual/StatusBar'
import { HistoryPanel } from '../features/manual/HistoryPanel'
import { JointControls } from '../features/manual/JointControls'
import '../manual.css'

type Props = {
  active: boolean
  overview: boolean
  credential: RefObject<string>
  onLock: (value: boolean) => void
  monitor: Monitor
}

export function Manual({ active, overview, credential, onLock, monitor }: Props) {
  const {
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
    canArm,
    setLight,
    interrupt,
  } = useManualSession({ active, credential, onLock, storage: monitor.storage })
  const latestFault = entries.find((row) => row.kind === 'fault')
  const showFeeds = active || (overview && !!view)
  if (!view && !connecting && monitor.health.operator && (overview || active)) {
    return (
      <div className="watching">
        {message && (
          <div className="banner" role="alert">
            {message}
          </div>
        )}
        <div className="intro">
          <h2>실시간 모니터링</h2>
          <span>조회 전용 · 조작자 {monitor.health.operator}</span>
        </div>
        {monitor.observerKey && <ObserverFeeds access={monitor.observerKey} />}
        {active && <LivePanel packet={monitor} />}
      </div>
    )
  }
  if (!active && !view) return message && !connecting ? <output className="banner">{message}</output> : null
  return (
    <div className={active ? 'manualBoard' : 'connectedDevices'}>
      {active && (
        <StatusBar
          view={view}
          reading={reading}
          busy={busy}
          arm={arm}
          canArm={canArm}
          interrupt={interrupt}
        />
      )}
      <div className="manualSession">
        {view ? (
          <>
            <span className="feedState">
              <Video size={16} />
              {view.cameraFault ? '영상 중단' : receiving ? '영상 수신 중' : '영상 확인 중'}
            </span>
            <output className={warning || view.recordingNotice ? 'fail' : ''}>
              {warning ||
                view.recordingNotice ||
                (active
                  ? receiving
                    ? '카메라별 독립 수신 · 집게 영상은 요청 시각 기준'
                    : '두 영상을 확인하고 있습니다.'
                  : '제어기 연결됨 · 이 창에서 조작권 보유')}
            </output>
            {view.recordingPhase && (
              <span>{view.recordingPhase === 'capturing' ? '시연 자동 기록 중' : '종료 구간 저장 중'}</span>
            )}
            <Button
              className="disconnectAction"
              onClick={() =>
                leave(busy || !reading?.off ? '연결 종료 · 제어기 상태와 출력 OFF를 다시 확인하세요.' : '')
              }
            >
              <Unplug size={15} />
              연결 종료
            </Button>
          </>
        ) : (
          <>
            <Button variant="primary" disabled={connecting} onClick={login}>
              제어기·카메라 연결
            </Button>
            <output>{message || '현장에서 팔의 이동 여유를 확인한 뒤 연결하세요.'}</output>
          </>
        )}
      </div>
      <div className="manualWorkspace" hidden={!showFeeds}>
        <CameraFeeds key={mediaKey} mediaKey={mediaKey} acknowledge={acknowledge} visible={showFeeds} />
        {active && (
          <JointControls
            view={view}
            reading={reading}
            armed={armed}
            busy={busy}
            controls={controls}
            canLight={canLight}
            setLight={setLight}
          />
        )}
        {active && (
          <div className="manualRecords">
            <LivePanel packet={monitor} />
            <div className="manualIncident" data-fault={!!latestFault}>
              <ShieldAlert size={17} />
              <b>최근 장애</b>
              {latestFault ? (
                <>
                  <time>{time(latestFault.at)}</time>
                  <span>
                    {latestFault.action} · {latestFault.detail}
                  </span>
                </>
              ) : (
                <span>{view ? '기록된 장애 없음' : '연결 후 이력 확인'}</span>
              )}
            </div>
            <HistoryPanel entries={entries} />
          </div>
        )}
      </div>
    </div>
  )
}

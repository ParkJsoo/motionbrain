import { Button } from '../../shared/ui/controls'
import { Activity, OctagonX, Power } from 'lucide-react'
import type { ManualSession } from './useManualSession'

const phases = {
  lighting: '라이트 확인 중',
  recovery: '이전 ARM 감지 · STOP 필요',
  checking: '제어기 확인 중',
  idle: '조작 대기',
  arming: 'ARM 확인 중',
  armed: '방향 입력 대기',
  pressing: '누름 확인 중',
  running: '수동 명령 승인',
  releasing: '출력 확인 중',
  ending: '종료 확인 중',
  failed: '요청 결과 미확인',
}

export function StatusBar({
  view,
  reading,
  busy,
  arm,
  canArm,
  interrupt,
}: Pick<ManualSession, 'view' | 'reading' | 'busy' | 'arm' | 'canArm' | 'interrupt'>) {
  return (
    <div className="manualBar">
      <h2>
        <Activity size={18} />
        <output>{view ? phases[view.phase] : '연결 대기'}</output>
      </h2>
      <div className="manualSummary">
        <span>
          제어기 <b>{reading?.state ?? '미확인'}</b>
        </span>
        <span>
          출력{' '}
          <b className={reading?.off ? 'off' : ''}>
            {!reading ? '미확인' : reading.off ? '5축 OFF' : '출력 감지'}
          </b>
        </span>
        <span>
          M4 어깨 <b>{reading?.angle == null ? '미확인' : reading.angle.toFixed(2) + '°'}</b>
        </span>
      </div>
      <div className="manualActions">
        <Button className="armAction" disabled={!canArm} onClick={arm}>
          <Power size={16} />
          ARM
        </Button>
        <Button
          variant="outline"
          disabled={!busy || view?.phase === 'recovery' || view?.phase === 'ending'}
          onClick={() => interrupt('disarm')}
        >
          DISARM
        </Button>
        <button type="button" className="manualStop" disabled={!view} onClick={() => interrupt('stop')}>
          <OctagonX size={21} />
          STOP
        </button>
      </div>
    </div>
  )
}

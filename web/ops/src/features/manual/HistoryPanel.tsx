import { useState } from 'react'
import { History } from 'lucide-react'
import type { ManualEntry } from '../../../contracts/manual'
import { time } from '../../shared/time'

export function HistoryPanel({ entries }: { entries: ManualEntry[] }) {
  const [faults, setFaults] = useState(false)
  const visible = faults ? entries.filter((row) => row.kind === 'fault') : entries
  return (
    <section className="manualHistory">
      <div className="feedTitle">
        <h3>
          <History size={17} />
          명령 이력
        </h3>
        <small>중계 서버 시각 · 최근 100건</small>
        <button type="button" aria-pressed={faults} onClick={() => setFaults(!faults)}>
          장애만 보기
        </button>
      </div>
      {/* biome-ignore lint/a11y/noNoninteractiveTabindex: 키보드로 명령 이력 영역을 스크롤할 수 있어야 한다. */}
      <div className="manualLog" tabIndex={0}>
        {!visible.length && <p>{faults ? '기록된 장애가 없습니다.' : '세션에서 확인한 명령이 없습니다.'}</p>}
        {visible.map((row) => (
          <div key={row.id} data-kind={row.kind}>
            <time>{time(row.at)}</time>
            <b>{row.action}</b>
            <span>{row.detail}</span>
          </div>
        ))}
      </div>
    </section>
  )
}

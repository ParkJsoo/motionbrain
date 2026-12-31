import { createPortal } from 'react-dom'
import { useLayoutEffect, useState } from 'react'
import { ExternalLink } from 'lucide-react'
import { Overview } from '../pages/Overview'
import type { Monitor } from '../../contracts/operations'

export function MonitorWindow({ data, locked }: { data: Monitor; locked: boolean }) {
  const [target, setTarget] = useState<HTMLElement | null>(null)
  const [blocked, setBlocked] = useState(false)
  useLayoutEffect(() => {
    const popup = target?.ownerDocument.defaultView
    if (!popup) return
    const close = () => setTarget(null)
    const timer = window.setInterval(() => {
      if (popup.closed) close()
    }, 500)
    const shutdown = () => {
      if (!popup.closed) popup.close()
    }
    window.addEventListener('pagehide', shutdown)
    popup.addEventListener('pagehide', close)
    return () => {
      window.removeEventListener('pagehide', shutdown)
      window.clearInterval(timer)
      if (!popup.closed && target?.ownerDocument.defaultView) {
        popup.removeEventListener('pagehide', close)
        popup.close()
      }
    }
  }, [target])
  function open() {
    const current = target?.ownerDocument.defaultView
    if (current && !current.closed) return current.focus()
    const popup = window.open('', '_blank', 'popup,width=1130,height=920')
    setBlocked(!popup)
    if (!popup) return
    popup.opener = null
    const doc = popup.document
    doc.title = '운영 현황 · MotionBrain'
    for (const style of document.querySelectorAll('link[rel=stylesheet],style'))
      doc.head.append(style.cloneNode(true))
    setTarget(doc.body)
  }
  return (
    <>
      <button
        type="button"
        className="detach"
        disabled={locked}
        onClick={open}
        title="운영 현황을 조회 전용 창에 표시"
      >
        <ExternalLink />
        {target ? '현황 창 보기' : '운영 현황 새 창'}
      </button>
      {blocked && <span role="alert">팝업 차단됨</span>}
      {target &&
        createPortal(
          <div className="manualShell detached">
            <main>
              {!data.storage && <div className="banner">운영 기록 저장 불가</div>}
              <Overview data={data} />
            </main>
          </div>,
          target,
        )}
    </>
  )
}

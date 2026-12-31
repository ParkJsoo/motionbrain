import { useEffect, useEffectEvent } from 'react'

type Lifecycle = {
  close: () => void
  stop: () => void
  focus: (focused: boolean) => void
  canBlur: () => boolean
}

export function useManualLifecycle(actions: Lifecycle) {
  const close = useEffectEvent(actions.close)
  const stop = useEffectEvent(actions.stop)
  const focus = useEffectEvent(actions.focus)
  const canBlur = useEffectEvent(actions.canBlur)
  useEffect(() => {
    const hidden = () => {
      if (document.hidden) close()
    }
    const onEscape = (event: KeyboardEvent) => {
      if (event.key === 'Escape' && !event.repeat) stop()
    }
    const blur = () => {
      focus(false)
      if (!canBlur()) close()
    }
    const resume = () => focus(true)
    window.addEventListener('blur', blur)
    window.addEventListener('focus', resume)
    const navigate = () => {
      close()
      history.replaceState(null, '', location.pathname)
    }
    window.addEventListener('hashchange', navigate)
    window.addEventListener('pagehide', close)
    window.addEventListener('keydown', onEscape)
    document.addEventListener('visibilitychange', hidden)
    return () => {
      window.removeEventListener('blur', blur)
      window.removeEventListener('focus', resume)
      window.removeEventListener('hashchange', navigate)
      window.removeEventListener('pagehide', close)
      window.removeEventListener('keydown', onEscape)
      document.removeEventListener('visibilitychange', hidden)
      close()
    }
  }, [])
}

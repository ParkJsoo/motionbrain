import { useEffect, useState } from 'react'
import type { Monitor } from '../../contracts/operations'
import { isCurrentObservation } from '../../contracts/incident'

export function current(data: Monitor | null) {
  const phase = data?.health.phase
  if (phase && !['idle', 'armed', 'running'].includes(phase)) return null
  const sample = data?.health.sample
  return data && sample && !data.health.issue && isCurrentObservation(data.now, sample.at) ? sample : null
}

export function useClock(packet: Monitor): Monitor
export function useClock(packet: Monitor | null): Monitor | null
export function useClock(packet: Monitor | null) {
  const [, repaint] = useState(0)
  const enabled = !!packet
  useEffect(() => {
    if (!enabled) return
    const tick = window.setInterval(() => repaint((n) => n + 1), 80)
    return () => window.clearInterval(tick)
  }, [enabled])
  return (
    packet && {
      ...packet,
      now: Math.max(Date.now(), packet.now + Math.floor(performance.now() - packet.received)),
    }
  )
}

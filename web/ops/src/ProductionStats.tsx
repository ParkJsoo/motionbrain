import { useState } from 'react'
import type { Board } from './productionProtocol'
import { productionMetrics } from './productionMetrics'

const time = (n: number | null) => n === null ? '—' : (n / 1000).toFixed(3) + '초'

export function ProductionStats({ data, reasons }: { data: Board, reasons: Record<string, string> }) {
  const { done, closed, rate, span, blocks, fixture, arm_a, arm_b } = productionMetrics(data)
  const [expanded, expand] = useState(false)
  const rows = [['공용 설비', fixture], ['팔 A', arm_a], ['팔 B', arm_b]] as const
  return <section className="prodStats" aria-label="생산 지표">
    <div className="prodNumbers">
      <div><small>완료 / 전체 주문</small><b>{done} / {data.orders.length}건</b>
        <small>종결 {closed}건 중 완료 {closed ? (100 * done / closed).toFixed(1) + '%' : '—'}</small></div>
      <div><small>시간당 완료 주문</small><b>{rate === null ? '—' : rate.toFixed(1) + '건'}</b>
        <small>첫 기록 ~ 최신 기록 · {span ? time(span) : '구간 미확정'}</small></div>
      <div><small>평균 공정 주기 · 모의</small><b>{time(fixture.cycle)}</b>
        <small>복귀 확인 {fixture.verified} / 배정 {fixture.assigned}건</small></div>
      <div><small>현재 미결 / 누적 미결</small>
        <b className={blocks.length ? 'prodWarn' : ''}>{data.orders.filter(o => o.status === 'unresolved').length} / {blocks.length}건</b>
        <small>시간 결측 {fixture.missing}건</small></div>
    </div>
    <details>
      <summary>설비별 대기·점유 시간</summary>
      <table><thead><tr><th>자원</th><th>대기</th><th>점유</th><th>주기</th><th>결측</th></tr></thead>
        <tbody>{rows.map(([label, m]) => <tr key={label}><th>{label}</th><td>{time(m.wait)}</td>
          <td>{time(m.lease)}</td><td>{time(m.cycle)}</td><td>{m.missing}</td></tr>)}</tbody></table>
      <small>평균 초 · 원장 대기는 대기열 진입부터 배정까지, 점유는 배정부터 반납·종결까지입니다. 주기는 모의 준비 시작부터 복귀 확인까지입니다. 결측과 진행 중 구간은 평균에서 제외합니다.</small>
    </details>
    {!!blocks.length && <div className="prodBlocks">
      <button className="prodWarn" aria-expanded={expanded} onClick={() => expand(!expanded)}>
        미결 이력 {blocks.length}건 · 최초 차단 찾기 {expanded ? '−' : '+'}</button>
      {expanded && blocks.slice().reverse().map(({ event, first }) =>
        <button key={event.cursor} onClick={() => {
          const row = document.getElementById('prod-event-' + first.cursor)
          row?.focus()
          row?.scrollIntoView({ block: 'center' })
        }}>{event.code} · {event.step}공정 · {reasons[event.reason] ?? event.reason} → 최초 차단 #{first.cursor}</button>)}
    </div>}
  </section>
}

import type { EventRow } from '../../contracts/operations'

export const labels = {
  intent: '준비',
  sent: '전송',
  accepted: '응답',
  verified: '출력 확인',
  session: '연결',
  fault: '장애',
  review: '조치',
}
export const stages = { open: '신규', ack: '처리 중', resolved: '처리 완료' }
export function EventBadge({ row }: { row: EventRow }) {
  return (
    <span className="kind" data-kind={row.state || row.kind}>
      {row.state ? stages[row.state] : labels[row.kind]}
    </span>
  )
}

import { z } from 'zod'

export class ControllerError extends Error {}
export class RenewalAfterStop extends ControllerError {
  readonly stopId: number
  constructor(id: number) {
    super('제어기 HTTP 409 · 해제 #' + id + ' 이후 유지 거절')
    this.stopId = id
  }
}
export class ReadTimeout extends ControllerError {}
export class NotSent extends ControllerError {}

export function failureReason(error: unknown) {
  if (error instanceof ControllerError) return error.message
  if (error instanceof z.ZodError) {
    const path = error.issues[0]?.path.join('.')
    return '제어기 응답 검증 실패' + (path ? ' · ' + path : '')
  }
  return '제어기 통신 또는 응답 해석 실패'
}

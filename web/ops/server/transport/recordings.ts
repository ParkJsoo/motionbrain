import type { IncomingMessage, ServerResponse } from 'node:http'
import type { Archive } from '../domain/recordings.ts'
import { attempt, recordingId } from '../../contracts/recordings.ts'

export function serveRecordings(
  archive: Archive,
  actorFor: (key: string | string[] | undefined) => string | null,
) {
  return async (req: IncomingMessage, res: ServerResponse, path: string) => {
    const send = (status: number, value: unknown) => {
      if (res.destroyed) return
      res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' }).end(JSON.stringify(value))
    }
    const actor = req.headers['sec-fetch-site'] === 'same-origin' && actorFor(req.headers['x-recordings-key'])
    if (!actor) return send(403, { error: '시연 기록 조회 권한이 필요합니다.' })
    const [, , id, resource, view, number, extra] = path.split('/')
    const get = req.method === 'GET'
    try {
      if (get && path === '/recordings') return send(200, await archive.list())
      if (!recordingId.safeParse(id).success || extra !== undefined) return send(404, null)
      if (get && resource === undefined) {
        const result = await archive.detail(id)
        if (!result) return send(404, null)
        if (!res.destroyed)
          res.writeHead(200, { 'Content-Type': 'application/json; charset=utf-8' }).end(result)
        return
      }
      if (
        get &&
        resource === 'frame' &&
        (view === 'external' || view === 'gripper') &&
        /^\d{1,12}$/.test(number ?? '')
      ) {
        const image = await archive.frame(id, view, Number(number))
        if (!image) return send(404, null)
        if (!res.destroyed) res.writeHead(200, { 'Content-Type': 'image/jpeg' }).end(image)
        return
      }
      if (req.method === 'POST' && resource === 'attempts' && view === undefined) {
        if (req.headers['content-type'] !== 'application/json') return send(415, null)
        const length = Number(req.headers['content-length'])
        if (!Number.isSafeInteger(length) || length < 2 || length > 2048) return send(413, null)
        let body = ''
        req.setEncoding('utf8')
        for await (const chunk of req) {
          body += chunk
          if (Buffer.byteLength(body) > 2048) return send(413, null)
        }
        if (actorFor(req.headers['x-recordings-key']) !== actor) return send(403, null)
        let parsed: ReturnType<typeof attempt.safeParse>
        try {
          parsed = attempt.safeParse(JSON.parse(body))
        } catch {
          return send(400, { error: '저장 구간과 결과를 확인하세요.' })
        }
        if (!parsed.success)
          return send(400, { error: '저장 구간은 최대 120초입니다. 시작과 끝을 확인하세요.' })
        const saved = await archive.save(id, parsed.data, actor)
        return saved
          ? send(200, { id: saved })
          : send(409, { error: '구간의 영상, 저장 공간 또는 진행 중인 내보내기를 확인하세요.' })
      }
      return send(404, null)
    } catch {
      return send(503, { error: '시연 저장소를 확인하세요.' })
    }
  }
}

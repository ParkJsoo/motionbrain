// A token belongs to one authenticated socket. Never forward it in a URL or a response.
import { randomUUID } from 'node:crypto'
import { isDeepStrictEqual } from 'node:util'
import { audit, commandPage, decision, identity, login } from './src/simProtocol.ts'

export async function authenticate(base, packet, gatewayKey) {
  const { token } = login.parse(packet)
  const consoleId = randomUUID()
  async function call(path, body, key) {
    const headers = { Authorization: 'Bearer ' + token }
    if (body && path === '/simulation/decisions') headers['X-Simulation-Gateway'] = gatewayKey
    if (body) Object.assign(headers, { 'Content-Type': 'application/json', 'Idempotency-Key': key })
    const response = await fetch(base + path, {
      headers, redirect: 'error', signal: AbortSignal.timeout(body ? 250 : 1100),
      method: body ? 'POST' : 'GET', body: body && JSON.stringify(body),
    })
    if (response.status !== 200 && !(path === '/simulation/decisions' && response.status === 403)) {
      await response.body?.cancel()
      throw Error('권한 확인 실패')
    }
    const data = await response.json()
    if (body && path === '/simulation/decisions' && data.allowed !== (response.status === 200)) throw Error('권한 응답 불일치')
    return data
  }
  const user = identity.parse(await call('/me'))
  const canControl = user.role !== 'viewer'
  return {
    canControl,
    async verify() {
      if (!isDeepStrictEqual(user, identity.parse(await call('/me')))) throw Error('권한 변경')
    },
    async history() {
      return audit.parse({ type: 'audit', user, rows: await call('/simulation/decisions') })
    },
    async commands({ before, review }) {
      let saved = null
      if (review) {
        if (!canControl) throw Error('조회 전용')
        const { target, stage, note } = review
        const result = await call('/simulation/commands/' + target + '/reviews', { stage, note }, randomUUID())
        if (result.stage !== stage) throw Error('처리 확인 실패')
        const [row] = await call('/simulation/commands?target=' + target)
        if (row?.request_key !== target ||
            !row.reviews.some(r => r.stage === stage && r.actor === user.actor && r.note === note)) {
          throw Error('처리 대상 미확인')
        }
        saved = { target, id: row.id, stage }
      }
      const cursor = before === null ? '' : '&before=' + before
      const rows = await call('/simulation/commands?limit=21' + cursor)
      return commandPage.parse({ type: 'commands', before, more: rows.length > 20,
        rows: rows.slice(0, 20), saved })
    },
    async record(key, event) {
      const response = await fetch(base + '/simulation/commands/' + key + '/events', {
        method: 'POST', redirect: 'error', signal: AbortSignal.timeout(250),
        headers: { 'Content-Type': 'application/json', 'X-Simulation-Gateway': gatewayKey },
        body: JSON.stringify(event),
      })
      const result = await response.json()
      if (response.status !== 200 || result.position !== event.position) throw Error('명령 기록 미확인')
    },
    async authorize(action, key) {
      const row = decision.parse(await call('/simulation/decisions', { console_id: consoleId, action }, key))
      if (row.request_key !== key || row.console_id !== consoleId || row.actor !== user.actor ||
          row.actor_role !== user.role || !isDeepStrictEqual(row.action, action) || row.allowed !== canControl) {
        throw Error('권한 변경')
      }
      return row.allowed
    },
  }
}

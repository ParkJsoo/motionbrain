import { z } from 'zod'

const login = z.strictObject({ type: z.literal('login'), token: z.string().regex(/^[a-f0-9]{64}$/) })
const identity = z.strictObject({
  actor: z.string().regex(/^[A-Za-z0-9_-]{1,64}$/),
  role: z.enum(['admin', 'operator', 'viewer']),
})

export async function authenticate(base: string, packet: unknown) {
  const { token } = login.parse(packet)
  async function current() {
    const response = await fetch(base + '/me', {
      headers: { Authorization: 'Bearer ' + token },
      redirect: 'error',
      signal: AbortSignal.timeout(1100),
    })
    if (response.status !== 200) {
      await response.body?.cancel()
      throw Error('권한 확인 실패')
    }
    return identity.parse(await response.json())
  }
  const user = await current()
  return {
    actor: user.actor,
    role: user.role,
    canControl: user.role === 'admin' || user.role === 'operator',
    async verify() {
      const next = await current()
      if (next.actor !== user.actor || next.role !== user.role) throw Error('권한 변경')
    },
  }
}

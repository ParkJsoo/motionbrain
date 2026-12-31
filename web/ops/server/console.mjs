import { mkdirSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { authenticate } from './infrastructure/access.mjs'
import { controller, manualSettings } from './infrastructure/controller.mjs'
import { startPreview } from './infrastructure/preview.mjs'
import { journal } from './infrastructure/journal.mjs'
import { observations } from './application/observations.mjs'
import { operations } from './transport/operations.mjs'
import { controlSocket } from './transport/controlSocket.mjs'

export function localManual(directory, apiPort) {
  const device = controller(manualSettings(directory))
  const data = process.env.OPS_DATA || resolve(import.meta.dirname, '../../../.local/ops')
  mkdirSync(data, { mode: 0o700, recursive: true })
  return manualChannel(
    'http://127.0.0.1:' + apiPort + '/v1',
    device,
    startPreview,
    join(data, 'operations.sqlite'),
  )
}

export function manualChannel(base, controller, preview, path) {
  const login = (packet) => authenticate(base, packet)
  const storage = journal(path)
  const state = observations(controller, storage)
  const ops = operations(login, state, storage)
  return controlSocket(login, preview, ops)
}

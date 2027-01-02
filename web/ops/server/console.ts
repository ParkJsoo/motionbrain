import { recordingArchive } from './infrastructure/recordingArchive.ts'
import type { SessionOptions } from './application/manualSession.ts'
import { vision } from './infrastructure/vision.ts'
import type { Detect } from './domain/ports.ts'
import type { Controller, Preview } from './domain/ports.ts'
import { mkdirSync } from 'node:fs'
import { join, resolve } from 'node:path'
import { authenticate } from './infrastructure/access.ts'
import { controller, manualSettings, outputReader } from './infrastructure/controller.ts'
import { startPreview } from './infrastructure/preview.ts'
import { journal } from './infrastructure/journal.ts'
import { observations } from './application/observations.ts'
import { operations } from './transport/operations.ts'
import { controlSocket } from './transport/controlSocket.ts'

export function localManual(directory: string | undefined, apiPort: number) {
  const settings = manualSettings(directory)
  const device = controller(settings)
  const data = process.env.OPS_DATA || resolve(import.meta.dirname, '../../../.local/ops')
  mkdirSync(data, { mode: 0o700, recursive: true })
  return manualChannel(
    'http://127.0.0.1:' + apiPort + '/v1',
    device,
    startPreview,
    join(data, 'operations.sqlite'),
    vision(Number(process.env.OPS_VISION_PORT ?? 18473)),
    { archive: recordingArchive(data), read: outputReader(settings.host, settings.bootId) },
  )
}

export function manualChannel(
  base: string,
  controller: Controller,
  preview: Preview,
  path: string,
  detect?: Detect,
  recordings?: SessionOptions['recordings'],
) {
  const login = (packet: unknown) => authenticate(base, packet)
  const storage = journal(path)
  const state = observations(controller, storage)
  const ops = operations(login, state, storage, !!recordings)
  return controlSocket(login, preview, ops, detect, recordings)
}

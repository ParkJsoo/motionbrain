import { Worker } from 'node:worker_threads'
import type { Archive } from '../domain/recordings.ts'
import type { Attempt, FrameIndex } from '../../contracts/recordings.ts'

export type ArchiveRead =
  | { type: 'list' }
  | { type: 'detail'; id: string }
  | { type: 'jpeg'; id: string; view: FrameIndex['view']; sequence: number }
  | { type: 'save'; id: string; attempt: Attempt; actor: string }

export function recordingArchive(directory: string): Archive {
  const worker = new Worker(new URL('./recordingWorker.ts', import.meta.url), { workerData: directory })
  const pending = new Map<number, { bytes: number; done(result: unknown): void; fail(): void }>()
  const faults = new Map<string, string>()
  let serial = 0
  let queued = 0
  let unavailable = false
  let closing = false
  function fail() {
    unavailable = true
    const operations = [...pending.values()]
    pending.clear()
    queued = 0
    for (const operation of operations) operation.fail()
  }
  worker.on('error', fail)
  worker.on('exit', fail)
  worker.on('message', ({ key, result, error }) => {
    const operation = pending.get(key)
    if (!operation) return
    pending.delete(key)
    queued -= operation.bytes
    if (error) operation.fail()
    else operation.done(result)
  })
  function ask<T>(message: ArchiveRead): Promise<T> {
    if (unavailable || closing || pending.size >= 1024) return Promise.reject(Error('시연 저장소 확인 필요'))
    return new Promise((resolve, reject) => {
      const key = ++serial
      pending.set(key, {
        bytes: 0,
        done: (value) => resolve(value as T),
        fail: () => reject(Error('시연 저장소 확인 필요')),
      })
      worker.postMessage({ key, message })
    })
  }
  return {
    write(message) {
      const bytes = message.type === 'frame' ? message.frame.jpeg.byteLength : 0
      if (unavailable || closing || pending.size >= (bytes ? 512 : 1024) || queued + bytes > 24 * 1024 ** 2)
        return false
      const key = ++serial
      queued += bytes
      const id = message.type === 'start' ? message.recording.id : message.id
      if (message.type === 'start') faults.clear()
      pending.set(key, {
        bytes,
        done(result) {
          if (result === 'low-space') faults.set(id, '시연 저장 공간 부족')
        },
        fail: () => {
          faults.set(id, '시연 기록 저장 오류')
        },
      })
      worker.postMessage({ key, message })
      return true
    },
    list: () => ask({ type: 'list' }),
    detail: (id) => ask({ type: 'detail', id }),
    fault: (id) => (unavailable ? '시연 기록 저장소 오류' : faults.get(id)),
    frame: (id, view, sequence) => ask({ type: 'jpeg', id, view, sequence }),
    save: (id, attempt, actor) => ask({ type: 'save', id, attempt, actor }),
    close() {
      if (closing) return
      closing = true
      worker.postMessage({ message: { type: 'close' } })
    },
  }
}

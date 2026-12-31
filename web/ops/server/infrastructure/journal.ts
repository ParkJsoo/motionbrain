import type { Journal } from '../domain/ports.ts'
import { Worker } from 'node:worker_threads'

export function journal(path: string): Journal {
  const worker = new Worker(new URL('./journalWorker.ts', import.meta.url), { workerData: path })
  const pending = new Map<
    number,
    { at: number; resolve: (result: unknown) => void; reject: (error: Error) => void }
  >()
  let serial = 0,
    failed = false,
    ready = false,
    closing = false
  function fail() {
    if (!failed) console.error('관제 기록 저장 실패 · 저장 경로와 디스크를 확인하세요.')
    if (failed) return
    failed = true
    for (const { reject } of pending.values()) reject(Error('저장소 오류'))
    pending.clear()
  }
  const watch = setInterval(() => {
    const first = pending.values().next().value
    if (first && performance.now() - first.at > 2500) fail()
  }, 500)
  watch.unref()
  worker.on('error', fail)
  worker.on('exit', () => {
    if (!closing || pending.size) fail()
  })
  worker.on('message', ({ key, result, error, ready: started }) => {
    if (started) ready = true
    else if (error) fail()
    else {
      pending.get(key)?.resolve(result)
      pending.delete(key)
    }
  })
  return {
    get healthy() {
      return ready && !failed && !closing
    },
    run(message) {
      if (pending.size >= 512) fail()
      if (failed || closing) return Promise.reject(Error('저장소 오류'))
      return new Promise((resolve, reject) => {
        const key = ++serial
        pending.set(key, { resolve, reject, at: performance.now() })
        worker.postMessage({ key, message })
      })
    },
    close() {
      if (closing) return
      clearInterval(watch)
      closing = true
      worker.postMessage({ message: { type: 'close' } })
    },
  }
}

import { imageSize } from '../../contracts/detection.ts'
import type { Preview } from '../domain/ports.ts'
import { spawn } from 'node:child_process'
import { createInterface } from 'node:readline'
import { resolve } from 'node:path'
import { z } from 'zod'
import { cameraNames } from '../../contracts/manual.ts'

const failures: Record<string, string> = {
  timeout: '응답 시간 초과',
  camera_boot_binding_changed: '부팅 ID 변경',
  camera_frame_reused_or_regressed: '이전 프레임 반복 또는 역행',
  preview_identity_changed: '장치 또는 촬영 설정 변경',
  preview_frame_stale: '원본 영상 지연',
  preview_sequence_changed: '프레임 순번 불일치',
  gripper_uart_identity_mismatch: 'USB 장치 또는 부팅 ID 불일치',
  gripper_uart_frame_integrity: 'USB 프레임 무결성 오류',
}

const frame = z.strictObject({
  size: imageSize.optional().catch(undefined),
  sequence: z.int().nonnegative(),
  sourceMs: z.int().positive(),
  ingressMs: z.int().nonnegative(),
  view: z.enum(['external', 'gripper']),
  jpeg: z.string().max(800000).base64(),
})

export const startPreview: Preview = (onFrame, onFailure) => {
  const config = process.env.OPS_CAMERAS
  if (!config) {
    onFailure('영상 설정 누락 · OPS_CAMERAS 경로를 확인하세요.')
    return
  }
  const child = spawn(
    process.env.OPS_PYTHON || 'python3',
    ['-B', 'web/ops/manual_preview.py', resolve(config)],
    {
      cwd: resolve(import.meta.dirname, '../../../..'),
      stdio: ['ignore', 'pipe', 'ignore'],
      env: { PATH: process.env.PATH, HOME: process.env.HOME, LANG: process.env.LANG },
    },
  )
  child.on('error', () => onFailure('영상 프로세스 실행 실패 · Python 환경을 확인하세요.'))
  child.on('close', () => onFailure('영상 프로세스 종료 · 설정과 카메라 점유를 확인하세요.'))
  const lines = createInterface({ input: child.stdout })
  lines.on('line', (line) => {
    try {
      const data = JSON.parse(line)
      if (data.failure) {
        const view = z.enum(['external', 'gripper']).parse(data.view)
        const cause = failures[data.failure] ?? '연결 또는 프레임 검증 실패'
        return onFailure(cameraNames[view] + ' · ' + cause)
      }
      onFrame(frame.parse(data))
    } catch {
      onFailure('카메라 데이터 형식 오류')
    }
  })
  return () => {
    child.kill('SIGTERM')
    const timer = setTimeout(() => child.kill('SIGKILL'), 5000)
    child.once('close', () => clearTimeout(timer))
    timer.unref()
  }
}

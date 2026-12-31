// Driven by services.vision.console_contract with a synthetic ONNX graph and JPEG.
import assert from 'node:assert/strict'
import { buffer } from 'node:stream/consumers'
import { vision } from '../server/infrastructure/vision.ts'

const [port, width, expected] = process.argv.slice(2)
const bytes = await buffer(process.stdin)
const state = await vision(Number(port))(
  'contract-1',
  {
    bytes,
    size: width === '640' ? [640, 480] : [1920, 1080],
    deadline: performance.now() + 5000,
    sourceMs: Date.now(),
    sequence: 1,
  },
  AbortSignal.timeout(5000),
)
if (expected === 'invalid') {
  assert.equal(state.status, 'invalid')
} else {
  assert.equal(state.status, 'ready')
  assert.equal(state.result.boxes.length, Number(expected))
  assert.equal(state.result.controlEligible, false)
}

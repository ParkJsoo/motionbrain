import assert from 'node:assert/strict'
import { readdirSync, readFileSync } from 'node:fs'
import { dirname, join, relative, resolve } from 'node:path'
import { test } from 'node:test'
import ts from 'typescript'

const root = resolve(import.meta.dirname, '..')
const paths = ['src', 'contracts', 'server'].flatMap((folder) =>
  readdirSync(join(root, folder), { recursive: true, encoding: 'utf8' }).map((path) => join(folder, path)),
)

test('계약과 서버 도메인, 화면의 의존 방향을 지킨다', () => {
  for (const file of paths.filter((path) => /\.(tsx?|mjs)$/.test(path))) {
    const source = readFileSync(join(root, file), 'utf8')
    const [area, layer] = file.split('/')
    for (const { fileName: specifier } of ts.preProcessFile(source, true, true).importedFiles) {
      const message = file + ' → ' + specifier
      if (!specifier.startsWith('.')) {
        if (area === 'contracts' || (area === 'server' && layer === 'domain')) {
          assert.equal(specifier, 'zod', message)
        }
        if (area === 'server' && layer === 'application') {
          assert.ok(!['node:http', 'node:sqlite', 'ws', 'node:child_process'].includes(specifier), message)
        }
        continue
      }
      const path = relative(root, resolve(root, dirname(file), specifier))
      const [target, targetLayer] = path.split('/')
      assert.ok(target === area || target === 'contracts', message)
      if (target !== area) continue
      if (area === 'server' && ['domain', 'application', 'infrastructure', 'transport'].includes(layer)) {
        const allowed = [layer, 'domain']
        if (layer === 'transport') allowed.push('application')
        assert.ok(allowed.includes(targetLayer), message)
      }
      if (area === 'src' && layer !== 'app' && layer !== 'main.tsx') {
        assert.ok(!['app', 'pages'].includes(targetLayer), message)
        if (layer === 'shared') assert.equal(targetLayer, 'shared', message)
      }
    }
  }
})

test('디자인 토큰만 색상을 선언하며 모든 변수 참조가 정의돼 있다', () => {
  const tokens = 'src/shared/styles/tokens.css'
  const defined = new Set(
    [...readFileSync(join(root, tokens), 'utf8').matchAll(/(--[\w-]+)\s*:/g)].map((m) => m[1]),
  )
  assert.ok(defined.has('--accent'))
  for (const file of paths.filter((path) => path.startsWith('src/') && /\.(css|tsx)$/.test(path))) {
    if (file === tokens) continue
    const source = readFileSync(join(root, file), 'utf8')
    assert.doesNotMatch(source, /#[a-f\d]{3,8}\b/i, file)
    for (const [, name] of source.matchAll(/var\((--[\w-]+)/g)) {
      assert.ok(defined.has(name), file + ' → ' + name)
    }
  }
})

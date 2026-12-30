import { readFileSync, statSync } from 'node:fs'
import { gateway } from './gateway.mjs'
import { parseSorting } from './src/sortingProtocol.ts'

const path = process.argv[2]
if (process.argv.length !== 3 || !statSync(path).isFile() || statSync(path).size > 12000000) {
  throw Error('분류 평가 report.json 하나를 지정하세요.')
}
const sorting = parseSorting(JSON.parse(readFileSync(path, 'utf8')))
const relay = gateway({ sorting, dist: process.env.SORTING_DIST })
const port = Number(process.env.SORTING_PORT ?? 18485)
relay.server.listen(port, '127.0.0.1', () =>
  console.log('http://127.0.0.1:' + relay.server.address().port + '/#sorting'))

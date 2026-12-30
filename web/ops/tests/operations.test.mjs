import { test } from 'node:test'
import assert from 'node:assert/strict'
import { once } from 'node:events'
import { mkdtemp, rm } from 'node:fs/promises'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { WebSocket } from 'ws'
import { report } from '../src/opsProtocol.ts'
import { journal } from '../operations.mjs'
import { setup, token } from './manualFixture.mjs'

const all = { type: 'query', filter: 'all', text: '', before: 0, since: 0, until: 0 }

async function subscribe(t, data) {
  const ws = new WebSocket('ws' + data.origin.slice(4) + '/operations', { origin: data.origin })
  t.after(() => ws.terminate())
  const queue = []
  let notify
  ws.on('message', raw => {
    queue.push(JSON.parse(raw))
    notify?.()
  })
  await once(ws,'open')
  async function exchange(request, accept = packet => packet.type !== 'monitor' && packet.type !== 'metrics') {
    ws.send(JSON.stringify(request))
    while (!queue.some(accept)) await new Promise(resolve => { notify = resolve })
    return queue.splice(queue.findIndex(accept), 1)[0]
  }
  const first = await exchange({ type: 'login', token }, packet => packet.type === 'monitor' && packet.storage &&
    (packet.health.sample || packet.health.issue))
  return { ws, first, exchange }
}

test('조회자는 상태와 장애만 보고 조작권과 처리 권한을 얻지 못한다', { timeout: 8000 }, async t => {
  const data = await setup(t)
  data.role = 'viewer'
  data.bootId = 'c'.repeat(32)
  const { ws, first, exchange } = await subscribe(t, data)
  assert.equal(first.role,'viewer')
  assert.equal(first.health.operator,null)
  assert.match(first.health.issue,/부팅/)
  const { result } = await exchange({ ...all, filter:'active' })
  assert.equal(result.items.length,1)
  assert.equal((await exchange({ type:'review', id:result.items[0].id, state:'ack', note:'점검' })).type,'error')
  const closed = once(ws,'close')
  ws.send(JSON.stringify({ type:'arm' }))
  await closed
  assert.deepEqual(data.calls,[])
})

test('장애 접수와 처리 완료는 순서대로 한 번만 기록하고 재시작 후에도 조회한다', { timeout: 8000 }, async t => {
  const dir = await mkdtemp(join(tmpdir(),'ops-'))
  t.after(() => rm(dir,{ recursive:true, force:true }))
  const path = join(dir,'events.sqlite')
  const db = journal(path)
  const at = Date.now()
  for (let n=0; n<42; n++)
    await db.run({ type:'append', event:{ at, kind:'session', actor:'operator', action:'연결', detail:String(n) } })
  const id = await db.run({ type:'append', event:{ at, kind:'fault', actor:'operator', action:'카메라', detail:'외부 지연' } })
  db.close()
  const data = await setup(t,{ path })
  const { first, exchange } = await subscribe(t,data)
  assert.equal(first.health.sample.reading.off,true)
  const page = (await exchange(all)).result
  assert.equal(page.more,true)
  assert.equal((await exchange({ ...all, before:page.items.at(-1).id })).result.items.length,3)
  assert.equal((await exchange({ ...all, text:'외부', since:at, until:at })).result.items[0].id,id)
  const review = state => exchange({ type:'review', id, state, ...(state==='ack'?{}:{ note:'배선 확인' }) }).then(r=>r.result.conflict)
  assert.equal(report.safeParse({type:'review',id,state:'resolved',note:'  '}).success,false)
  const pending = (await exchange({...all,filter:'open'})).result.items
  assert.equal(pending[0].assignee,null)
  assert.equal(await review('resolved'),true)
  assert.equal(await review('ack'),false)
  assert.equal(await review('ack'),true)
  const assigned = (await exchange({...all,filter:'ack',text:'local'})).result.items
  assert.equal(assigned[0].assignee,'local')
  assert.ok(assigned[0].assignedAt>=at)
  assert.equal((await exchange({...all,filter:'open'})).result.items.length,0)
  assert.equal(await review('resolved'),false)
  const detail = (await exchange({ type:'inspect',id })).result
  assert.equal(detail.event.state,'resolved')
  assert.deepEqual(detail.related.map(r=>r.actor),['local','local'])
  assert.equal((await exchange({ ...all,filter:'active' })).result.items.length,0)
  assert.deepEqual(data.calls,[])
})

test('실제 전송 경로의 요청과 응답을 연결하고 장치 토큰이나 영상 키를 기록하지 않는다', { timeout: 8000 }, async t => {
  const data=await setup(t)
  const { exchange }=await subscribe(t,data)
  const ws=new WebSocket(data.url,{origin:data.origin})
  t.after(()=>ws.terminate())
  await once(ws,'open')
  ws.send(JSON.stringify({type:'login',token}))
  const [initial]=await once(ws,'message')
  const { mediaKey }=JSON.parse(initial)
  ws.send(JSON.stringify({type:'stop'}))
  for (;;) {
    const [frame]=await once(ws,'message')
    if (JSON.parse(frame).phase==='idle') break
  }
  const rows=(await exchange({ ...all,filter:'commands' })).result.items
  assert.deepEqual(rows.map(r=>r.kind),['verified','accepted','sent'])
  assert.equal(rows[1].request,rows[2].request)
  assert.ok(rows[1].request && Number.isInteger(rows[1].duration))
  assert.ok(rows.every(r=>r.actor==='local' && r.session===rows[0].session))
  assert.equal(rows[0].context.sample.reading.off,true)
  for (const secret of [mediaKey,token,'fixture-device-key']) assert.ok(!JSON.stringify(rows).includes(secret))
  assert.deepEqual(data.calls.map(p=>p.cmd),['stop'])
})

test('상태 조회 실패가 계속되면 장애를 종결할 수 없다', { timeout: 8000 }, async t => {
  const data = await setup(t)
  data.bootId = 'f'.repeat(32)
  const { exchange } = await subscribe(t, data)
  const { id } = (await exchange({ ...all, filter:'active' })).result.items[0]
  const review = state => exchange({ type:'review', id, state, note:'부팅 확인' })
  assert.equal((await review('ack')).result.conflict, false)
  assert.equal((await review('resolved')).result.blocked, true)
  assert.equal((await exchange({ type:'inspect', id })).result.event.state,'ack')
})

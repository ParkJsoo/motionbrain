import { useEffect, useRef, useState } from 'react'
import { Factory, FileUp, History, Pause, Play, RotateCcw, Timer } from 'lucide-react'
import { labels, phases, owners, readCell, targets, type Point, type Trace } from './cell'
import { loss, normal } from './cellExamples'
import { cellTimes } from './productionMetrics'
import './cell.css'

const colors = ['#57d4ff', '#ffba65']
const seconds = (ms: number) => (ms / 1000).toFixed(3)
const pivot = (angle: number) => 'rotate(' + angle * 180 / Math.PI + ')'

function Workcell({ point }: { point: Point }) {
  const i = phases.indexOf(point.phase)
  const owner = owners[i]
  const blocked = point.phase === 'held'
  const status = !owner ? '사용 가능' : owner === 'arm_b' ? 'B 사용 중' : blocked ? 'A 점유 유지' : 'A 사용 중'
  const accent = blocked ? '#ff948b' : owner ? colors[owner === 'arm_a' ? 0 : 1] : '#6ce0b8'
  return <>
    <div className="panelTitle"><h3><Factory size={18}/>검사 작업장</h3><small>베이스 방향도 · 점선은 목표</small></div>
    <svg className="cellMap" viewBox="0 0 620 300" role="img" aria-label={'공용 설비 · ' + status}>
      <defs><pattern id="cellGrid" width="22" height="22" patternUnits="userSpaceOnUse">
        <path d="M22 0H0V22" fill="none" stroke="#1c2a39" strokeWidth="1"/>
      </pattern></defs>
      <rect width="620" height="300" fill="url(#cellGrid)"/>
      <g transform="translate(310 28)">
        <rect x="-69" width="138" height="64" rx="9" fill="#14212d" stroke={accent}/>
        <text y="23" fontSize="14" fill="#b6c8db">공용 검사 설비</text>
        <text y="47" fontWeight="650" fontSize="18" fill={accent}>{status}</text>
      </g>
      {point.angles.map((q, k) => {
        const color = point.age[k] > 120 ? '#ff948b' : colors[k]
        const sign = k ? -1 : 1
        return <g key={k} transform={'translate(' + (k ? 482 : 138) + ' 214)'}>
          <path d={'M0 0 V-160 A160 160 0 0 ' + (k ? 0 : 1) + ' ' + (sign * 108) + ' -118Z'}
            fill={color} fillOpacity=".07" stroke={color} strokeOpacity=".24"/>
          <g transform={pivot(targets[i][k])} stroke={color}>
            <path d="M0 0V-168" strokeDasharray="5 5"/>
            <circle cy="-168" r="5" fill="#0c1721"/>
          </g>
          <g transform={pivot(q)} stroke={color} fill="#15283a">
            <rect x="-11" y="-90" width="22" height="90" rx="10"/>
            <rect x="-8" y="-132" width="16" height="72" rx="7"/>
            <circle cy="-69" r="13"/><circle cy="-69" r="5" fill={color}/>
            <path d="M-7 -131H7L12 -145V-154H7V-143H-7V-154H-12V-145Z"/>
            <circle cy="-126" r="7"/>
          </g>
          <circle r="30" fill={color} fillOpacity=".13"/>
          <circle r="21" fill="#101e2b" stroke={color} strokeWidth="3"/>
          <text y="7" fill={color} fontWeight="700" fontSize="21">{k ? 'B' : 'A'}</text>
          <text y="60" fill="#c7d7e6" fontSize="16">고정 팔 {k ? 'B' : 'A'}</text>
        </g>
      })}
    </svg>
    <div className="cellReadings">{point.angles.map((v, k) =>
      <div key={k}>
        <small>팔 {k ? 'B' : 'A'} · {point.age[k] > 120 ? '마지막 관측' : '베이스 관측각'}</small>
        <strong style={{ color: colors[k] }}>{v.toFixed(3)} rad</strong>
        <small>목표 {targets[i][k].toFixed(2)} rad</small>
        <small className={point.age[k] > 120 ? 'fail' : ''}>{seconds(point.at)} s 표본 · 시차 {point.age[k]} ms</small>
      </div>)}</div>
  </>
}

function Timeline({ trace }: { trace: Trace }) {
  const { points } = trace
  const times = cellTimes(trace)
  const end = points.at(-1)!.at
  const [at, set] = useState(trace === normal ? points.find(p => p.phase === 'return_a')!.at : end)
  const [running, play] = useState(false)
  const [rate, speed] = useState(.5)
  const point = points.filter(p => p.at <= at).at(-1)!
  const stages = points.filter((p, i) => points[i - 1]?.phase !== p.phase)
  useEffect(() => {
    if (!running) return
    let last = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      const delta = (now - last) * rate
      last = now
      set(t => Math.min(end, t + delta))
    }, 20)
    return () => clearInterval(timer)
  }, [running, rate, end])
  useEffect(() => { if (at === end) play(false) }, [at, end])
  function seek(t: number) { play(false); set(t) }
  const held = point.phase === 'held'
  const owner = owners[phases.indexOf(point.phase)]
  return <div className="workspace cellLayout">
    <section>
      <Workcell point={point}/>
      <div className="transport">
        <button className="icon" aria-label="처음으로" onClick={() => seek(points[0].at)}><RotateCcw size={17}/></button>
        <button className="icon" aria-label={running ? '일시정지' : '재생'} onClick={() => {
          if (at === end) set(points[0].at)
          play(!running)
        }}>{running ? <Pause size={18}/> : <Play size={18}/>}</button>
        <input aria-label="모의 시각" type="range" min={points[0].at} max={end} value={Math.floor(at)}
          onChange={e => seek(+e.target.value)}/>
        <b className="timer">{seconds(at)}<span> / {seconds(end)}</span> s</b>
        <select aria-label="재생 속도" value={rate} onChange={e => speed(+e.target.value)}>
          {[.25, .5, 1].map(s => <option key={s} value={s}>{s}×</option>)}
        </select>
      </div>
    </section>
    <section className="cellLog">
      <div className="panelTitle"><h3><History size={17}/>공정 이력</h3><small>모의 시각</small></div>
      <div className="cellSteps">{stages.map(p =>
        <button key={p.phase} aria-current={point.phase === p.phase ? 'step' : undefined}
          onClick={() => seek(p.at)} data-phase={p.phase}>
          <time>{seconds(p.at)} s</time>{labels[p.phase]}
        </button>)}</div>
      <div className="cellDetail" role="status">
        <h3 className={held ? 'fail' : ''}><Timer size={17}/>{labels[point.phase]}</h3>
        <p>{held ? 'A의 관측이 120 ms를 넘겼습니다. 복귀를 확인할 수 없어 설비 점유를 유지하고 B의 검사 지시를 보류했습니다.' :
          owner === 'arm_a' ? 'B는 대기 중입니다. A의 복귀 자세가 확인되면 B가 설비를 사용합니다.' :
          owner === 'arm_b' ? 'A가 복귀했습니다. B가 복귀할 때까지 설비 점유를 유지합니다.' :
          point.phase === 'complete' ? '두 팔의 복귀를 확인하고 설비 점유를 해제했습니다.' :
          '두 팔의 자세가 모두 확인되면 다음 공정으로 넘어갑니다.'}</p>
      </div>
      <div className="cellDetail">
        <h3>전체 기록 · 공용 설비</h3>
        <p>{times.waitB === null ? 'A 점유 미종료 · B 대기 미종료' :
          'B 대기 ' + seconds(times.waitB) + '초 · A 점유 ' + seconds(times.useA!) + '초 · B 점유 ' + seconds(times.useB!) + '초'}</p>
        <p>두 팔의 준비가 끝나면 함께 요청합니다. 모의 시각 기준입니다.</p>
      </div>
    </section>
  </div>
}

export function ArmCell() {
  const [{ trace, revision }, show] = useState({ trace: normal, revision: 0 })
  const [error, warn] = useState(false)
  const file = useRef<HTMLInputElement>(null)
  const ticket = useRef(0)
  function select(value: Trace) { warn(false); show({ trace: value, revision: ++ticket.current }) }
  async function load(input: File) {
    const current = ++ticket.current
    try {
      if (input.size > 1000000) throw Error()
      const report = readCell(JSON.parse(await input.text()))
      if (ticket.current === current) select(report)
    } catch { if (ticket.current === current) warn(true) }
  }
  const example = trace === normal || trace === loss
  return <div className="cell">
    <div className="intro">
      <div><div className="eyebrow">Gazebo · ROS 2 <span> / </span> {example ? '대표 관측 요약' : trace.name}</div>
        <h2>고정 팔 작업장</h2></div>
      <div className="cellTools">
        {[normal, loss].map(item => <button className="outline" key={item.name} aria-pressed={item === trace}
          onClick={() => select(item)}>{item.name}</button>)}
        <button className="outline" onClick={() => file.current?.click()}><FileUp size={15}/>기록 열기</button>
        <input hidden type="file" ref={file} accept=".json" onChange={e => {
          const chosen = e.target.files?.[0]
          e.target.value = ''
          if (chosen) void load(chosen)
        }}/>
      </div>
    </div>
    {error && <p role="alert" className="fail">기록을 읽지 못했습니다. 기존 화면을 유지합니다. report.json과 실행 버전을 확인하세요.</p>}
    <Timeline key={revision} trace={trace}/>
    <small>모의 설비 사용권과 베이스 회전 방향을 표시합니다. 팔 길이와 작업 반경은 도식이며 접촉·파지 판정은 포함하지 않습니다.</small>
  </div>
}

import { useEffect, useRef, useState } from 'react'
import { Boxes, FileUp, ScanEye } from 'lucide-react'
import { outcomes, parseSorting, stepNames, type Report, type Trial } from './sortingProtocol'
import './sorting.css'

const methods = { rule: '규칙 기준', fixed: '고정 정책' }
type Method = keyof typeof methods
const reason: Record<string, string> = {
  aligned: '두 영상의 분홍 영역이 기준 안에 있습니다.',
  near_uncertain: '집게 영상의 크기·위치 조건을 충족하지 못했습니다.',
  side_uncertain: '외부 영상의 크기·위치 조건을 충족하지 못했습니다.',
  side_single_upright_prism_required: '외부 영상에서 직립 기둥 하나를 확인하지 못했습니다.',
}

function Decision({ trial }: { trial: Trial }) {
  const item = trial.decisions.find(d => d.action !== 'gripper/close') ?? trial.decisions[1]
  const detail = item?.detail ?? item?.reason
  return <div className="sortDetails">
    <div><small>닫기 판단</small><b>{trial.executed ? '실행' : '미실행'}</b>
      <p>{detail ? (Object.hasOwn(reason, detail) ? reason[detail] : detail) : '입력 근거 부족'}</p></div>
    <div><small>사후 판정</small><b>{outcomes[trial.outcome]}</b>
      <p>{trial.executed && trial.metrics ? '연속 보유 ' + trial.metrics.longestObservedHoldSeconds.toFixed(3) +
        '초 · 최대 상승 ' + (1000*trial.metrics.maximumBottomRiseMeters).toFixed(1) + ' mm' : '분류 성능 평가 불가'}</p></div>
  </div>
}

function Comparison({ report }: { report: Report }) {
  const [seed, choose] = useState(0)
  const [method, select] = useState<Method>('rule')
  const [step, seek] = useState(4)
  const item = report.cases[seed]
  const row = report.rows[seed]
  const trial = row.results[method]!
  const index = Math.min(step, trial.frames.length-1)
  const frame = trial.frames[index]
  const arm = item.arm === 'arm_a' ? '팔 A' : '팔 B'
  return <>
    {!report.valid && <p className="fail" role="alert">불완전한 평가입니다. 표본 누락 또는 입력 불일치로 방법 간 성능 비교를 보류합니다.</p>}
    <div className="sortStats">
      {(['rule','fixed'] as const).map(m => {
        if (m === 'fixed' && !report.policy) return null
        const group = report.rows.map(r => r.results[m]!)
        const count = (o: Trial['outcome']) => group.filter(t => t.outcome === o).length
        return <button key={m} aria-pressed={method === m} onClick={() => { select(m); seek(4) }}>
          <b>{methods[m]}</b>
          <strong>{report.valid ? count('sorted') + ' / ' + group.length : '보류'} <small>분류 완료</small></strong>
          <small>실행 {group.filter(t => t.executed).length} · 보류 {count('held')} · 충돌 {group.filter(t => t.collisions.length).length} · 판정 불가 {count('unknown')}</small>
        </button>
      })}
    </div>
    <div className="sortLayout">
      <section className="sortCases">
        <div className="panelTitle"><h3><Boxes size={17}/>시험 배치</h3><small>시드 · 담당 팔</small></div>
        {report.cases.map((c,i) => {
          const result = report.rows[i].results[method]!
          return <button key={c.seed} aria-pressed={i === seed} onClick={() => { choose(i); seek(4) }}>
            <span>{c.seed}　{c.arm === 'arm_a' ? 'A' : 'B'}</span>
            <span data-result={result.outcome}>{outcomes[result.outcome]}</span>
          </button>
        })}
      </section>
      <section className="sortViewer">
        <div className="panelTitle"><h3><ScanEye size={18}/>{item.seed} · {arm} → {item.destination === 'west' ? '서쪽' : '동쪽'} 분류함</h3>
          <small>{!row.comparable ? '입력 대조 불가' : report.policy ? '입력 해시 일치' : '규칙 단독'}{item.occluded && (item.occluded === 'side' ? ' · 외부 가림' : ' · 집게 가림')}</small>
        </div>
        {frame && <>
          <div className="sortImages">
            {(['cell','side','near'] as const).map(name => {
              const label = { cell: '작업장', side: '외부 카메라', near: '집게 카메라' }[name]
              return <figure key={name}><img src={'data:image/jpeg;base64,'+frame[name]} alt={label}/>
                <figcaption>{label}</figcaption></figure>
            })}
          </div>
          <div className="sortStages">
            {trial.frames.map((f,i) => <button key={f.stage} aria-current={i===index ? 'step' : undefined}
              onClick={() => seek(i)}>{stepNames[i]}</button>)}
          </div>
          <div className="sortSample">
            <span>모의 {frame.at.toFixed(3)}초</span>
            <span>물체 하단 {(frame.bottom*1000).toFixed(1)} mm</span>
            <span>접촉　{[...new Set(frame.contacts.map(name => name.includes('opposing_jaw') ? '오른턱' :
              name.includes('jaw') ? '왼턱' : name === 'supply' ? '공급대' : name === 'west' ? '서쪽 함' : name === 'east' ? '동쪽 함' : name))].join(' · ') || '없음'}</span>
            {frame.errorMm != null && <span>평면 오차 {frame.errorMm.toFixed(3)} mm</span>}
          </div>
        </>}
        <Decision trial={trial}/>
      </section>
    </div>
    <small>{report.engine} · 장면 {report.scene.slice(0,12)}{report.policy && ' · 정책 '+report.policy.slice(0,12)} · 단계별 축소 영상입니다. 물체 위치와 접촉은 사후 평가에만 사용합니다.</small>
  </>
}

export function Sorting({ preload }: { preload: boolean }) {
  const file = useRef<HTMLInputElement>(null)
  const ticket = useRef(0)
  const [report, show] = useState<{data: Report, revision: number}>()
  const [error, warn] = useState(false)
  async function read(get: () => Promise<string>) {
    const current = ++ticket.current
    try {
      const parsed = parseSorting(JSON.parse(await get()))
      if (current === ticket.current) { show({data: parsed, revision: current}); warn(false) }
    } catch { if (current === ticket.current) warn(true) }
  }
  useEffect(() => {
    if (preload) void read(async () => {
      const res = await fetch('/sorting-report', { headers: { 'X-Ops-Read': 'sorting' } })
      if (!res.ok) throw Error()
      return res.text()
    })
    return () => { ticket.current++ }
  }, [preload])
  return <div className="sortView">
    <div className="intro">
      <div><div className="eyebrow">고정 팔 작업장 · 시뮬레이션</div><h2>집기와 분류 평가</h2></div>
      <button className="outline" onClick={() => file.current?.click()}><FileUp size={16}/>평가 기록 열기</button>
      <input type="file" hidden ref={file} accept=".json" onChange={e => {
        const selected = e.target.files?.[0]
        e.target.value = ''
        if (selected) void read(() => selected.size <= 12000000 ? selected.text() : Promise.reject())
      }}/>
    </div>
    {error && <p className="fail" role="alert">기록을 읽지 못했습니다. 분류 평가 report.json의 크기와 입력·판정 근거를 확인하세요.</p>}
    {report ? <Comparison key={report.revision} report={report.data}/> :
      <section className="copy"><h3>분류 평가 기록을 선택하세요</h3>
        <p>규칙 기준과 고정 정책이 같은 영상으로 내린 닫기 판단을 비교합니다. 선택한 파일은 브라우저에서만 읽습니다.</p>
        <code>python -m tools.arm_cell.evaluate_sorting .local/sort-rule</code>
      </section>}
  </div>
}

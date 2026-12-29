import { useRef, useState } from 'react'
import { Activity, Bell, Camera, Check, FileUp, LockKeyhole, TriangleAlert } from 'lucide-react'
import { limit, maxBytes, parseObservations, reasons, type Observation } from './observations'
import { deficit } from './record'
import './monitor.css'

function ms(value: number) {
  return new Intl.NumberFormat('ko', { maximumFractionDigits: 2 }).format(value) + ' ms'
}

function Pair({ pair }: { pair: Observation }) {
  const [failed, setFailed] = useState(false)
  const box = pair.detection?.box
  if (failed) return <p role="alert" className="notice">영상을 읽을 수 없어 두 프레임과 검출 표시를 숨겼습니다.</p>
  return <div className="cameras">
    {(['side', 'near'] as const).map(key => {
      const frame = pair[key]
      const name = key === 'side' ? '외부 카메라' : '집게 위 카메라'
      return <section key={key}>
        <div className="panelTitle"><h3><Camera size={17}/>{name}</h3><small title={frame.frameId}>{frame.frameId.slice(0, 13)}</small></div>
        <div className="cameraFrame">
          <div>
            <img src={frame.image} alt={name + ' 저장 프레임'} onError={() => setFailed(true)}/>
            {key === 'side' && box && <span className="detection" aria-label="검출 영역" style={{
              left: box[0]*100+'%', top: box[1]*100+'%', width: box[2]*100+'%', height: box[3]*100+'%',
            }}/>}
          </div>
        </div>
        <div className="bounds">촬영 시각 범위 <b>{ms(frame.earliestMs)} ~ {ms(frame.latestMs)}</b></div>
      </section>
    })}
  </div>
}

export function Monitor() {
  const [pairs, setPairs] = useState<Observation[]>([])
  const [index, setIndex] = useState(0)
  const [seen, setSeen] = useState<number[]>([])
  const [error, setError] = useState('')
  const [loading, setLoading] = useState(false)
  const input = useRef<HTMLInputElement>(null)
  const current = pairs[index]
  const events = pairs.length ? pairs.flatMap((p, i) => {
    const labels = reasons(p)
    return labels.length ? [{ i, name: labels.join(' · '), detail: '관측 ' + (i+1) + ' · 검사 ' + ms(p.checkedMs) }] : []
  }) : [{ i: 0, name: '후퇴 종료각 미달', detail: '5회차 · 종료 결정각이 기준보다 ' + deficit + '° 낮음' }]

  async function load(file?: File) {
    setSeen([])
    setIndex(0)
    setPairs([])
    setError('')
    if (!file) return
    setLoading(true)
    try {
      if (file.size > maxBytes) throw Error('12 MiB 이하의 기록을 선택하세요.')
      setPairs(parseObservations(JSON.parse(await file.text())))
    } catch (err) {
      setError(err instanceof SyntaxError ? 'JSON 형식을 확인하세요.' :
        err instanceof Error ? err.message : '기록을 읽을 수 없습니다.')
    } finally { setLoading(false) }
  }

  return <div className="monitor">
    <div className="intro">
      <div>
        <div className="eyebrow">5축 로봇팔 · 저장 기록</div>
        <h2>{current ? '구동 전 관측' : '전체 팔 개발 시험 · 5회차'}</h2>
      </div>
      <div className="import">
        {current && <button className="outline" onClick={() => load()}>기록 닫기</button>}
        <input ref={input} hidden type="file" accept=".json,application/json" onChange={e => {
          const file = e.target.files?.[0]
          e.target.value = ''
          if (file) void load(file)
        }}/>
        <button className="outline" disabled={loading} onClick={() => input.current?.click()}>
          <FileUp size={16}/>관측 불러오기
        </button>
      </div>
    </div>
    {loading ? <p role="status">기록 확인 중…</p> : error ? <>
      <p role="alert" className="notice">{error}</p>
      <button className="outline" onClick={() => load()}>공개 기록으로 돌아가기</button>
    </> : <>
      <section className="metrics">
        <div><small>작업 상태</small><strong className={current ? 'hold' : 'fail'}>
          {current ? (reasons(current).length ? '구동 보류' : '관측 전용') : '종료 · 실패'}</strong></div>
        <div><small>조작권</small><strong><LockKeyhole size={16}/>없음</strong></div>
        <div><small>{current ? '검사 당시 경과' : '영상 배속'}</small><strong>{current ? ms(current.ageMs) : '4×'}</strong></div>
        <div><small>미확인 알림</small><strong>{events.length - seen.length}건</strong></div>
      </section>
      {current ? <>
        <div className="pairPicker" role="group" aria-label="관측 선택">
          {pairs.map((p, i) => <button className="outline" key={i} aria-pressed={i === index} onClick={() => setIndex(i)}>
            관측 {i+1} · {ms(p.checkedMs)}
          </button>)}
        </div>
        <Pair key={current.side.frameId} pair={current}/>
        <p>첫 검사 기준 상대 시각 · 두 영상의 시각 차이 상한 {ms(current.skewMs)} · 경과 및 시차 한도 {limit} ms
          {!current.detection && ' · 검출 영역 미표시'}</p>
      </> : <section>
        <div className="panelTitle"><h3><Camera size={18}/>외부 카메라 · 집게 위 카메라</h3><small>편집본</small></div>
        <PublicViews/>
      </section>}
      <section className="alerts">
        <div className="panelTitle"><h3><Bell size={18}/>작업 알림</h3><small>이 화면에서만 확인 처리</small></div>
        {!events.length && <p>등록된 알림이 없습니다. 실물 실행 가능 여부는 판단하지 않습니다.</p>}
        {events.map(({ i, name, detail }) => <div className="event" key={i}>
          <TriangleAlert size={18}/>
          <div><b>{name}</b><small>{detail}</small></div>
          {current ? <button className="link" onClick={() => setIndex(i)}>관측 {i+1} 보기</button> :
            <a className="link" href="#incidents">근거 보기</a>}
          <button className="outline" disabled={seen.includes(i)} onClick={() => setSeen(prev => [...prev, i])}>
            {seen.includes(i) ? <><Check size={15}/>확인함</> : '알림 확인'}
          </button>
        </div>)}
      </section>
    </>}
  </div>
}

function PublicViews() {
  const [visible, setVisible] = useState(true)
  const [error, setError] = useState(false)
  return <>
    {error ? <p className="notice">공개 영상을 불러올 수 없습니다.</p> :
      visible && <img className="paired" src="./motionbrain-preview.gif" alt="왼쪽은 외부 카메라, 오른쪽은 집게 위 카메라의 4배속 기록" onError={() => setError(true)}/>}
    <div className="bounds">
      <small>편집본에는 촬영 원시각이 없어 시차와 검출 위치를 표시하지 않습니다.</small>
      {!error && <button className="link" onClick={() => setVisible(!visible)}><Activity size={15}/>{visible ? '영상 숨기기' : '영상 보기'}</button>}
    </div>
  </>
}

import { PanelHeader } from '../shared/ui/controls'
import { Cpu, Camera, Database, Activity } from 'lucide-react'
import { stamp } from '../shared/time'
import { current } from '../entities/observation'
import type { Monitor } from '../../contracts/operations'
import { joints, cameraLimitMs, cameraNames } from '../../contracts/manual'

export function Devices({ data }: { data: Monitor | null }) {
  const sample = current(data)
  const health = data?.health
  const read = sample?.reading
  return (
    <section className="devicePanel">
      <PanelHeader icon={<Cpu />} title="장치 상태">
        <small>{sample ? stamp(sample.at) + ' 기준' : '현재값 미확인'}</small>
      </PanelHeader>
      <div className="hardware">
        <div>
          <Cpu />
          <b>ESP32 제어기</b>
          <span className={read ? 'ok' : health?.issue ? 'fail' : ''}>
            {read?.state || health?.issue || '확인 대기'}
          </span>
        </div>
        <div>
          <Activity />
          <b>M4 각도 센서</b>
          <span>{read?.angle == null ? '미확인' : read.angle.toFixed(2) + '°'}</span>
        </div>
        {(['external', 'gripper'] as const).map((key) => {
          const frame = health?.cameras[key]
          const age = frame && data ? data.now - frame.at : null
          const fresh = age != null && age >= 0 && age < cameraLimitMs
          return (
            <div key={key}>
              <Camera />
              <b>{cameraNames[key]}</b>
              <span className={fresh ? 'ok' : frame ? 'fail' : ''}>
                {frame
                  ? (fresh ? '수신 ' : '지연 ') + '#' + frame.sequence + ' · ' + age + ' ms'
                  : health?.videoFault
                    ? '영상 중단'
                    : data
                      ? '수신 안 함'
                      : '미확인'}
              </span>
            </div>
          )
        })}
        <div>
          <Database />
          <b>운영 기록</b>
          <span className={data?.storage ? 'ok' : data ? 'fail' : ''}>
            {data ? (data.storage ? '저장 가능' : '저장 불가') : '미확인'}
          </span>
        </div>
      </div>
      {health?.videoFault && <p className="fail">{health.videoFault}</p>}
      <div className="axes">
        {joints.map(({ name }, i) => {
          const pwm = read?.pwm[i]
          return (
            <div key={name}>
              <small>
                M{i + 1} {name}
              </small>
              <b>{pwm ?? '—'}</b>
              <i style={{ width: (Math.abs(pwm || 0) / 255) * 100 + '%' }} />
            </div>
          )
        })}
      </div>
      <small className="footnote">축별 PWM · −255 ~ 255　/　카메라 시간은 마지막 수신 영상의 경과 시간</small>
    </section>
  )
}

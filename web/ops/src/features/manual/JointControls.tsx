import { Button, Select } from '../../shared/ui/controls'
import type { PointerEvent } from 'react'
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  ChevronsLeftRight,
  ChevronsRightLeft,
  Lightbulb,
} from 'lucide-react'
import { joints } from '../../../contracts/manual'
import type { ManualSession } from './useManualSession'

type Props = Pick<ManualSession, 'view' | 'reading' | 'armed' | 'busy' | 'controls' | 'canLight' | 'setLight'>

export function JointControls({ view, reading, armed, busy, controls, canLight, setLight }: Props) {
  const { press, stick, setStick, speed, setSpeed } = controls
  return (
    <section className="manualControls">
      <div className="manualLight">
        <Lightbulb size={17} aria-hidden="true" data-on={reading?.light === true} />
        <strong>라이트</strong>
        <small>
          <output>
            {view?.phase === 'lighting'
              ? '확인 중'
              : reading?.light == null
                ? '미확인'
                : reading.light
                  ? '켜짐'
                  : '꺼짐'}
          </output>
        </small>
        {[true, false].map((on) => (
          <Button
            key={String(on)}
            variant="outline"
            aria-label={on ? '라이트 켜기' : '라이트 끄기'}
            disabled={!canLight || reading?.light === on}
            onClick={() => setLight(on)}
          >
            {on ? '켜기' : '끄기'}
          </Button>
        ))}
      </div>
      <div className="manualOptions">
        <Select
          label="입력 방식"
          value={stick ? 'stick' : 'buttons'}
          disabled={!view || !!press || (busy && !armed)}
          onChange={(event) => setStick(event.target.value === 'stick')}
        >
          <option value="buttons">방향 버튼</option>
          <option value="stick">조이스틱</option>
        </Select>
        {stick ? (
          <small>중앙에서 원하는 방향으로 미세요. 중립이나 반대 방향에서 멈춥니다.</small>
        ) : (
          <label>
            출력 설정
            <input
              type="range"
              min="1"
              max="100"
              value={speed}
              disabled={!view || !!press}
              onChange={(event) => setSpeed(Number(event.target.value))}
            />
            <b>{speed}%</b>
          </label>
        )}
      </div>
      {joints.map(({ joint, name, labels }, index) => (
        <JointRow
          key={joint}
          name={name}
          labels={labels}
          index={index}
          armed={armed}
          controls={controls}
          pwm={reading?.pwm[index]}
        />
      ))}
      <p>
        한 축씩 누르는 동안만 구동 · 전체 정지 Esc
        <br />
        5축 OFF 후 기계 정지와 장면 안정은 현장에서 확인하세요.
      </p>
    </section>
  )
}

function JointRow({
  name,
  labels,
  index,
  pwm,
  armed,
  controls,
}: Pick<Props, 'armed' | 'controls'> & {
  name: string
  labels: string[]
  index: number
  pwm?: number
}) {
  const { press, stick, speed, start, up, slide, beginSlide, beginPress, releaseKey } = controls
  const axis = index + 1
  const selected = press?.axis === axis
  const disabled = !selected && (!armed || !!press)
  const icons =
    axis === 1
      ? [ChevronsLeftRight, ChevronsRightLeft]
      : axis === 5
        ? [ArrowLeft, ArrowRight]
        : [ArrowUp, ArrowDown]
  const pointerEvents = {
    onPointerMove: (e: PointerEvent<HTMLButtonElement>) => {
      if (!(e.buttons & 1)) {
        if (e.currentTarget.hasPointerCapture(e.pointerId)) e.currentTarget.releasePointerCapture(e.pointerId)
        up(e.pointerId)
      } else if (stick) slide(e, axis)
    },
    onContextMenu: (e: React.MouseEvent) => e.preventDefault(),
    onPointerUp: (e: PointerEvent) => up(e.pointerId),
    onPointerCancel: (e: PointerEvent) => up(e.pointerId),
    onLostPointerCapture: (e: PointerEvent) => up(e.pointerId),
  }
  return (
    <div className="manualJoint">
      <div>
        <small>M{axis}</small>
        <b>{name}</b>
      </div>
      {stick ? (
        <button
          type="button"
          className="manualStick"
          disabled={disabled}
          aria-label={name + ' 조이스틱'}
          {...pointerEvents}
          onPointerDown={(event) => beginSlide(event, axis)}
        >
          <span>{labels[0]}</span>
          <span>{labels[1]}</span>
          <b style={{ left: 50 + (selected ? (press.side ? 1 : -1) * press.percent * 0.4 : 0) + '%' }}>
            {selected ? press.percent : 0}%
          </b>
        </button>
      ) : (
        labels.map((label, side) => {
          const Icon = icons[side]
          return (
            <button
              type="button"
              className="manualDirection"
              key={label}
              disabled={disabled || (selected && press.side !== side)}
              aria-label={name + ' ' + label}
              aria-pressed={selected && press.side === side}
              {...pointerEvents}
              onPointerDown={(event) => beginPress(event, axis, side)}
              onKeyDown={(event) => {
                if (event.key === ' ' || event.key === 'Enter') {
                  event.preventDefault()
                  if (!event.repeat) start(axis, side, event.key, speed)
                }
              }}
              onKeyUp={(event) => up(event.key)}
              onBlur={releaseKey}
            >
              <Icon size={18} />
              {label}
            </button>
          )
        })
      )}
      <div>
        <small>PWM</small>
        <b>{pwm ?? '—'}</b>
      </div>
    </div>
  )
}

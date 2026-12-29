// docs/whole-arm-cycle.md 및 공개 MP4의 자막 전환 프레임(15fps).
// 편집본 내 위치이며 센서 시각이나 모터 출력 시간으로 사용할 수 없다.
export const stages = [
  { name: '준비', frame: 0, detail: '사람이 물체와 팔의 시작 자세를 준비했습니다.' },
  { name: '접근', frame: 24, detail: '시연과 같은 배치에서 어깨 목표를 219.63°로 정했습니다.' },
  { name: '집기', frame: 120, detail: '집게를 닫았습니다. 접촉과 파지력은 직접 측정하지 않았습니다.' },
  { name: '들기', frame: 176, detail: '물체 하단이 영상에서 166px 올라갔습니다. 목표는 226.25px였습니다.' },
  { name: '내려놓기', frame: 280, detail: '물체 하단이 처음 탁상 높이로 돌아왔습니다. 하중이 옮겨 간 시점은 알 수 없습니다.' },
  { name: '해제', frame: 328, detail: '턱 사이 간격이 32.81px 늘었고 양쪽 턱이 물체 윤곽을 벗어났습니다.' },
  { name: '후퇴', frame: 376, detail: '후퇴 종료를 결정한 각도가 기준에 미달했습니다. 마지막 영상 이후 3초간 안정성은 미확인입니다.' },
].map(({ frame, ...rest }) => ({ ...rest, at: frame / 15 }))

export const duration = 532 / 15
export const retreat = stages[stages.length - 1]
export const decision = 214.98
export const finalAngle = 215.33
export const minimum = 216.65
export const deficit = (minimum - decision).toFixed(2)
export const trials = [
  { id: 5, started: true, result: '실패', reason: '후퇴 종료각 미달' },
  { id: 4, started: false, result: '미시작', reason: '구동 전 정책이 정지 선택' },
  { id: 3, started: true, result: '중단', reason: '집게 열기 시작 후 드라이버 오류' },
  { id: 2, started: false, result: '미시작', reason: '구동 전 정책이 정지 선택' },
  { id: 1, started: true, result: '중단', reason: '하강 후 제어기 상태 변화' },
]

export function stageAt(time: number) {
  // 브라우저의 초 단위 반올림만 보정한다.
  return stages.filter(s => time + 0.000001 >= s.at).at(-1) ?? stages[0]
}

export function timestamp(seconds: number) {
  return '00:' + seconds.toFixed(1).padStart(4, '0')
}

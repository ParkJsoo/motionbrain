# 빌드와 운영

[English](OPERATIONS.en.md) · [README](README.md) · [핀맵](PIN_MAP.md)

이 문서는 저장소의 일반 재현 절차다. 장치별 주소·자격 증명·관절 보정값은 각 설치 환경에서 설정한다. 빌드·테스트 통과는 펌웨어 업로드나 모터 구동을 뜻하지 않는다.

## 수동 버튼의 시작·유지·정지

버튼을 누르면 UI가 `GET /manual_leases`에서 해당 축의 부팅 ID와 세대 번호를 읽고 시작 요청에 넣는다. 제어기가 시작을 승인하면 UI는 같은 조작의 `leaseId`와 증가하는 `leaseSeq`로 유지를 요청한다. 버튼을 떼면 UI는 시작 응답을 기다리지 않고 STOP을 보낸다. 제어기가 STOP을 처리하거나 마지막으로 승인한 요청에서 750ms가 지나면 해당 조작은 끝난다. 이후 도착한 유지 요청은 출력을 다시 켤 수 없다. 버튼을 뗀 시점과 제어기에 STOP이 도착한 시점 사이에는 통신 지연이 있다.

펌웨어를 갱신한 뒤에는 제어 페이지를 새로 고친다. 직접 사용하는 클라이언트도 시작과 유지를 명시해야 한다. STOP은 조작 ID 없이 보낼 수 있다. 조이스틱을 중립으로 옮기거나 방향을 뒤집으면 해당 축이 정지한다. 다시 움직이려면 손을 떼고 새로 드래그한다.

## 전체 팔 모델 동작 시험

`pio run -e esp32dev_whole_arm_policy`는 접근·파지·들기·내리기·해제·후퇴 순서로 한 번 실행할 수 있는 별도 펌웨어를 빌드한다. 모델과 두 카메라 판정은 호스트에서 실행한다. 이 프로필은 어깨와 집게에 시연에서 관측한 PWM 절댓값 70을 상한으로 적용한다. `GET /whole_arm_action`으로 현재 단계·실험 ID·순번·실패 사유를 읽을 수 있다.

각 단계는 새 관측에서 같은 동작을 선택할 때만 유지한다. 장치는 유지 요청 만료(750ms), 단계 시간·어깨 각도 한도 및 센서 상태를 검사한다. 정상 STOP과 오류에 의한 OFF는 출력 원장에 구분해서 남긴다. 평가할 때는 각 단계의 모델 선택, 실제 출력과 OFF, 해제 이후 물체 자세를 함께 확인한다.

하강이 끝나면 호스트는 해제 전에 `lower_correction`을 한 번 선택할 수 있다. 장치는 START 한 건으로 M4 하강 시연의 PWM 파형을 재생한다. 첫 출력부터 0까지 목표 시간은 554ms이며, 드라이버 기록은 10건이고 최대 PWM 절댓값은 50이다. 장치는 마지막에 스스로 멈추며, 예정된 출력이 15ms 지연되면 시험을 중단한다. 독립 타이머는 5ms마다 기한을 점검한다. 호스트는 출력 원장과 정지 후 두 카메라 영상을 확인한 뒤 해제를 판단한다. 모의 출력 검증 이후 실물 3회차에서도 보정 출력과 정지를 확인했다. 5회차에서는 일반 하강만으로 물체가 영상의 탁상 기준에 돌아와 보정을 생략했다. [단계별 실물 결과와 종료 판정](docs/whole-arm-cycle.md)

## M3 팔꿈치 정지 기한

제어기는 명령 시작부터 5축 정지 처리까지의 경과 시간으로 종료를 판정한다. 아래 시각은 모두 제어기 시계 기준이다. 첫 0은 M3 드라이버에 처음으로 0을 쓴 시각이다. 각 행은 별도의 개발 시험 1건이다.

| 날짜 | 프로필과 모터 전원 | 종료 기한 | 첫 0 | 종료 시각 | 결과 |
| --- | --- | ---: | ---: | ---: | --- |
| 2026-12-13 | `dual_view_timer_v1` · 연결 | 550ms | 551ms | 552ms | 시간 초과 |
| 2026-12-13 | 같은 프로필의 단축 시험 · 연결 | 540ms | 541ms | 548ms | 시간 초과 |
| 2026-12-15 | `m3_stop_window_v1` · 물리적 분리 | 550ms | 540ms | 544ms | 정상 종료 |

모터 전원 분리 전용 [시험 빌드](platformio.ini)는 540ms부터 M3를 차단하고 550ms까지 전체 정지를 확인한다. 마지막 시험에서는 543ms에 5축 모두 0을 기록했고, 종료 후 3초 동안 추가 출력 기록이 없었다. 모터 전원과 펌웨어가 달라 통전 시 개선 폭을 추정할 수 없다. 전기적 차단과 실제 관절 정지는 독립적으로 측정하지 않았다.

`python3 -m unittest tests.test_m3_stop_window`로 [가상 시계의 경계 조건](tests/test_m3_stop_window.py)을 검사한다. 이 검사는 장치에 연결하지 않는다.

### M3 하강 중 출력 확인이 누락된 경우

연속 접근에서 출력 상승 10단계 중 마지막 단계가 누락되면 `outcome_unknown`과 `outputOff: true`가 함께 남을 수 있다. 이때 제어기는 `active: true`를 유지한다. 먼저 모터 전원 케이블을 분리하고, 재시작 전에 같은 부팅에서 마지막 명령과 출력 기록, 두 번의 대기 상태 및 5축 정지 근거를 보존한다. 현장 전원 분리와 소프트웨어 정지는 각각 확인한다.

[원장 관리 도구](tools/manage_action_journal.py)의 `inspect-m3`는 이 경우의 정비 기록을 읽기 전용으로 대조한다. `--before`와 `--before-sha256`으로 보존한 증거와 그 해시를 지정한다. 승인된 정비 후에는 `--after-controller-url`과 `--output-dir`을 함께 지정해 새 부팅의 전용 프로필, 명령 0건, 초기 5축 정지 상태를 검증한다. 검사를 통과해도 미결 이력과 구동 차단이 유지된다. 원장을 삭제하거나 재시작만으로 미결 명령을 해결된 것으로 처리하지 않는다.

### M3 단발 출력 계측

전용 빌드 `esp32dev_m3_output_measurement`는 새 부팅에서 M3 하강 한 건만 허용한다. 목표는 +178/255이며 1,100ms에 M3를 차단하고 1,200ms까지 5축 정지를 확인한다. [가상 시계 시험](tests/test_m3_output_native.py)에서는 출력 갱신이 늦어져 최고 +160에 그치거나 차단이 1ms 늦어져도 미결로 남는다. 드라이버 기록만으로 단자 전압이나 이동을 알 수 없다.

별도 빌드 `esp32dev_m3_return_measurement`는 같은 시간 한도에서 M3 상승 한 건만 받는다. 목표는 −178/255다. 호스트는 [직전 하강의 취소와 5축 출력 차단](learning/m3_return_review.py)을 확인하고, 새 부팅에서 열린 빈 집게의 [상승 시작 자세](learning/m3_return_vision.py)를 검사한다. 외부 영상에서 집게 끝이나 표식이 시작 중앙값·제출 직전·직전 관측 중 한 기준에서라도 가로 또는 세로로 2px 이상 변하면 취소를 요청한다. 고정점으로 보정한 세로 변화도 검사한다. 영상 수신과 출력 차단 사이에도 이동할 수 있어 2px는 이동 한도가 아니다. 종료 후 영상은 이전 높이와 비교하는 데만 사용하며 자동 재시도는 없다.

독립 수집용 `esp32dev_m3_sample_measurement`는 다른 시작 자세에서 하강 한 건만 받는다. 목표 +178/255, M3 차단 1,100ms, 5축 출력 차단 확인 기한 1,200ms를 유지한다. 호스트는 앞선 하강·상승의 취소 및 정지 근거와 새 부팅을 대조하고 [두 카메라의 시작 자세와 구동 중 변화](learning/m3_sample_vision.py)를 검사한다. 기존 미결과 일반 구동 잠금은 유지한다. 취소·추적 실패·판정 불가는 정상 완료 표본에서 분리한다. 전원 연결 후 IDLE에서 기준을 잡는 옵션은 첫 4쌍으로 고정점의 중앙값과 전완 표식 간격의 시작 허용 범위를 정한다. 간격의 중앙값만 가장 가까운 정수 픽셀로 반올림한다. 첫 영상의 고정점 무늬를 유지하고 별도 4쌍으로 같은 자세인지 확인한다. ARM 전 촬영 실패는 원본 기록과 같은 부팅의 명령 0건, 초기 출력 기록, 원장 불변을 대조한 뒤 새 승인이 있어야 다시 진입할 수 있다. 빌드·모의 시험과 저장된 정지 영상 재생을 거쳐 감독 하강 1건을 실행했다.

현재 구도에서 단발 하강을 수집할 때는 `sampleCurrentView`를 사용한다. 전원 연결 후 첫 IDLE 원본의 배경과 고정점 무늬, 첫 4쌍의 집게·표식 위치를 고정한다. 같은 촬영에서 새 IDLE 4쌍과 ARM 이후 새 4쌍을 각각 확인한다. 시작점은 기존 턱·끝 표식 위치와 현재 기준 양쪽에서 각각 1px 이내여야 한다. 첫 4장에서는 고정점으로 지정한 픽셀이 검출된 노란 표식 안에 있어야 한다. 첫 4쌍의 좌표별 중앙값으로 구한 턱과 끝 표식의 간격은 축별로 기준과 1px 이내여야 한다. 이 검사는 촬영 전에 카메라나 고정점이 이동했는지 판별하지 못한다. 두 표식으로 과거 대비 배율·회전·화면 모서리 이동을 추정하지 않으며 원본 좌표를 그대로 쓴다. 구동 중에는 첫 장 대비 배경 모서리 변위 0.5px 이상, 원본에서 턱·표식의 4px 이상 역전 또는 추적 실패 시 취소한다. 이 모드에서는 과거 영상 파일을 읽지 않으며 `sampleRegistration`을 함께 지정할 수 없다. 시작 전 전완 표식 간격은 각 프레임의 녹색 표식 영역에만 σ 1px 가우시안 필터를 적용해 검사한다. 원본 간격도 기록하고 두 값의 차이와 각 묶음 내 변동 폭이 모두 2px 미만이어야 한다. 구동 중 변위와 취소 여부는 원본에서 판정한다.

`sampleCurrentView`는 제출 후 [검은 턱의 양쪽 모서리와 노란 하트](learning/m3_sample_marker.py)를 함께 추적한다. 영상 속 검은 턱의 왼쪽 끝에서 표식 중심까지의 거리는 같은 하강 영상 36쌍에서 32.03~42.84px로 바뀌었다. 이 구간에는 기존 36px 상한 대신 턱의 투영 폭에 대한 거리 비율과 표식 중심에서 끝면·아래 변까지의 거리를 검사한다. 표식의 모양과 동일한 윤곽 안에 있는지도 확인한다. 경계에서 한 픽셀만 벗어난 경우에는 그 픽셀이 추정한 모서리와 겹치고 윤곽에 인접하며 표식 중심부에 속하지 않아야 한다. 시작할 때 기존 검사와 새 추적기가 같은 표식 중심을 읽어야 한다. 시작 자세와 이전 영상 정합 경로의 36px 상한은 유지한다. 기준 개발에 사용한 36쌍을 다시 읽어 표식 36개를 확인했다. 한 동작의 영상으로, 독립적인 구동 시험이나 전체 제어 검사 통과를 의미하지 않는다.

현재 구도의 고정점은 원본 노란 성분과 그 안에서 3×3 십자형 열기 연산으로 가는 돌출부를 제거한 성분의 가로 중심을 함께 기록한다. 첫 IDLE 4쌍의 열기 처리 후 중앙값과 각 영상의 처리 후 중심 차이는 0.5px 이하여야 한다. 원본과 처리 후 중심 차이는 0.5px 미만이어야 한다. 구동 중에는 원본 중심을 제출 직전 원본과도 비교해 0.5px 이상 달라지면 취소한다. 수직 위치와 무늬, 배경 검사도 유지한다. 이전 하강 36쌍을 재생하면 31쌍이 영상 검사를 통과하고 마지막 5쌍은 배경 변화로 중단된다. 실제 취소 기록은 유지한다.

같은 구도에서 화면 배율과 회전이 조금 달라졌다면 수집기의 `sampleRegistration` 옵션으로 이전 외부 정지 영상 4장과 새 IDLE 첫 장을 맞춘다. 팔의 가동부·집게 위 카메라·물체·고정점 영역은 변환 추정에서 제외한다. 네 추정값이 일치해야 하며 배율 차이 0.5%, 회전 0.15°, 모서리 변위 6px가 상한이다. 보정은 처음 한 번 정한 뒤 고정한다. 이후 배경이 첫 장 대비 모서리에서 0.5px 이상 이동하면 중단한다. 원본과 보정 영상 중 어느 한쪽에서라도 추적 실패나 4px 이상 역전이 감지되면 구동을 취소한다. 두 좌표계 모두 하강을 확인해야 하강 표본으로 분류한다. 기존 영상은 실시간 제어 관측 수에 포함하지 않는다.

[감독 계측](learning/m3_trial.py)은 같은 제어기의 정비 전후 증거와 초기 정지 이력을 대조하고 원래 명령의 미결 상태를 보존한다. 일반 자율 실행과 학습은 계속 차단한다. 열린 빈 집게와 전체 이동 여유를 현장에서 확인한 뒤 외부 영상의 집게 끝과 고정 표식, 근접 영상의 개구를 함께 추적한다. 위치 변화는 정지 전후의 영상 픽셀 단위로 비교한다. 추적이 끊기거나 역방향 이동을 감지하면 취소를 요청하고 다시 보내지 않는다.

[고정 표식 검사](learning/m3_visual_measurement.py)는 시작 구도의 절대 범위를 유지한다. 구동 중에는 제출 직전 영상의 고정 영역을 주변 ±9px와 대조한다. 원위치의 정규화 상관계수가 0.99 이상이고 차순위와의 차이가 0.01 이상이어야 한다. 노란색 중심의 가로 좌표가 절대 경계를 넘으면 제출 직전과의 차이가 0.5px 미만인 경우만 허용한다. 영상 정합 좌표와 색상 중심은 각각 기록한다. 수직 위치, 가림, 시작 대비 변위와 영상 기한도 확인한다.

감독 하강 개발 시험 1건에서 드라이버는 980ms에 +178에 도달했다. 기존 고정점 검사로 취소해 994ms에 5축 출력이 0이 됐다. 종료 약 125초 후의 영상 8쌍에서 집게 끝은 시작 4쌍에 비해 오른쪽 33px, 아래 66px 이동했다. 당시 변경한 검사는 저장 영상에서만 검증했다. 1,100ms 자동 차단과 관성 이동량은 이 시험으로 검증할 수 없다.

구동 중 표식이나 영상 시각 검사에 실패하면 첫 실패 원인과 두 프레임 ID를 고정하고 취소를 요청한다. 카메라와 저장 경로가 정상인 동안 원본 기록을 이어 간다. 정지 확인 뒤에는 새 영상 4쌍을 최대 6초 이내에 기다리며, 실패 이후 자료는 사후 분석에만 쓴다. 표식이 다시 보여도 구동을 재개하거나 정상 완료로 변경하지 않는다. 이 경로는 모의 카메라와 실물 취소 1건으로 확인했다.

`sampleCurrentView`로 열린 빈 집게를 하강시킨 1건은 추적 실패로 취소됐다. 드라이버는 시작 후 948ms에 +178에 도달했고 1,069ms에 5축 출력이 모두 0이 됐다. 턱 끝과 노란 표식 중심 사이의 영상상 거리가 35.96px에서 36.46px로 늘어 36px 상한을 넘었다. 출력 차단 확인 500ms 이후에 촬영된 5쌍을 사후 분석한 결과, 턱 끝의 중앙값은 시작 4쌍보다 오른쪽 58px, 아래 95px 이동했다. 이때 배경 모서리 이동 추정치도 0.52~0.60px로 촬영 중 허용 범위를 벗어났다. 정상 완료와 학습에 사용할 수 있는 표본은 0/1건이다. 이 결과로 자동 차단 시점이나 출력 차단 후 이동량을 확정할 수 없다.

### 양안 자율 접근의 출력과 기한

일반 양안 자율 접근은 다섯 축 양방향에 [감독 수집과 같은 계획 기준](learning/attended_collection_profile.py)을 적용한다. 출력은 255 기준 60~100%로 정하고 보통 70~100%를 우선한다. 명령 기한은 1,000~1,500ms다. 출력은 서서히 올라가며 목표 도달·취소·안전 정지로 일찍 꺼질 수 있다. 기한을 채우려고 정지를 늦추지 않는다. 실제 출력과 이동은 드라이버 기록과 동작 전후 관측으로 따로 확인한다.

| 대상 | [실행 전 검사](learning/autonomous_output.py) |
| --- | --- |
| M1 집게, M2 손목, M3 팔꿈치, M5 회전 | 방향에 맞는 부호와 PWM 절댓값 153~255를 요구한다. 집게 닫기는 복귀 경로가 검증될 때까지 차단한다. |
| M4 어깨 | 기존 각도 제어의 `percent` 75~100을 유지한다. `motorDefaultSpeed × percent / 100`에서 소수점을 버린 계획 PWM이 153 이상이어야 한다. 기본 속도 100에서는 100%도 PWM 100이다. |

`python3 tools/run_dual_view_policy.py --plan plan.json`으로 장치에 연결하지 않고 `autonomousOutput.directions`의 등록 여부·계획 PWM·기한·위반 사유를 확인한다. 등록된 명령 하나라도 기준을 벗어나면 종료 코드 1과 빈 `commissioned` 목록을 반환하고 `--execute`도 촬영 전에 중단한다. 과거 개발용 펄스는 관측과 재생에 남긴다. 실행기가 출력을 올리거나 다른 방향으로 대체하지 않는다. `responsePolicy`의 예측은 해당 명령에만 적용한다. 명령을 바꾸면 같은 조건의 반응 근거가 필요하다.

M4 계획에는 `command`와 나란히 정수 `motorDefaultSpeed`를 기록한다. `responsePolicy`를 쓰면 모델의 같은 방향에도 동일한 값을 기록한다. 양방향 속도가 같아야 한다. M4가 등록된 계획은 첫 동작 전과 M4 명령 전송 전에 기본 속도와 `/actions`의 `shoulderSpeedBinding: true`를 확인한다. 제어기는 `auto-m4-DDD-<32자리 16진수>` ID의 세 자리 속도를 명령 수락 직전에 다시 확인한다. 기본 속도를 자동 변경하지 않는다. 별도 계측·수동 준비·과거 고정 시연은 각자의 제한을 유지한다.

[일반 타이머 가상 시계 시험](tests/test_bounded_service_native.py)에서 제어 루프를 1ms마다 실행했다. M1·M2·M3·M5 양방향 8건은 1,200ms 명령에서 851ms에 PWM 절댓값 178에 도달했다. M3에 +255를 1,000ms 요청한 별도 1건은 최고 +200이었다. 드라이버의 출력 증가와 차단을 비교한 시험으로, 실물 이동량과 파지 성능은 확인하지 않았다.

### 양안 모델의 연속 접근 시험

`pio run -e esp32dev_dual_view_sequence`로 빌드한다. [양안 실행기](tools/run_dual_view_policy.py) 계획에서 `controllerProfile`을 `dual_view_sequence_v1`로 선택하고 `responsePolicy`를 지정한다. `poseAwareCandidates`와 `asyncActionLookup`은 모두 `true`로 둔다. 이 버전의 팔꿈치 하강은 PWM +95, 550ms 전용이어서 일반 자율 접근 기준과 양립하지 않는다. 해당 방향이 등록된 계획은 차단하며 다른 프로필로 자동 전환하지 않는다. 기존 시험은 540ms에 출력을 차단하도록 예약하며 정상 완료에는 상승 출력 10건과 550ms 이내의 5축 정지 기록이 필요하다.

수동 시작 자세 조정용 손목 상승은 별도의 선택 기능이다. 제어기가 `wristSetupWindow: true`를 보고할 때만 해당 부팅에 묶인 준비 명령을 한 번 사용할 수 있다. PWM +120의 출력을 790ms에 차단하도록 예약하고, 정상 완료에는 상승 출력 12건과 800ms 이내의 5축 정지 기록이 필요하다. 모델은 이 준비 명령을 자동으로 선택하지 않는다. 가상 시계로만 검증했으며 실제 손목 위치와 이동 여유는 별도로 확인해야 한다.

같은 부팅에서 명령 ID를 최대 32개 보존한다. 같은 ID와 내용은 기록만 반환한다. 다음 명령을 받기 전에 5축 출력이 모두 꺼졌는지 확인한다. 기한 초과나 결과 불명은 해당 부팅의 후속 동작을 막는다. 실패한 명령은 자동 재전송하지 않는다. 집게 닫기는 계속 차단한다. [가상 시계 시험](tests/test_dual_view_sequence.py)으로 검증한 범위이며 통전 상태에서 전기적 차단과 관절 정지는 확인하지 않았다.

2026-12-16 통전 개발 회차 1건에서 모델이 팔꿈치 하강을 세 번 선택했다. 기존 펌웨어에서 2건은 541ms와 540ms에 완료됐고, 세 번째는 M3 첫 0이 540ms, 5축 정지 기록이 555ms, 종료가 556ms로 기한을 넘겼다. 집게 닫기와 들기는 실행하지 않았다. 이후 시리얼·Wi-Fi·HTTP 처리 직전에도 M3 차단 시점이 지났는지 검사하도록 변경했다. 가상 시계에서는 차단 시점 직후 15ms의 통신 지연을 넣어 검증했다. 실제 지연 원인과 변경 후 통전 성능은 미확인이다. 통신 처리 도중 차단 시점이 지나면 전체 정지 처리가 여전히 늦어질 수 있다.

일반 양안 타이머에서 펄스 기한에 이미 대기 중인 제어 명령이나 수동 개입은 `cancelled/operator_override`, 구동 허용 해제는 `cancelled/state_changed`로 기록한다. 취소된 경우에도 실제 종료 시각과 기한 초과량을 남긴다. 조명 명령만 대기하면 기존 판정을 유지한다. 이 변경은 가상 시계에서 검증했으며 위 실물 기록은 변경 전 결과다.

### 선택 기능인 M4 이동 기록

`pio run -e esp32dev_m4_motion_trace`로 양안 연속 동작에 계측을 추가한다. 기본 빌드와 일반 양안 빌드에서는 꺼져 있다. 기존 출력 제한, 보정 및 종료 기한을 유지한다. 가장 최근에 수락한 M4 명령 한 건을 RAM에 보관한다. 기존 센서 값을 사용하며 마지막 PWM 0 쓰기 후 600ms 이상 지난 첫 표본까지 관측한다. 명령 종료나 후속 동작을 지연시키지 않는다.

기록이 끝나고 출력이 꺼진 `IDLE` 상태에서 `GET /m4_motion_trace?bootId=<bootId>&commandId=<commandId>&offset=0`으로 조회한다. 한 번에 최대 32개 표본을 반환한다. 받은 개수만큼 `offset`을 늘려 `count`에 도달하면 마친다. 각 페이지의 부팅 ID·명령 ID·`ordinal`을 `/actions` 기록과 대조한다. 시간은 `startedAtMs` 기준 경과 ms다.

- `pulses`는 보정 구간을 포함한 [첫 비영점 PWM 쓰기, 첫 0 쓰기, 기한 감시기가 차단했는지]다. 실제 전류 차단 및 기계적 정지 시각은 실물에서 별도로 측정해야 한다.
- `points`는 [센서 폴링 시작, 제어 루프에서 기록한 시각, 각도(°), 직전 1구간 속도(°/s), 직전 4구간 속도(°/s)]다. 조회 시 표본 시각 차이로 계산한다. 구간이 10~30ms를 벗어나거나 4구간 합이 60~100ms를 벗어나면 해당 속도는 `null`이다. 차단 전 속도에는 차단 전에 관측까지 끝난 표본만 쓴다.
- `complete`는 관측의 완전성을 나타낸다. 동작 성공과 기한 준수는 기존 명령 기록에서 판정한다. 출력 구간 누락, 센서 이상, 30ms 초과 공백, 시간 오류, 저장 한도 초과, 관측 중 다른 동작의 출력이 있으면 분석에서 제외한다. [가상 시계 검증](tests/test_bounded_shoulder_native.py)만 수행했으며 실물 지연과 관성 예측 성능은 미검증이다.

## 목적별 시작점

| 하려는 일 | 안내 |
| --- | --- |
| 장치 없이 검사·펌웨어 빌드 | [빌드](#빌드) |
| 가상 팔·저장 평가·모델 지표 확인 | [다섯 도구 실행](docs/robot-visualization.md) |
| 단발 원본 재처리·구도별 학습·고정 후 평가 | [반복 실험 파이프라인](docs/experiment-pipeline.md) |
| 두 카메라·부품 윤곽·관측점·실측 M4 실시간 표시 | [읽기 전용 Rerun](docs/live-observation.md) |
| 실제 동작의 수집·재생·학습 | [수동 수집](docs/manual-data-collection.md) · [감독 수집](docs/supervised-action-collection.md) |
| 호스트·Pi 소스와 서비스 적용 | [소스 동기화](#소스-동기화와-장치-적용) · [Pi 서비스 설정](#pi-서비스-설정) |
| 치수·촬영 기준·M4 근사 기준점 확인 | [실물 보정](docs/arm-calibration.md) |

실물 실행은 각 수집기의 범위·저널·중단 절차를 따른다. [유한 출력 프로파일](docs/finite-output-profile.md)은 별도 `esp32dev_m2_finite_trial` 빌드의 기능이며 기본 빌드에서 비활성이다. [무명령 반복성](docs/stationary-repeatability.md)과 실측 조건을 함께 확인한다. 소프트웨어 검사·출력 완료·학습 자료 적격은 각각 별도 결과다.

[M4 장치 목표 가드](docs/m4-device-goal-guard.md)는 기본 비활성이며, 전용 `esp32dev_m4_goal_guard` 빌드에서 HTTP·센서·main loop·드라이버 hard OFF와 별도 호스트 실행 정책을 연결한다. 운전 중 HTTP는 지연되므로 즉시 STOP 채널로 간주하지 않는다. v3는 목표각을 명시하는 UP 전용 개발 정책을 추가하며, 기존 v1/v2와 구분한다. 소프트웨어 검증은 실제 배포·물리 정지거리·모델 기반 전체 완주의 검증과 다르다.

## 빌드

ESP32는 PlatformIO를 사용한다. 호스트 테스트에는 Python, NumPy, Pillow, OpenCV와 Node.js(CI: Python 3.12·Node.js 22)가 필요하다. 네이티브 C++ 검사에는 C++ 컴파일러가 필요하며, 없으면 해당 검사는 건너뛴다. 아래 명령은 저장소 루트에서 실행한다. `<...>` 자리표시자는 각 환경의 실제 값으로 바꾼다.

```sh
python3 -m venv .local/venv
.local/venv/bin/python -m pip install numpy Pillow opencv-python-headless
.local/venv/bin/python -m unittest discover -s tests
pio run
pio run -d firmware/esp32cam
```

집게 카메라의 유선 촬영을 사용할 때는 `pio run -d firmware/esp32cam -e esp32cam_wired_capture`로 카메라 앱을 빌드하고 호스트 환경에 `pyserial`을 설치한다. 양안 정책 계획의 `gripperSerial`에 직렬 장치 경로 `port`와 카메라 Wi-Fi MAC `hardwareMac`(구분 기호 없는 소문자 16진수 12자리)을 지정한다. `gripperBootId`에는 현재 카메라의 `/status`가 보고하는 부팅 ID를 넣는다. 호스트는 460800baud에서 두 식별자를 확인한 뒤 요청 이후 촬영된 JPEG와 CRC를 검증한다. `wiredCaptureCompleted`는 카메라가 유선 전송을 마친 횟수다. 양안 정책이 기한 안에 사용한 영상 수는 정책 기록에서 확인한다.

USB를 열 때 카메라가 재부팅되는 어댑터에서는 중계 프로세스가 물리 포트를 단독으로 연 채 영상 복귀를 확인한다. 이 프로세스가 제공하는 가상 터미널(PTY)을 사용하려면 `gripperSerial.port`에 물리 경로를 두고, `gripperSerial.retainedPty`에 PTY 경로 `path`, 해당 장치 번호 `device`(`os.stat(path).st_rdev`), USB를 연 뒤 확인한 `boot`를 지정한다. `gripperBootId`에도 같은 값을 넣는다. 실제 USB는 460800baud로 통신하고 PTY의 명목 속도는 9600baud다.

STM32 프로젝트는 `firmware/stm32/MotionBrainSensor/`에 있다. 로컬 STM32CubeIDE 설정 후 `tools/stm32_build.sh`로 빌드한다. 업로드 스크립트는 빌드와 별개다.

ROS2 Jazzy 환경의 빌드·테스트:

```sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select motionbrain_msgs motionbrain_control motionbrain_hardware_interface motionbrain_mission motionbrain_ros_bridge motionbrain_description motionbrain_ros2_control_mock
source install/setup.bash
colcon test --packages-select motionbrain_msgs motionbrain_control motionbrain_hardware_interface motionbrain_mission motionbrain_ros_bridge motionbrain_description motionbrain_ros2_control_mock
colcon test-result --verbose
```

설치 의존성은 [ROS2 CI](.github/workflows/ros2.yml), 펌웨어·Python 검증은 [PlatformIO CI](.github/workflows/platformio.yml)와 대응한다.

## 소스 동기화와 장치 적용

호스트·Pi 저장소의 커밋, 실행 중인 서비스가 읽은 코드, 보드에 설치된 펌웨어는 각각 확인한다. Pi의 Git HEAD가 main과 같아도 서비스 재시작이나 펌웨어 업로드가 완료됐다는 뜻은 아니다.

소스를 맞출 때는 작업 트리가 깨끗한지 확인하고 원격 변경을 검토한 뒤 fast-forward만 적용한다. 로컬 변경이나 분기된 이력이 있으면 보존하고 원인을 먼저 확인한다.

```sh
git status --short --branch
git fetch origin
git merge --ff-only origin/main
```

서비스 적용 여부는 이전 커밋과 새 커밋 사이의 실행 파일·의존 모듈·유닛 변경으로 판단한다. `tools/raspi/`, `deploy/`, `web/`, 관련 `learning/` 모듈과 `ros2_ws/`를 함께 검토한다. 실행 경로가 바뀌지 않았다면 저장소 동기화만으로 서비스를 재시작할 필요는 없다. 환경 파일·로컬 모델·원본 자료는 소스 동기화와 별도로 보존하며, 펌웨어 빌드·업로드도 구분한다.

## Pi 서비스 설정

Pi 접속은 고정 DHCP IP 대신 현재 설치 환경의 호스트명을 사용한다. `tools/raspi/check_pi_ssh_target.py`는 SSH 대상과 연결을 확인한다. `tools/raspi/discover_device_url.py`는 ESP32 HTTP 탐색 도구이며 Pi SSH 탐색용이 아니다.

```sh
python3 tools/raspi/check_pi_ssh_target.py
```

[systemd 예시](deploy/systemd/)를 검토한 뒤 Pi에서 설치한다. 설치기는 유닛·환경 예시를 복사하고 `daemon-reload`를 수행하지만 서비스를 자동 활성화하지 않는다.

```sh
tools/raspi/install_systemd_units.sh
```

설치기는 아래 표의 환경 파일명을 사용한다. 기존 파일은 덮어쓰지 않으며, 이전 `motionbrain-*.env` 파일만 있으면 내용을 새 이름으로 복사하고 이전 파일도 보존한다. `.env.example`은 최신 템플릿으로 갱신한다. 환경 파일의 장치 URL, 모델 경로, 토큰을 설정한 후 필요한 서비스만 활성화한다. 다른 체크아웃·계정에는 설치기의 `MOTIONBRAIN_REPO`, `MOTIONBRAIN_SERVICE_USER`를 지정한다.

| 서비스 | 환경 파일 | 역할 |
| --- | --- | --- |
| `motionbrain-perception.service` | `/etc/motionbrain/perception.env` | 카메라 획득·인식 API |
| `motionbrain-dashboard.service` | `/etc/motionbrain/dashboard.env` | UI·제어기 프록시 |
| `motionbrain-ros-bridge.service` | `/etc/motionbrain/ros-bridge.env` | ROS2 상태·메시지 브리지 |

```sh
sudo systemctl enable --now motionbrain-perception.service
sudo systemctl enable --now motionbrain-dashboard.service
sudo systemctl enable --now motionbrain-ros-bridge.service
```

환경 디렉터리 권한은 `750`, 파일은 `640`이다. 실제 토큰은 저장소·로그·화면에 노출하지 않는다. 기본 대시보드 바인딩은 `127.0.0.1`이다. LAN 노출 시 대시보드 인증과 제어기 인증을 각각 설정한다. ESP32 `/stream`은 비활성화돼 있으며 `/capture` 또는 Pi 추적 영상을 사용한다. 예시 CAM 프로필은 QVGA / JPEG quality 15이며 실제 설정은 해당 환경에서 확인한다.

## 상태 점검과 진단

```sh
CHECK_SERVICE=1 tools/raspi/check_dashboard_health.sh
CHECK_SERVICE=1 tools/raspi/check_ros_bridge_health.sh
journalctl -u motionbrain-ros-bridge.service -n 100 --no-pager
```

장치 전원을 꺼둔 상태에서 대시보드 서비스만 확인할 때는 다음을 사용한다. 구조화된 `degraded` 응답을 허용하므로 구동 준비 판정은 아니다.

```sh
ALLOW_DASHBOARD_DEGRADED=1 CHECK_SERVICE=1 tools/raspi/check_dashboard_health.sh
```

ROS2 점검의 기본 진단 한도는 일부 `WARN`을 허용한다. 구동 준비 판단에는 센서·피드백 진단을 별도로 확인한다. 브리지 점검은 기본적으로 실물 루틴 요청의 거부도 검사하며, 상태 조회 성공과 실물 실행 가능 상태를 구분한다.

제어기 HTTP 실패 기록:

```sh
python3 tools/diagnose_controller_http.py --target 'http://<controller-host>' --output '.local/http-diagnostic/<new-session>'
```

이 도구는 최대 네 번의 순차 GET(`/status`, `/sequence`, `/actions`, `/action_outputs`)만 보내고 재시도하지 않는다. 요청 합격 한도는 0.8s, 진단 수집 타임아웃은 2s, 세션 예산은 12s다. 모터 OFF·빈 큐·일치하는 부팅 ID를 확인하지만 전기적 정지나 장기 신뢰성을 증명하지 않는다. [수정 사례와 남은 타임아웃](docs/evidence/2026-10-17-idle-http-client.md)

ESP32의 STA 연결·재연결 시 모뎀 절전을 해제해 센서 조회가 절전 대기를 피하도록 한다. `/status`의 `network.stationPowerSave`는 드라이버 조회 결과로 `none`, `min_modem`, `max_modem`, `not_station`, `unknown`을 반환한다. 설정 실패는 경고하며 연결 자체를 차단하지 않는다. `none`도 20ms 수집 지연을 보장하지 않으므로 실제 요청별 나이를 계속 검사한다. AP 경로와 센서 폴링 주기는 바꾸지 않는다. [유한 지연 계측](docs/mac-direct-camera.md)

## 명령 상태와 복구

M4 실행기는 `$XDG_STATE_HOME/motionbrain/m4_commands.sqlite3`에 영속 저널을 둔다. 기본값은 `~/.local/state/motionbrain/m4_commands.sqlite3`다. 제어기당 실행기·저널 하나를 사용한다. 같은 파일의 중복 소유는 차단하지만 다른 호스트·경로까지 배타성을 보장하지 않는다.

`accepted`는 접수이며 도달이 아니다. `forwarded`는 전송 시도 또는 중단 전 시도 가능성을 뜻한다. `outcome_unknown`은 새 확인을 차단한다. 결과 불명을 저널 삭제·새 경로·자동 재부팅으로 우회하지 않는다. 중복 명령을 다시 보내지 않으며, `/motionbrain/m4_write_result`는 제어기를 호출하지 않고 저장 결과만 읽는다.

실험용 `/actions`와 기존 M4 `/shoulder` 실행기는 별도 경로다. `/actions`는 기본 비활성화이며 실물 활성화·수집 연결은 미완료다. [행동·데이터 계약](docs/data-pipeline.md)을 참고한다.

## 원본 보관과 학습 자료

종료된 수동 수집 세션은 [FFV1 무손실 보관·복원 절차](docs/manual-data-collection.md)로 저장 형식을 바꿀 수 있다. 삭제 전 전체 복원과 원래 압축 파일의 바이트 해시를 검증하며, 보관된 프레임은 기존 재생·학습 전에 필요한 세션만 원래 경로로 복원한다. 같은 디스크의 보관은 외부 백업이 아니다.

별도 [상대 상태 경로](docs/relative-action-selection.md)는 집게 위 영상 수동 주석을 관절·자세별 계약으로 재감사·학습하며 저장 모델 고정 평가·질의를 지원한다. M4 센서 라벨 변환·자동 인식과 구분한다. [순차 접근·닫기 코어와 관측 어댑터](docs/model-grasp-trial.md)는 실행·관측 어댑터를 주입해야 하며 실물 실행 CLI를 제공하지 않는다. 이 코어를 이용한 학습 기반 실물 집기·들기는 미검증이다.

```sh
python3 tools/archive_hardware_demo.py '.local/<source-phase>' 'datasets/<new-archive>' --observation placed
```

보관 도구는 장치에 접속하지 않는다. 새 목적지에 계획·결과·사후 이미지와 선택적 카메라 응답을 복사하고 SHA-256·영속 쓰기를 확인한다. 원본은 변경하지 않는다. 파일 확장자는 실제 PNG/JPEG 형식과 일치해야 한다.

`archiveComplete`는 복사 완료이며 작업 성공이 아니다. 관찰 스냅샷은 동기화된 행동 프레임이 아니고, 영상·앵커·원본 저장 시간 검증은 `unknown`이다. `trainingEligible`·`controlEligible`은 false이며 오프라인 복사 속도로 촬영 시점 기준을 충족할 수 없다. 원본 이미지·응답·실행 기록은 `.local/` 또는 `datasets/`에 보관하며 Git에 올리지 않는다.

별도 `esp32cam_register_diag` 빌드는 OV2640 원시 레지스터 34개를 최대 3회 관찰한다. 내부 센서/DMA 초기화가 있지만 이미지 요청·반출은 없으며, 오류·기한 종료 뒤 자동 재시도하지 않는다. 이미 설치된 진단 앱은 USB 전원 연결을 관찰하는 호스트 실행기로 확인할 수 있다. 이 실행기는 UART 연결을 준비 응답부터 HTTP 수집 종료까지 유지하며 펌웨어 업로드나 명시적 리셋 펄스를 보내지 않는다. 2026-10-18 실물 두 시도는 모두 진단 완료에 실패했다(0/2). 첫 시도는 UART 전환 경계에서 중단했고, 둘째는 드라이버 PID `0x3660`(OV3660)을 OV2640 전용 가드가 추가 진단 SCCB 접근 전에 거부했다. 실제 노출 상한은 미검증이며 해당 진단에서 학습 적격 행동 전이는 0건이다. [유한 레지스터 진단](docs/ov2640-register-diagnostic.md)

[학습·평가 재현](docs/data-pipeline.md) · [Mac 카메라 계측](docs/mac-direct-camera.md) · [ROS2 하드웨어 인터페이스](ros2_ws/src/motionbrain_hardware_interface/README.md)

## IP 변경 뒤 화면 자동 복구

컨트롤러·Pi가 함께 이 기능을 포함한 버전으로 배포되어야 한다. 소스 병합이나 브랜치 푸시만으로 실행 중인 장치가 갱신되지는 않는다.

새 설치에서는 서비스 세 개만 시작해도 아래 자동 재탐색이 활성화되지는 않는다. `/etc/motionbrain/dashboard.env`와 `perception.env`의 주소·토큰·카메라 설정을 검토한 뒤 Pi에서 타이머를 별도로 활성화한다. 타이머 실행은 장치 탐색을 수행하고 기본 설정에서는 카메라 프로필을 적용하며, 필요시 관련 서비스를 재시작한다.

```sh
sudo systemctl enable --now motionbrain-dashboard-reconcile.timer
systemctl status motionbrain-dashboard-reconcile.timer --no-pager
systemctl list-timers motionbrain-dashboard-reconcile.timer --all
```

- Pi의 기존 `motionbrain-dashboard-reconcile.timer`는 약 60초마다 장치를 재탐색한다. 주소가 달라지면 관련 서비스를 재시작하고, 정상 대시보드의 주소를 컨트롤러에 등록한다. 일치하는 상태에서도 등록을 갱신한다.
- 등록은 기존 `MOTIONBRAIN_HTTP_TOKEN`으로 인증하는 `POST /vision_endpoint?port=8765`다. 호스트는 요청 본문의 임의 주소가 아니라 인증된 TCP 연결의 사설 IPv4 주소를 사용한다. 주소는 RAM에만 180초간 유효하며, 제어 상태·모터 출력에는 영향을 주지 않는다. 토큰은 URL·등록 응답에 포함하지 않는다.
- 컨트롤 UI는 `GET /vision_endpoint`와 대시보드 `/api/discovery`로 새 Pi·카메라 주소를 확인한다. 기존 저장 IP는 자동 모드의 후보로 취급한다. `CAM`·`API`로 새로 입력한 주소는 수동 설정으로 유지하고, `AUTO`로 자동 탐색에 돌아간다. 자동 주소를 조회해도 단일 사진 모드를 반복 촬영 모드로 바꾸지 않는다.
- 대시보드는 기존 연결이 연속 실패하면 기억한 컨트롤러 주소와 `motionbrain.local`에서 Pi의 새 주소를 찾는다. 새 대시보드의 식별 응답을 확인한 뒤 이동하며 인증 토큰·URL fragment·명령을 전달하거나 재실행하지 않는다. 새 origin에서는 제어용 대시보드 토큰을 다시 입력해야 한다.
- 브라우저 탐색 요청은 각각 2초, 영상 응답 대기는 6초로 제한하며 복구 요청을 겹쳐 보내지 않는다. 숨겨진 탭에서는 새 영상·탐색 요청을 보내지 않는다. 영상 연결 상태와 `NO TARGET`/검출 오류를 별도로 표시한다.
- perception의 실시간 영상은 최초 수신 후 단조 시계 기준 `stale_seconds`를 넘으면 HTTP 503(`no_fresh_frame`)을 반환한다. 대시보드는 이를 HTTP 502로 전달하고 기존 이미지를 지워 재연결 상태로 표시한다. 새 프레임 수신 후에는 자동 복구된다. 명시적인 `frameId`로 요청한 과거 근거 이미지는 캐시에서 제거되기 전까지 조회할 수 있으며, 이 응답은 실시간 연결이나 제어 적격성을 뜻하지 않는다. 메타데이터가 없는 영상의 표시 최신성은 호스트 수신 시각 기준이다.

복구에는 **접근 가능한 컨트롤러 주소 또는 정상적인 Pi 호스트명 조회 중 하나**가 필요하다. 모든 장치 IP가 동시에 바뀌고 호스트명 조회도 전부 실패하면 브라우저가 새 네트워크를 알아낼 수 없다. 이 경우 네트워크/mDNS를 복구하거나 현재 주소를 입력해야 한다. 사설 IPv4 LAN과 단일 MotionBrain 장치 구성이 대상이며, IPv6 전용망·공용 프록시·여러 동명 장치 자동 선택은 지원 범위가 아니다. 서비스 기동 시간·탐색 주기 때문에 즉시 복구를 보장하지 않는다.

소프트웨어 검증은 `python3 -m unittest discover -s tests`로 실행한다. 브라우저 복구 테스트에는 Node.js가 필요하며 모의 HTTP·가상 타이머를 사용한다. 실제 DHCP 변경·장치 재부팅·영상 수집·모터 구동 검증과 구분한다. 설치 시 기존 systemd 설치 스크립트가 `publish_vision_endpoint.py`도 설치하며, 기존 인증·타이머 설정을 사용한다.

[2026-11-15 별도 개발 모델 실측](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md)은 수동 준비와 상위 실험 진행 에이전트의 단계 시작·판독 아래 집기부터 해제까지 관측한 사례다. 일반 CLI나 기존 통합 코어의 완전 자율 실행을 검증한 것은 아니다. 공개 소스의 모델·가드 테스트 재현과 비공개 현장 원본·진행 스크립트에 의존한 실측 재현을 구분한다.

## 현장 감독 수집

[관절별 수동 데이터 수집 화면](docs/manual-data-collection.md)은 Mac에서 M1~M5 중 한 관절을 선택해 영상·명령·실제 출력·센서를 저장·재생한다. M4는 아래 방향만 허용하며 서버 실행만으로 촬영·구동하지 않는다. 이 화면의 자동 센서 라벨 변환·변화량 학습 대상은 M4다. 전체 관절 선택 지원을 모든 관절의 계측·학습 완료로 해석하지 않는다.

초기 읽기 전용 검사에는 제한된 시작 예산을 적용하며, 같은 서버에서 촬영·쓰기 전에 끝난 실패는 인증된 읽기 전용 복구 API로 해소할 수 있다. 정확한 조건·한도는 수집 안내를 따른다. 실패 기록을 보존하고 구동·정지 명령을 보내지 않는 복구를 실물 시작 실패에서 확인했으며, 일반적인 HTTP 장애 해결을 뜻하지 않는다.

M4 아래 여섯 조건의 기존 18건으로 모델을 고정하고 후속 18건을 재학습 없이 평가했다. MAE는 명령별 평균 **0.367°**, 명령 전용 ridge **0.595°**, 영상·명령 ridge **0.605°**였다. 거친 영상 특징의 추가 기여는 입증되지 않았으며, 같은 날 순차 자세의 조건부 재개 결과다. 성공 18건 이전의 구동 전 중단 네 묶음과 초기 실패·제외 자료도 [실측·평가 기록](docs/evidence/2026-11-04-m4-action-prediction.md)에 보존한다. 독립 일반화·반복 제어·학습 정책 파지 성능은 미검증이다. 목표 센서 변화량 기준의 오프라인 후보 비교는 가능하지만 물체 접근 목표를 자동으로 생성하지 않는다.

M1 턱축 관측·1차원 모델의 수집·평가와 수동 접촉 탐색은 별도 [실험 파이프라인](docs/experiment-pipeline.md)을 사용한다. 원본 수집과 관측·학습 적격을 분리하며, 화면의 관절 선택이나 수집 완료만으로 물체 접촉·파지를 검증하지 않는다.

기존 [단일 관절 자동 묶음 수집과 사후 측정](docs/supervised-action-collection.md)에서는 2026-11-03 M2 계획 23동작 중 17동작을 실행·측정했고, 통신·응답 처리 실패로 6동작이 RUN 전에 미실행됐다. 이 정착 전후 계약의 개발자료는 위 M4 자료·과거 M2 32개·finite-profile 자료와 자동 혼합하지 않는다. 새 실물 실행에는 현재 연결·이동 여유 확인과 현장 감독이 필요하다.

# MotionBrain

[English](README.en.md) · [개발 포트폴리오](PORTFOLIO.md) · [빌드·운영](OPERATIONS.md) · [기술 문서](docs/README.md)

**5축 DC 로봇팔의 모터 제어기와 원격조작 장치, ROS 2 인터페이스, 두 카메라를 이용한 행동 예측 소프트웨어를 만든 개인 프로젝트입니다.**

[![왼쪽은 로봇팔이 분홍 기둥을 들어 올리고 내려놓는 모습, 오른쪽은 집게가 물체를 잡고 놓는 모습](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-ko.mp4?raw=true)

MP4 다운로드 · **[90초 프로젝트 소개 · 한국어 자막](docs/assets/motionbrain-90s-ko.mp4?raw=true)** · [35.5초 외부 카메라 영상 · 실제 속도](docs/assets/whole-arm-cycle.mp4?raw=true)

*위 GIF는 개발 시험 5회차의 4배속 영상입니다. 왼쪽은 외부 카메라, 오른쪽은 집게 위 카메라입니다.*

[5회차](docs/whole-arm-cycle.md)에서 사람이 물체와 팔의 시작 자세를 준비했습니다. 정책은 두 영상과 어깨각을 시연 자세와 비교해 어깨와 집게를 순차 구동했습니다. 관절 버튼 입력 없이 물체를 들어 올리고 내려놓은 뒤 집게를 열고 물러났습니다. **후퇴 종료를 결정한 각도가 기준에 1.67° 못 미쳐 당시 판정은 실패였습니다.** 이후 3초간의 안정성과 고정 정책의 반복 성공률은 확인하지 못했습니다.

## 실험 결과

OWI-535에서 각도를 직접 읽을 수 있는 관절은 어깨 하나입니다. 어깨가 목표에 멈췄는지는 센서로, 집게와 물체가 어떻게 움직였는지는 두 영상으로 확인했습니다.

| 검증한 기능 | 결과 | 실험 조건 |
| --- | --- | --- |
| [어깨 목표각 제어](docs/evidence/2026-06-28-m4-shoulder-closed-loop.md) | 무부하 **11/11회**, 23.10g 하중 **11/11회** 목표 도달 | 고정 장착, 230–245° 범위. 정착 후 센서값의 평균 절대오차는 각각 0.132°와 0.155° |
| [ROS 2 실물 연동](docs/evidence/2026-07-13-m4-physical-ros2-control.md) | 목표 **250.00°**, 정지 **249.96°** | 작업자가 확인한 어깨 단일 목표 1회. 중복 확인과 비활성 상태에서는 전송 차단 |
| [영상 기반 이동 예측](docs/evidence/2026-11-22-offline-episode-comparison.md) | 측면 이동 벡터 평균 오차 **4.74 → 3.23px** | 두 배치의 어깨 하강 10건을 오프라인 비교. 집게 영상에서는 명령별 평균이 더 정확 |

## 시스템 구성

![모터 제어, 관측 수집, 행동 예측과 결과 확인의 관계](docs/assets/overview.svg)

- **임베디드 제어** · STM32가 IMU와 버튼 입력을 읽고 ESP32가 모터 출력과 정지를 담당합니다. 어깨는 AS5600으로 출력 차단 뒤의 이동까지 확인합니다. [핀맵](PIN_MAP.md) · [어깨 제어기](src/control/shoulder_angle_controller.cpp)
- **ROS 2** · Raspberry Pi에서 상태를 전달합니다. `ros2_control`은 가상 5축 제어, 어깨 실측 조회, 실물 목표 제안을 구분합니다. [하드웨어 인터페이스](ros2_ws/src/motionbrain_hardware_interface/README.md)
- **관측과 학습** · 조작 시점과 실제 출력 구간을 대조합니다. 명령 전 영상과 예정 명령으로 변화를 예측하고, 정지 후 새 영상에서 결과를 확인합니다. [시연 수집](docs/manual-data-collection.md) · [학습과 평가](docs/visual-action-learning.md)
- **행동 선택** · [관절별 모델이 명령과 정지를 비교한 시험](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md)과 [시연 자세와 단계별 규칙으로 진행한 전체 팔 시험](docs/whole-arm-cycle.md)을 따로 평가했습니다.

## 장치 없이 검증하기

[다중 로봇 관제 시뮬레이션](docs/fleet-simulation.md#8a-office-실행과-기록-검증)은 저장소 루트에서 `bash tools/fleet_sim/run.sh`로 실행합니다. Docker 안에서 Open-RMF가 Gazebo Office의 이동로봇 2대에 배송과 순찰을 차례로 배정합니다. 최종 구성으로 순차 실행 1회에서 두 임무가 모두 끝나고 하위 프로세스 10개가 정상 종료됐습니다. 완료한 실행은 [다중 로봇 관제 화면](web/ops/README.md#다중-로봇-기록-재생)에서 읽기 전용으로 재생할 수 있습니다. [모의 배차 화면](web/ops/README.md#office-모의-배차)에서는 별도 실행마다 배송 또는 순찰 한 건을 등록하고 배정과 종료를 추적합니다. 두 대의 동시 주행과 팔 인계는 검증하지 않았습니다.

[고정형 로봇팔 작업장](docs/fleet-simulation.md#8d-고정-팔-작업장-실행)은 Gazebo에 MotionBrain 팔 두 대를 고정하고 ROS 2 관절 관측으로 공용 검사 설비의 사용 순서를 확인합니다. 정상 1회에서 두 팔의 준비와 순차 복귀를 확인했습니다. 별도 단절 시험 1회에서는 첫 팔의 관측이 끊기자 다음 팔의 검사 지시를 보류했습니다. 설비는 논리 자원이며 파지·충돌은 검증하지 않았습니다. [팔 작업장 화면](web/ops/README.md#고정-팔-작업장)에서 두 조건을 비교할 수 있습니다.

[생산 관리](web/ops/README.md#생산-관리)에서는 주문을 등록하고 우선순위와 팔 배정 근거를 확인한 뒤 공정별로 시작합니다. 연속 검사에서는 A의 모의 복귀를 확인한 뒤 B를 시작할 수 있습니다. 수행 중 취소하면 결과를 미결로 남기고 설비 점유를 유지합니다. 생산 지표에서 대기·점유 시간과 모의 주기를 구분하고 미결 이력에서 최초 차단 사건으로 이동할 수 있습니다. [시험 조건과 한계](docs/fleet-simulation.md#8e-생산-작업-관리)를 함께 확인하세요. [10분 모의 시험](docs/fleet-simulation.md#10분-시험-결과)에서 조회 탭 10개가 재접속 30회 모두 3초 이내에 원장을 동기화했습니다.

[분류 평가 화면](web/ops/README.md#분류-평가)에서 MuJoCo의 두 고정 팔과 물체의 접촉, 이송과 해제를 단계별로 확인할 수 있습니다. 동일한 가상 배치 10개에서 규칙 기준은 7건 분류 완료·3건 보류, 기존 고정 정책은 외부 영상 관측 조건을 충족하지 못해 10건 모두 닫기 전에 보류했습니다. [별도 Gazebo 대조](docs/fleet-simulation.md#gazebo-ros-2-접촉-대조) 2회는 보유까지 확인했으며 해제 중 접촉 기록이 누락돼 최종 분류를 판정하지 못했습니다. 실물 성능과 구분합니다.

[빌드 안내](OPERATIONS.md#빌드)에 따라 Python 3.12, NumPy, Pillow, OpenCV와 C++ 컴파일러를 준비합니다. 안내대로 가상환경을 만들었다면 저장소 루트에서 `. .local/venv/bin/activate`로 활성화한 뒤 같은 터미널에서 아래 검사를 실행합니다.

```sh
# 가상 부하에서 어깨 제어기와 모터 드라이버 검사
python3 -m unittest discover -s tests -p 'test_shoulder_dynamics_native.py'

# 정지 이후 도착한 원격조작 유지 요청 처리
python3 -m unittest discover -s tests -p 'test_manual_control_lease_native.py'

# 합성 관측으로 집게 열림, 물체 위치, 출력 종료 후 영상 시각 검사
python3 -m unittest discover -s tests -p 'test_whole_arm_release.py'

# 합성 손목 하강 예제에서 평가할 에피소드를 학습에서 제외하고 기준선과 비교
python3 -m unittest tests.test_stationary_action_outcome.OutcomeTests.test_grouped_comparison_keeps_baselines_on_the_same_examples
```

전체 호스트 검사에는 Node.js도 필요합니다. 선택적 PyTorch 검사는 의존성에 따라 건너뜁니다. 펌웨어는 PlatformIO로 빌드합니다.

```sh
python3 -m unittest discover -s tests
pio run                                      # 기본 제어기
pio run -e esp32dev_whole_arm_policy          # 전체 팔 정책용 제어기
pio run -d firmware/esp32cam                  # 집게 카메라
```

공개 코드로 제어와 판정 로직을 검사할 수 있습니다. 실측값을 다시 계산하려면 비공개 촬영 원본·모델·카메라 등록 자료가 필요합니다. 전체 팔 시험에는 로컬 호스트 실행기도 사용했습니다.

[PlatformIO CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/platformio.yml) · [ROS 2 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ros2.yml) · [시뮬레이션과 실험 재생](docs/robot-visualization.md) · [연구 근거](docs/research/visual-action-learning.md)

## 라이선스

프로젝트 코드는 [MIT 라이선스](LICENSE)를 따릅니다. `firmware/stm32/MotionBrainSensor/Drivers/`의 STM32 HAL/CMSIS 파일에는 각 원본 라이선스가 적용됩니다.

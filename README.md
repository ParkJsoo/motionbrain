# MotionBrain

[English](README.en.md) · [개발 포트폴리오](PORTFOLIO.md) · [빌드·운영](OPERATIONS.md) · [기술 문서](docs/README.md)

**MotionBrain은 5축 DC 로봇팔을 제어하고 두 카메라로 동작을 예측하는 개인 프로젝트입니다.** 모터 제어기와 ROS 2 인터페이스, 시험 기록을 추적하는 웹 관제 시스템을 만들었습니다. OWI-535에서 각도를 읽을 수 있는 관절은 어깨 하나입니다. 집게와 물체의 움직임은 두 영상으로 확인하고 모터 출력 기록과 대조합니다.

[실물 집기 시험](docs/whole-arm-cycle.md) · [영상 추론 성능](services/vision/README.md) · [관제 화면에서 재생하기](#관제-화면에서-재생하기)

[![왼쪽은 로봇팔이 분홍 기둥을 들어 올리고 내려놓는 모습, 오른쪽은 집게가 물체를 잡고 놓는 모습](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-ko.mp4?raw=true)

MP4 다운로드 · **[90초 프로젝트 소개 · 한국어 자막](docs/assets/motionbrain-90s-ko.mp4?raw=true)** · [35.5초 외부 카메라 영상 · 실제 속도](docs/assets/whole-arm-cycle.mp4?raw=true)

*위 GIF는 개발 시험 5회차의 4배속 영상입니다. 왼쪽은 외부 카메라, 오른쪽은 집게 위 카메라입니다.*

사람이 팔과 물체를 배치한 뒤, 정책이 두 영상과 어깨각을 시연 자세와 비교해 어깨와 집게를 순차 구동했습니다. 관절 버튼 입력 없이 물체를 들어 내려놓고 집게를 열어 물러났습니다. **5회차는 후퇴 종료를 결정한 각도가 기준에 1.67° 못 미쳐 실패했습니다.** 마지막 영상 이후 3초간 물체가 직립했는지도 확인하지 못했습니다.

## 실험에서 확인한 것

| 질문 | 결과 | 검증 범위 |
| --- | --- | --- |
| [어깨는 목표각에 멈췄나?](docs/evidence/2026-06-28-m4-shoulder-closed-loop.md) | 무부하 **11/11회**, 23.10g 하중 **11/11회** 도달 | 고정 장착, 230–245°. 정착 후 평균 절대오차는 각각 0.132°, 0.155° |
| [ROS 2로 보낸 목표가 실행됐나?](docs/evidence/2026-07-13-m4-physical-ros2-control.md) | 목표 **250.00°**, 정지 **249.96°** | 작업자가 확인한 어깨 단일 목표 1회. 중복 확인과 비활성 상태의 요청은 차단 |
| [출발 자세를 알면 팔꿈치 이동 예측이 나아졌나?](docs/visual-action-learning.md#팔꿈치-이동-예측과-두-기준선) | 명령 평균 대비 종점 오차가 외부 영상 **4.49%**, 집게 위 영상 **16.14%** 감소 | 저장 동작 37건 중 모델이 지원한 33건. 두 영상 모두 목표 20% 미달 |
| [추론을 가속해도 같은 물체를 찾나?](PORTFOLIO.md#영상-인식과-추론) | FP16에서 CPU+GPU **4.99ms**, CPU+Neural Engine **2.87ms** | M3 Pro 모델 호출 중앙값. 기존 검출 상자와 각각 **48/48장**, **42/48장** 일치 |
| [검출을 앞당기면 판단에 더 자주 쓸 수 있나?](docs/evidence/2026-12-28-robot-yolo.md#최적화-전후-실시간-전달률) | YOLO 입력 준비 중앙값 **13.99 → 10.38ms**, 기한 내 전달 **23/26 → 24/27** | 모터를 구동하지 않은 정지 관측 두 번. 각각 3건씩 늦어 제외 |
| [모의 명령에서 출력까지 추적할 수 있나?](services/ops/DEPLOY.md#8시간-모의-운전) | 명령 **472/472건**에 출력 기록 연결 | 가상 장치 1대와 WebSocket 조회 연결 1개. 계획한 8시간 중 약 3시간 55분에 중단 |

**다음 실물 평가**에서는 [V2 회차 검사](learning/table_cycle_audit.py)가 확인하는 들기 전 판단에 이어, 물체를 들어 올리고 내려놓은 다음 집게를 열고 물러나야 합니다. 정지 후 3초간 물체가 직립하는지까지 한 회차에서 확인합니다. [고정 정책 10회 평가](PORTFOLIO.md#4-실제로-무엇이-로봇을-움직였나)는 아직 진행하지 않았습니다.

[별도 개발 실험](PORTFOLIO.md#별도-개발-실험)에서는 저장 시연의 동작 순서 판독, 두 팔의 검사 설비 공유, MuJoCo와 Gazebo의 가상 분류를 비교했습니다.

## 관제 화면에서 재생하기

[![5회차의 들기 장면과 후퇴 종료각 미달 판정을 함께 보여 주는 읽기 전용 관제 화면](docs/assets/ops-replay.png)](web/ops/README.md#공개-기록-재생)

[웹 관제 화면](web/ops/README.md#공개-기록-재생)에서 개발 시험 5건의 결과와 5회차 영상을 볼 수 있습니다. Node.js 22.13 이상과 npm을 준비하고 저장소 루트에서 실행합니다. 공개 기록 재생에는 로봇, DB, 모델 가중치가 필요하지 않습니다.

```sh
(cd web/ops && npm ci && npm run build && npm run preview -- --port 4377 --strictPort)
```

[로컬 재생 화면](http://127.0.0.1:4377/#overview)에서 **판정 근거 보기 → 후퇴 시작으로 이동**을 선택하면 후퇴 장면을 보며 종료 결정각과 최종 측정값을 비교할 수 있습니다. Ctrl+C로 종료합니다.

[실시간 관제](web/ops/README.md#실시간-관제-실행)에서는 [FastAPI와 PostgreSQL](services/ops/README.md)에 쌓인 모의 작업과 과거 기록을 Node.js가 WebSocket으로 React 화면에 전달합니다. 관제 화면에서 실물 팔로 명령을 보내는 기능은 없습니다.

## 시스템 구성

<details>
<summary>로봇팔 하드웨어와 제어 소프트웨어</summary>

![모터 제어, 관측 수집, 행동 예측과 결과 확인의 관계](docs/assets/overview.svg)

- **임베디드 제어** · STM32가 IMU와 버튼 입력을 읽고 ESP32가 모터 출력과 정지를 담당합니다. 어깨는 AS5600으로 출력 차단 뒤의 이동까지 확인합니다. [핀맵](PIN_MAP.md) · [어깨 제어기](src/control/shoulder_angle_controller.cpp)
- **ROS 2** · Raspberry Pi에서 상태를 전달합니다. `ros2_control`은 가상 5축 제어, 어깨 실측 조회, 실물 목표 제안을 구분합니다. [하드웨어 인터페이스](ros2_ws/src/motionbrain_hardware_interface/README.md)
- **관측과 학습** · 조작 시점과 실제 출력 구간을 대조합니다. 명령 전 영상과 예정 명령으로 변화를 예측하고, 정지 후 새 영상에서 결과를 확인합니다. [시연 수집](docs/manual-data-collection.md) · [학습과 평가](docs/visual-action-learning.md)
- **행동 선택** · [관절별 모델이 명령과 정지를 비교한 시험](docs/evidence/2026-11-15-prepared-scene-model-grasp-lift-release.md)과 [시연 자세와 단계별 규칙으로 진행한 전체 팔 시험](docs/whole-arm-cycle.md)을 따로 평가했습니다.

</details>

## 장치 없이 검증하기

[빌드 안내](OPERATIONS.md#빌드)에 따라 Python 3.12, NumPy, Pillow, OpenCV와 C++ 컴파일러를 준비합니다. 안내대로 가상환경을 만들었다면 저장소 루트에서 `. .local/venv/bin/activate`로 활성화한 뒤 같은 터미널에서 아래 검사를 실행합니다.

```sh
# 가상 부하에서 어깨 제어기와 모터 드라이버 검사
python3 -m unittest discover -s tests -p 'test_shoulder_dynamics_native.py'

# 정지 이후 도착한 원격조작 유지 요청 처리
python3 -m unittest discover -s tests -p 'test_manual_control_lease_native.py'

# 합성 관측으로 집게 열림, 물체 위치, 출력 종료 후 영상 시각 검사
python3 -m unittest discover -s tests -p 'test_whole_arm_release.py'

# 들기 전 후보를 전체 주기 성공으로 집계하지 않는지 검사
python3 -m unittest discover -s tests -p 'test_table_cycle_audit.py'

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

[관제 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ops.yml) · [PlatformIO CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/platformio.yml) · [ROS 2 CI](https://github.com/ParkJsoo/motionbrain/actions/workflows/ros2.yml) · [시뮬레이션과 실험 재생](docs/robot-visualization.md) · [연구 근거](docs/research/visual-action-learning.md)

## 라이선스

프로젝트 코드는 [MIT 라이선스](LICENSE)를 따릅니다. `firmware/stm32/MotionBrainSensor/Drivers/`의 STM32 HAL/CMSIS 파일에는 각 원본 라이선스가 적용됩니다.

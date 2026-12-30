# MotionBrain

[English](README.en.md) · [개발 포트폴리오](PORTFOLIO.md)

**MotionBrain은 두 카메라의 영상으로 5축 로봇팔을 제어해 탁상 위 물체를 집고 내려놓는 개인 프로젝트입니다.**

[![외부 카메라로 본 로봇팔의 움직임과 집게 위에서 본 분홍 기둥의 위치](docs/assets/motionbrain-preview.gif)](docs/assets/motionbrain-90s-ko.mp4?raw=true)

*왼쪽은 외부 카메라, 오른쪽은 집게 위 카메라입니다. 실물 개발 시험 5회차를 4배속으로 담았습니다.*

**[90초 소개 영상](docs/assets/motionbrain-90s-ko.mp4?raw=true)** · [외부 카메라 영상 · 실제 속도](docs/assets/whole-arm-cycle.mp4?raw=true) · [내 컴퓨터에서 재생하기](#관제-화면에서-재생하기)

사람이 팔과 물체를 배치한 뒤에는 관절 버튼을 누르지 않았습니다. 컴퓨터가 두 영상과 어깨각을 시연 자세와 비교해 정해진 순서대로 팔을 움직였습니다. 물체를 내려놓고 집게를 열었지만 후퇴 기준을 충족하지 못해 [당시 시험은 실패](docs/whole-arm-cycle.md)했습니다. 같은 정책으로 반복했을 때의 성공률은 아직 확인하지 못했습니다.

## 로봇팔은 물체를 놓았는지 어떻게 알까요?

이 팔에서 각도를 직접 읽을 수 있는 관절은 어깨 하나입니다. 집게를 열고 나면 외부 카메라로 물체가 탁상 높이에 돌아왔는지, 집게 위 카메라로 양쪽 턱이 물체에서 떨어졌는지 확인합니다. 두 영상을 함께 보면 한쪽에서 가려지는 순간도 다른 쪽에서 살펴볼 수 있습니다.

## 관제 화면에서 재생하기

로봇과 데이터베이스 없이 개발 시험 다섯 건의 결과를 볼 수 있습니다. 5회차는 외부 카메라 영상을 단계별로 재생할 수 있습니다. Node.js 22.13 이상, npm, H.264 재생이 가능한 브라우저를 준비하고 저장소 루트에서 실행하세요.

```sh
(cd web/ops && npm ci && npm run build && npm run preview -- --port 4377 --strictPort)
```

[관제 화면 열기](http://127.0.0.1:4377/#overview) → **판정 근거 보기** → **후퇴 시작으로 이동**을 선택해 보세요. 후퇴 종료를 결정한 어깨각과 마지막 측정값을 비교할 수 있습니다. 미리보기는 읽기 전용이며 Ctrl+C로 종료합니다.

[![웹 관제 화면에서 들기 장면과 후퇴 판정을 함께 보는 모습](docs/assets/ops-replay.png)](web/ops/README.md#공개-기록-재생)

## 시스템 구성

- **[로봇팔과 제어기](PIN_MAP.md)** · STM32가 원격조작 입력을 읽고 ESP32가 모터 출력과 정지를 담당합니다. Raspberry Pi의 [ROS 2 인터페이스](ros2_ws/src/motionbrain_hardware_interface/README.md)에서는 어깨각을 읽고 작업자 확인을 거쳐 어깨 목표를 전달합니다.
- **[영상과 행동 학습](docs/visual-action-learning.md)** · 동작 전 두 영상과 예정 명령으로 집게와 물체의 상대 위치가 어떻게 바뀔지 예측합니다. 시연 자세를 따라간 위 영상과 별도로 평가한 모델입니다.
- **[웹 관제](web/ops/README.md)** · 실물 시험 기록을 재생하거나 모의 작업의 명령과 장애를 추적합니다. 이 버전의 웹 관제 화면은 실물 팔로 명령을 보내지 않습니다.
- **[가상 작업장](docs/README.md#가상-작업장)** · Gazebo에서 고정 팔 두 대의 설비 점유와 복귀를 추적하고, MuJoCo에서 물체 분류를 비교했습니다. [10분 모의 시험](docs/fleet-simulation.md#10분-시험-결과)에서 조회 탭 10개가 재접속 30회 모두 3초 안에 생산 원장을 동기화했습니다.

[설계와 문제 해결 사례](PORTFOLIO.md) · [기술 문서와 실험 기록](docs/README.md) · [빌드와 운영](OPERATIONS.md) · [장치 없이 검증하기](OPERATIONS.md#장치-없이-검증하기)

## 라이선스

프로젝트 코드는 [MIT 라이선스](LICENSE)를 따릅니다. `firmware/stm32/MotionBrainSensor/Drivers/`의 STM32 HAL/CMSIS 파일에는 각 원본 라이선스가 적용됩니다.

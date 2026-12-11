# Gazebo에서 정책과 bounded 명령 연결 검증

[로봇 시각화](robot-visualization.md) · [실험 파이프라인](experiment-pipeline.md)

`run_gazebo_policy.py`는 Gazebo 두 카메라의 원본 시각과 RGB 영상을 기존 `RelativeResponsePolicy` 관측기에 전달한다. 실행에는 `Catalog`, `VisualControl`, `run_actions`, `BoundedActionExecutor`를 사용한다. 계획의 `maxAge`, `maxSkew`, `minDispatchVisualReserve`를 적용하며 새 관측 두 쌍, 명령 ID와 종료 기록을 검사한다.

현재 장면의 카메라 자세·분홍 물체 위치·관절 속도 계수는 가정값이다. 실제 고정 정책을 적용한 첫 검증에서는 양안 특징이 성립하지 않아 `hold_or_uncommissioned`로 멈췄다. 접근·닫기·들기의 연속 성공은 미검증이며 카메라와 턱끝 보정, 접촉 모델의 별도 평가가 필요하다.

## 실행

기존 시각화 이미지를 빌드한 다음 저장소 루트에서 실행한다. 생성 파일과 원본 카메라 영상은 `.local/`에 보관한다.

```bash
python3 tools/visualization/gazebo_policy_world.py \
  --source .local/visual-tools/world.sdf \
  --output .local/gazebo-policy/world.sdf

docker compose -f tools/visualization/compose.gazebo-policy.yaml run --rm policy \
  --output /output/contract-check
```

이 명령은 가상 팔꿈치의 정상 펄스, 취소, 종료 응답 누락을 각각 한 번 실행한다. 정상 출력과 취소에서 Gazebo의 시각이 붙은 관절 속도를 확인하고, OFF 이후 50ms의 변위가 `1e-5 rad` 이하인지 검사한다. 같은 명령 확인을 반복해도 추가 제출이 없는지, 종료가 불명확하면 다음 명령을 차단하는지 함께 확인한다.

기존 정책을 연결할 때는 가상 실행 계획에 `external`, `responsePolicy`, `profiles`, `maxAge`, `maxSkew`, `minDispatchVisualReserve`를 복사한다. `responsePolicy.artifact`는 컨테이너에서 읽을 수 있는 `/workspace/.local/...` 경로로 지정하고 원래 `sha256`을 유지한다. 카메라 관측 계약과 명령 프로필은 해당 고정 모델에 맞아야 한다.

```bash
docker compose -f tools/visualization/compose.gazebo-policy.yaml run --rm policy \
  --output /output/policy-check \
  --plan /workspace/.local/gazebo-policy/plan.json \
  --max-actions 1
```

`--max-actions`의 기본값은 0이며 카메라 관측만 정책에 전달한다. 앞선 가상 명령 계약 검사는 두 실행 예시 모두 수행한다. 가상 속도는 기본 `0.001 rad/s/PWM`이며 `--coefficient`로 지정할 수 있다. 실제 PWM·토크·하중 반응을 비교하려면 별도 계측으로 이 값을 보정해야 한다.

출력 폴더는 새 경로여야 한다. `MOTIONBRAIN_GAZEBO_DIR`에 절대 경로를 지정하면 다른 `.local` 실험 폴더를 `/output`에 연결할 수 있다. 컨테이너는 `network_mode: none`, 별도 Gazebo partition으로 시작하고 서버 종료까지 같은 진입점이 관리한다.

## 결과와 시각 계약

`result.json`은 명령 계약 검사, 정책 결정과 실행 결과, 관측 장애 주입 결과를 포함한다. `decisions.jsonl`과 `actions.jsonl`은 진행 중에도 추가 기록한다. 프레임마다 시뮬레이션 원본 시각, 수신 시각과 고유 ID를 유지하며 양쪽 카메라가 각각 갱신되어야 새 쌍으로 사용한다.

관측 장애 주입은 실제 Gazebo 영상의 메타데이터에 지연·누락·중복·순서 역전을 적용한다. 지연·누락은 같은 관측의 `freshUsable=true`에서 `expiredUsable=false`로 바뀌는지 확인한다. 영상 모델이 `hold`를 선택한 경우에도 이 시각 검사를 독립적으로 남긴다. 두 유효 관측이 명령을 선택하는 양성 대조와 만료 후 차단은 단위 테스트에서도 확인한다.

출력 기록의 `driver_write`는 공통 실행기가 해석하는 가상 드라이버 이벤트다. `simulation=true`와 `outputMeaning=gazebo_velocity_command_publication`을 함께 기록한다. `actuatorEvidence`에는 요청 속도와 Gazebo 관절 속도, 발행 시각과 확인 시각이 들어간다. 가상 명령의 한 번 발행 후 실제 엔진 상태를 기다리며, step 응답이 누락된 경우 원래 목표 시각 도달을 확인한다. step 명령을 자동 재전송하지 않는다.

현재 Gazebo 입력은 속도 명령 방식이다. Gazebo가 제공하는 `JointController`의 속도 모드 계약을 사용한다. [Gazebo Harmonic JointController](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointController.html)

# Gazebo에서 정책과 bounded 명령 연결 검증

[로봇 시각화](robot-visualization.md) · [실험 파이프라인](experiment-pipeline.md)

`run_gazebo_policy.py`는 Gazebo 두 카메라의 원본 시각과 RGB 영상을 기존 `RelativeResponsePolicy` 관측기에 전달한다. 실행에는 `Catalog`, `VisualControl`, `run_actions`, `BoundedActionExecutor`를 사용한다. 계획의 `maxAge`, `maxSkew`, `minDispatchVisualReserve`를 적용하며 새 관측 두 쌍, 명령 ID와 종료 기록을 검사한다.

기본 장면의 카메라 자세·분홍 물체 위치·관절 속도 계수는 가정값이다. 기본 장면에 실제 고정 정책을 적용한 첫 검증에서는 양안 특징이 성립하지 않아 `hold_or_uncommissioned`로 멈췄다. 아래 영상 정책 개발 장면은 관측 가능한 가상 시작 조건을 제공한다. 접근·닫기·들기의 연속 성공은 미검증이며 카메라와 턱끝 보정, 접촉 모델의 별도 평가가 필요하다.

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

`--max-actions`의 기본값은 0이며 카메라 관측만 정책에 전달한다. 앞선 가상 명령 계약 검사는 두 실행 예시 모두 수행한다. 가상 속도 크기는 기본 `0.001 rad/s/PWM`이며 `--coefficient`에 유한한 양수로 지정한다. 표준 URDF의 pitch 양의 각도가 상승하는 축 정의에 맞춰 M3의 계수 부호만 음수, 나머지 모터는 양수를 적용한다. 실물 명령의 M3 `up`은 음의 PWM, `down`은 양의 PWM이므로 이 변환이 필요하다. 포트 API는 별도 모델을 위한 사용자 지정 부호 계수를 계속 지원한다. 이 방향 매핑과 속도 크기의 동역학 보정은 별개이며, 실제 PWM·토크·하중 반응을 비교하려면 별도 계측으로 크기를 보정해야 한다.

M4의 `shoulder` 명령은 현재 두 Gazebo 포트 모두 `round(255 * percent / 100)`을 일정한 가상 속도로 변환하고 목표각을 통과하면 종료한다. 실물은 `motorDefaultSpeed`를 기준으로 출력을 정하며 램프·감속·선행 정지·600ms 정착·추가 보정을 거친다. 따라서 같은 `percent`와 `durationMs`를 전달해도 실제 출력과 종료 과정이 같지 않다. 속도 계수 하나를 맞추는 것으로 이 차이를 교정했다고 할 수 없으며, 가상 M4의 목표 도달을 실물 들기·내려놓기의 지원 근거로 사용하지 않는다. 실물 비교에는 먼저 기준 출력과 제어 단계의 차이를 명시하고, 별도 관측으로 검증해야 한다.

출력 폴더는 새 경로여야 한다. `MOTIONBRAIN_GAZEBO_DIR`에 절대 경로를 지정하면 다른 `.local` 실험 폴더를 `/output`에 연결할 수 있다. 컨테이너는 `network_mode: none`, 별도 Gazebo partition으로 시작하고 서버 종료까지 같은 진입점이 관리한다.

## 영상 정책 개발 장면

`--visual-development-scene`은 가상 받침 높이 100mm, 외부 카메라 시점, 집게 카메라의 방향과 높이 60mm, 전완 녹색 표식 두 개, 가상 분홍 물체의 위치와 발광 재질을 지정한다. 영상에서 특징점을 찾도록 구성한 개발 조건이며 실물 카메라 보정값은 없다. 원래 고정 정책·모델·검출기를 그대로 사용한다.

큰 회색 원통은 이 옵션이 추가하는 시험용 받침이며 원래 로봇 URDF의 부품이 아니다. 정책 월드 생성기는 표시용 위치 제어기를 제거하므로 기존 `display-pose.json` 자세도 자동 적용하지 않는다. 현재 공통 SDF에서는 관절 0에서 시작해 상완이 수평으로 보인다. 또한 `tool0`에 지정한 가상 카메라 센서의 위치·방향은 외형에 그린 카메라 렌즈의 장착 보정값이 아니다. 이 장면의 영상과 명령 결과는 정책 입출력·정지 계약을 확인하는 데 사용하며, 현재 실물 자세 재현이나 거리·접촉 검증으로 해석하지 않는다.

실물과 비교할 때는 시작 관절 자세, 카메라 좌표계, 물체와 탁상 위치를 별도로 확인해야 한다. Gazebo 포트의 어깨각 `180 + degrees(shoulder_pitch_joint)`도 가상 좌표 정의이며 실측 센서 영점 보정이 아니다. 기존 표시 자세를 사용했을 때 들기 목표가 현재각보다 낮아 후보에서 제외되면 그 결과를 보존한다. 닫기·들기에 진입시키기 위해 목표각이나 영점을 임의로 바꾸지 않는다.

```bash
python3 tools/visualization/gazebo_policy_world.py \
  --source .local/visual-tools/world.sdf \
  --output .local/gazebo-policy-development/world.sdf \
  --visual-development-scene
MOTIONBRAIN_GAZEBO_DIR="$PWD/.local/gazebo-policy-development" \
  docker compose -f tools/visualization/compose.gazebo-policy.yaml run --rm policy \
  --output /output/first-command \
  --plan /workspace/.local/gazebo-policy/plan.json --max-actions 1
```

이 옵션의 월드 중력은 0이다. 기존 Bullet 표시 모델은 중력이 있는 상태에서 0 속도 명령에도 손목이 약 −0.015rad/s로 움직였으므로, 시각 정책 연결의 개발 조건으로 중력 보상을 명시한다. 접촉·하중·유지 성능은 중력이 있는 별도 모델로 평가해야 한다. 접촉 모델 생성기는 유한한 `[0, 0, z<0]` 중력만 허용하며 무중력·상향·비스듬한 중력을 거부한다. 원본 중력의 크기는 유지하고 생성 명세에 기록한다.

비영 가상 속도 명령의 추종 확인은 절대 오차 `1e-4 rad/s`와 요청 크기의 1% 중 작은 값을 한도로 사용한다. −0.12rad/s 요청의 실제 엔진 응답 −0.11995346rad/s에서 확인한 약 0.04%의 수치 오차를 수용하면서, 작은 요청에서 실제 속도 0이 통과하는 것을 막는다. OFF 속도와 OFF 이후 50ms 변위의 한도는 각각 `1e-5 rad/s`, `1e-5 rad`이다. 정책의 영상 신선도·선택 기준과 실물 출력 한도는 이 가상 속도 허용오차와 독립적이다.

정책 명령이 확인된 종료에 도달하면 추가 명령 없이 새로운 관측 두 쌍을 기록한다. 각 쌍의 양쪽 카메라 원본 시각이 OFF 이후여야 하며, 각각 기존 신선도·카메라 시각차 기준도 통과해야 한다. 수신 지연으로 뒤늦게 도착한 OFF 이전 영상은 건너뛰고, 유효하지 않은 새 쌍이나 제한 시간 내 미수신은 실패로 남긴다. 일반 접근 명령이 `timed_out`으로 종료되면 기존 `run_actions` 계약에 따라 실행을 마친다.

## 결과와 시각 계약

`result.json`은 명령 계약 검사, 정책 결정과 실행 결과, 관측 장애 주입 결과를 포함한다. `decisions.jsonl`과 `actions.jsonl`은 진행 중에도 추가 기록한다. 프레임마다 시뮬레이션 원본 시각, 수신 시각과 고유 ID를 유지하며 양쪽 카메라가 각각 갱신되어야 새 쌍으로 사용한다.

관측 장애 주입은 실제 Gazebo 영상의 메타데이터에 지연·누락·중복·순서 역전을 적용한다. 지연·누락은 같은 관측의 `freshUsable=true`에서 `expiredUsable=false`로 바뀌는지 확인한다. 영상 모델이 `hold`를 선택한 경우에도 이 시각 검사를 독립적으로 남긴다. 두 유효 관측이 명령을 선택하는 양성 대조와 만료 후 차단은 단위 테스트에서도 확인한다.

출력 기록의 `driver_write`는 공통 실행기가 해석하는 가상 드라이버 이벤트다. `simulation=true`와 `outputMeaning=gazebo_velocity_command_publication`을 함께 기록한다. `actuatorEvidence`에는 요청 속도와 Gazebo 관절 속도, 발행 시각과 확인 시각이 들어간다. 가상 명령의 한 번 발행 후 실제 엔진 상태를 기다리며, step 응답이 누락된 경우 원래 목표 시각 도달을 확인한다. step 명령을 자동 재전송하지 않는다.

현재 Gazebo 입력은 속도 명령 방식이다. Gazebo가 제공하는 `JointController`의 속도 모드 계약을 사용한다. [Gazebo Harmonic JointController](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointController.html)

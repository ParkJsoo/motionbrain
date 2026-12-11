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

## 사진 근거가 있는 근사 배치

`--layout`은 초기 5관절 자세, 외부 카메라의 월드 좌표, 집게 카메라의 `gripper_link` 좌표와 시야각, 물체 위치·크기를 명시적으로 입력한다. 로봇은 원래 바닥에 두며 임의 받침을 추가하지 않는다. 사진의 팔 방향과 배터리함 방향을 함께 대조하고, 근접 센서는 `tool0`의 임의 높이 대신 집게 링크의 장착 위치에 둔다. 실제 사진에서 추정한 자세·시점은 정확한 거리·접촉 보정과 구분한다.

```bash
python3 tools/visualization/gazebo_policy_world.py \
  --source .local/visual-tools/world.sdf \
  --output .local/gazebo-layout/world.sdf \
  --layout .local/gazebo-layout/layout.json --engine-deadline
```

배치의 `schemaVersion`은 `motionbrain.gazebo_layout.v1`이다. `initialJoints`는 다섯 관절의 rad 값, 각 카메라는 `frame`, 6개 `pose` 값(x·y·z는 m, roll·pitch·yaw는 rad), `horizontalFov`를 요구한다. `object`는 월드 `pose`와 3개 `size` 값(m)을 요구한다. 출처 `evidence`와 `calibrationStatus=uncalibrated`, `calibrated=false`, `controlEligible=false`, `trainingEligible=false`를 기록해야 한다. 원본 관절 한도를 넘는 사진 추정값을 자동으로 잘라 넣거나 한도를 늘리지 않는다. 한도 내 근사값을 사용했다면 원래 추정과 영상 잔차를 별도로 보존한다.

`nearCamera.alignVisuals=true`를 지정하면 원본 URDF의 이름·위치·형상과 대응하는 카메라 기판·덮개·렌즈 세 외형을 센서와 같은 프레임으로 정렬한다. 지지대와 로봇 원본 URDF는 유지한다. 외형이 다른 원본을 추측해 바꾸지 않고 거부한다.

배치 초기화는 `--engine-deadline`의 단일 출력 시스템에서 수행하며 기존 개발 장면 옵션과 섞지 않는다. 첫 비영 출력 전에 초기 5관절의 실제 엔진 위치를 확인해야 한다. 초기화 실패·부분 적용·위치 불일치에서는 출력을 허용하지 않는다. 배치를 적용한 정지 영상과 관절값을 먼저 확인한 뒤 정책을 평가한다. 위치를 시뮬레이션 좌표로 맞춘 사실만으로 영상 검출·닫기·들기 성공을 보장하지 않는다. 초기 위치 일치와 이후 정지 유지는 별도 검사다. 중력이 있는 근사 모델에서 영속도 요청에도 작은 표류가 발생하면 기존 OFF 기준에 따라 `ready=false`를 유지한다. 배치 렌더링을 위해 중력을 지우거나 OFF 한도를 완화하지 않는다.

## 영상 정책 개발 장면

`--visual-development-scene`은 외부 카메라 시점, 집게 카메라의 방향과 높이 60mm, 전완 녹색 표식 두 개, 가상 분홍 물체의 위치와 발광 재질을 지정한다. 임의의 받침과 로봇 높이 이동은 제거했다. 영상에서 특징점을 찾도록 구성한 개발 조건이며 실물 카메라 보정값은 없다. 원래 고정 정책·모델·검출기를 그대로 사용한다.

과거 생성 장면의 큰 회색 원통은 시험용 받침이었으며 실제 로봇 부품이 아니다. 기존 산출물은 원본 기록으로 보존하지만 새 생성 장면에는 포함하지 않는다. 배치 입력이 없는 정책 월드는 표시용 위치 제어기를 제거하므로 `display-pose.json` 자세가 자동 적용되지 않고 관절 0에서 시작한다. 이 이전 개발 옵션의 `tool0` 카메라 역시 실제 장착 보정값이 아니다. 이 장면의 영상과 명령 결과는 정책 입출력·정지 계약을 확인하는 데 사용하며, 현재 실물 자세 재현이나 거리·접촉 검증으로 해석하지 않는다.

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

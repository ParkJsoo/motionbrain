# 시각 행동 기록 수집기

[시각 행동 학습 설계](visual-action-learning.md) · [운영](../OPERATIONS.md)

명령 하나와 그 전·중·후 원본 프레임, 실행 응답, 실제 출력 기록을 같은 행동 ID로 묶는 최소 수집 코어다. **합성·저장 입력 감사에 더해 Mac 연속 영상·특징점 추적·M2 제한 실행 연결을 구현했다.** 공개 단발 CLI의 통합 계약은 모의 입력으로 검사했다. 별도 M2 반복 실행기에서는 실물 관측·수집을 거쳐 [첫 32개 행동 예측 학습·평가](evidence/2026-10-31-first-action-prediction.md)를 완료했다. 공개 단발 CLI는 예측 기반 실물 제어에 연결하지 않았다.

기존 물체 박스·필수 M4 실측 계약과 다른 `motionbrain.visual_action_session.v1`을 사용한다. M4 센서값이나 물체 검출 결과 없이도 팔 영상을 기록할 수 있다. 기존 수집·학습 도구의 조건이나 적격 판정은 바꾸지 않는다. 수집기 원본 결과의 `trainingEligible=false`, `controlEligible=false`는 유지한다. 이후 별도 투영 방향 데이터 심사에서 32개를 수용했으며, 기존 M4·물체 박스 계약의 적격 판정을 소급 변경한 것은 아니다.

관절을 골라 기록·재생하는 사용자 화면은 [수동 수집](manual-data-collection.md), 촬영별 첫 프레임과 센서 GET을 결합한 선택적 등록은 [감독 수집의 보정 경로](arm-calibration.md#촬영별-첫-프레임-기준-등록)에 설명한다. 각 경로의 관측 계약·적격 판정을 자동으로 합치지 않는다.

## 장치 없이 실행하기

Python 표준 라이브러리와 저장소 모듈만 사용한다. 카메라 권한, 네트워크, 영상 라이브러리 설치, 모델 가중치가 필요하지 않다. 출력은 항상 새 디렉터리로 지정하며 기존 실행을 덮어쓰거나 재개하지 않는다.

```sh
# 작은 합성 BGRA 프레임과 가상 명령·응답을 기록하고 검사
python3 tools/collect_visual_actions.py dry-run --output-dir .local/visual-actions/demo
python3 tools/collect_visual_actions.py audit .local/visual-actions/demo

# 결과 불명도 실패 자료로 보존. 이 예제와 감사의 종료코드는 2
python3 tools/collect_visual_actions.py dry-run --scenario unknown_result --output-dir .local/visual-actions/unknown
python3 tools/collect_visual_actions.py audit .local/visual-actions/unknown

# 전체 입력 형식을 담은 합성 예제 생성 → 저장 자료 재생
python3 tools/collect_visual_actions.py example --output-dir .local/visual-actions/example
python3 tools/collect_visual_actions.py replay --bundle .local/visual-actions/example/bundle.json --output-dir .local/visual-actions/replayed

python3 -m unittest discover -s tests -p test_visual_action_collection.py
```

예제의 PWM·시간·모터·영상 크기는 소프트웨어 검사용 값이며 실물 실행 계획이 아니다. `complete`, `no_motion`, `missing_after`, `unknown_result`, `controller_failed`, `missing_frame`, `corrupt_frame`, `interrupted`를 합성 시나리오로 제공한다. 명령을 보내는 옵션은 없다.

정상 기록·감사는 종료코드 0, 실패·불완전 기록·감사 오류는 2, 실제 사용자 중단은 130이다. 합성 `interrupted` 시나리오는 이미 끊긴 이벤트 목록을 재생하므로 2를 반환한다. `recordingComplete=true`는 기록 형식과 원본의 연결이 완결됐다는 뜻이며, 작업 성공·영상 정착·학습 적격을 뜻하지 않는다. `no_visible_motion`도 삭제하지 않고 정상 관측 결과로 보존한다.

## 저장 구조와 영상 구간

| 파일 | 내용 |
| --- | --- |
| `session.json` | 세션·구도·카메라 스트림·두 시계의 ID, 영상 형식, 유한 저장 예산 |
| `raw/*.json` | 받은 원본 이벤트. 잘못된 ID·시각·해시도 진단을 위해 보존 |
| `frames/*.bgra` | 원본 BGRA 바이트. 원본 해시와 저장 후 해시를 비교 |
| `events/*.json` | 연속된 영속 이벤트와 원본 파일의 경로·SHA-256·바이트 수 |
| `summary.json` | 시도 분모, 요청/실행 결과, 프레임 구간, 실패 사유와 적격 상태 |

구간 추출은 재인코딩한 MP4가 아니라 **원본 프레임을 참조하는 순서 있는 목록**이다. 각 프레임의 PTS, 호스트 수신 시각, 특징점과 원본 경로를 유지한다.

- `before`: 명령 전송 의도 기록보다 먼저 호스트에 도착한 프레임.
- `during`: 전송 의도부터 실행 결과 수신까지 도착한 프레임. 실제 모터 동작 시간과 같지 않다.
- `after`: 종료 응답과 소프트웨어 출력 OFF를 확인한 이후 도착한 프레임.
- `unresolved`: 결과 불명 또는 미전송 결과를 받은 뒤의 관찰. 출력 종료 후 영상으로 해석하지 않는다.

**호스트 수신 순서는 광학 노출 순서의 증명이 아니다.** 지연된 프레임이 종료 응답 뒤에 도착할 수 있다. 카메라 PTS와 제어기 밀리초는 원래 시계 영역을 유지하고, 서로 직접 빼거나 광학 노출 시각으로 변환하지 않는다. 카메라 스트림·구도·시계 ID 변경, PTS 반복·역행·epoch 변경은 새 세션으로 다룬다. 소프트웨어 OFF와 `settlingObservation`의 관찰 선언은 물리 정착 인증이 아니다.

## 생산자 입력 계약

전체 JSON 예제는 위 `example` 명령으로 생성한다. 번들은 `session`과 `events`를 가지며, 각 항목은 `event`와 번들 디렉터리에 상대적인 `imagePath`다. 영상이 없는 이벤트의 `imagePath`는 null이다. 절대경로·상위 경로·심볼릭 링크를 통해 원본을 가져오지 않는다. 실패한 재생에서 아직 읽지 않은 꼬리는 수집 폴더에 복사되지 않으므로 입력 번들도 원본으로 보존한다.

세션에는 다음 필드를 명시한다.

| 필드 | 의미 |
| --- | --- |
| `schemaVersion` | `motionbrain.visual_action_session.v1` |
| `mode` | `synthetic` 또는 `offline_import`. 선언만으로 실물 출처를 인증하지 않음 |
| `sessionId`, `viewId`, `streamId` | 한 수집 세션·고정 구도·카메라 스트림의 식별자 |
| `hostClockId`, `sourceClockId` | 이벤트 수신의 호스트 단조 시계와 원래 카메라 PTS 시계 |
| `width`, `height`, `rowBytes` | BGRA8 원본 형식. 패딩을 포함해 `rowBytes × height` 바이트를 저장 |
| `videoMirrored`, `videoRotationAngle`, `cameraViewFixed` | 생산자가 확인한 영상 방향·구도 선언 |
| `maxAttempts`, `maxFrames`, `maxDurationSeconds` | 수집기의 유한 처리 예산. 모터 실행 허용 범위와 다름 |

한 세션은 최대 100시도·10,000프레임·이벤트 시각 기준 3,600초, 한 원본 프레임은 최대 32MiB다. 더 작은 예산을 지정할 수 있다. 파일 저장은 동기식이므로 실시간 고해상도 연속 저장 처리량을 보장하지 않는다. BGRA 외의 영상·압축 파일 자동 디코딩은 제공하지 않는다.

모든 이벤트는 `type`, `at`(호스트 단조 시계의 초), `hostClockId`, `actionId`를 포함한다.

| 이벤트 | 추가 필드·역할 |
| --- | --- |
| `begin` | `episodeId`, `startPoseId`, `request`. 요청의 `commandId`와 `actionId`가 같아야 함 |
| `frame` | `frameId`, `viewId`, `streamId`, `sourceClockId`, `pts`, `timestampSemantics`, `pixelFormat`, `sha256`, `features` |
| `dispatch` | 실제 전송 직전에 생산자가 남길 의도. 이 수집기는 전송하지 않음 |
| `result` | `executionState`, `record`, `baselineOutputs`, `outputLog`. 요청과 응답·출력 연결을 검사 |
| `end` | `motionObservation`: `observed`/`no_visible_motion`/`unknown`, `settlingObservation`: `observed_still`/`unverified` |
| `failure` | `reason`: 실패 코드. 예: `camera_disconnected`. 주소·토큰·임의 예외 문자열을 넣지 않음 |

`request`는 기존 제한 행동 API의 필드를 그대로 쓴다. non-M4는 부호 있는 PWM·요청 지속시간, M4는 목표각·출력 비율·시간 한도이며 서로 바꾸어 해석하지 않는다. `result`의 `known_terminal`은 실제 명령과 일치하는 종료 응답을 요구하고, 출력 기록의 누락·순번·OFF를 검사한다. 같은 제어기 부팅 ID에서 실행 ordinal과 출력 sequence를 재사용하지 않는다. 제어기 32비트 시각의 정상 wrap과 역행을 구분한다.

프레임의 `pts`는 정수 `value`, 양의 정수 `timescale`, `epoch`를 가진다. `timestampSemantics`는 `presentation_time`, `pixelFormat`은 `BGRA8`이다. `features`는 빈 배열도 가능하다. 각 점은 `id`, 픽셀 좌표 `x`/`y`, `visible`, 0–1 `confidence`를 가진다. 가려진 점은 `visible=false`, 좌표는 null로 남긴다. 수집기가 점을 자동 검출하거나 가려진 좌표를 복원하지 않는다.

모든 시도는 세션 ID를 `leakageGroup`으로 유지하고 시작 자세·에피소드를 보존한다. 향후 학습 시 연속 영상이나 같은 세션을 무작위 프레임 분할하지 않는다. 실제 출력 trace·종료 응답·사후 영상은 예측 정답/검증 근거이며 사전 입력에 넣지 않는다.

## 실패와 중단

진행 순서는 `begin → before frame → dispatch → during frame → result → after frame → end`다. 각 구간에 여러 프레임을 받을 수 있다. ID 중복·시계 불일치·해시 오류·잘못된 입력은 원본을 남기고 추가 입력을 중단한다. 시도 분모는 영속화된 유효 `begin`의 수이며 거부된 입력은 별도 `errors`로 남는다.

정상 형식의 실패/결과 불명 응답이나 `failure` 이벤트는 **다음 명령을 막되 현재 시도의 후속 관찰·종료 기록은 받는다.** 결과 불명 뒤 영상은 `unresolved`에 들어간다. 종료 후 새 시도를 이어가지 않으며 재전송·자동 원점 복귀·실행 재개는 없다.

저장 오류가 나면 후속 입력을 거부하고 남은 파일을 검사한다. 전송 의도 후 프로세스가 죽고 종료 응답이 없으면 `outcome_unknown`으로 남는다. 시작 로그만 있고 종료 로그가 없으면 감사는 미완료로 보고한다. 감사는 원본 바이트·해시와 이벤트를 재생해 요약을 비교하며 파일을 수정하거나 동작을 재개하지 않는다. 해시는 우발적 손상을 검사하는 수단이지 모든 파일을 함께 변조한 경우의 출처 인증은 아니다.

## 실물 연결의 경계

`VisualActionCollector.record(event, pixels)`가 생산자 연결 지점이다. `LiveActionSession`은 전송 의도를 영속화한 뒤 기존 실행기가 명령 하나를 보내도록 연결한다. 호출은 한 소유자가 순서대로 수행하며, 카메라 수신 시각을 저장 완료 시각으로 다시 찍지 않는다. 실행기의 저널·확인·신선도 검사·취소 경로는 별도 책임이다. 수집기의 실패 기록이 실제 모터를 정지시키지는 않는다.

현장에서 먼저 고정 구도·자세·관측점을 확인하고, 아래 무출력 관측으로 연결을 검증한다. 출력/시간·시도수·관측 지연·정착 기준을 확인한 후 실물 수집을 진행한다. 이 단계 전에는 합성 테스트 통과를 실물 실행 준비 완료나 행동 모델 성능으로 표현하지 않는다.

## M4 전체 기한의 통합 검증

M4의 `durationMs`는 명령 수락부터 종료까지의 **전체 경과시간 한도**다. 초기 구동뿐 아니라 선행 정지, 600ms 정착, 필요한 보정과 재정착도 이 한도 안에 들어가야 한다. 누적 비영 출력 시간으로 해석하지 않는다. 전체 기한을 늘리면 보정 출력이 추가될 수 있으므로 정착 대기만 늘리는 변경이 아니다. `elapsedMs`·`overrunMs`도 종료 기록의 시간이며, 비영 출력의 지속시간은 드라이버 원장에서 따로 계산한다.

[M4 통합 시험](../tests/test_bounded_shoulder_native.py)은 실제 `ShoulderAngleController`, bounded service/executor, 모터 램프와 ESP 기한 코드를 함께 컴파일한다. 센서·시계·하드웨어 입출력과 다른 제어기는 가짜이며, 생성한 제어기 JSON을 호스트의 요청·종료 기록·출력 원장 검증으로 다시 확인한다. 모터 기본 속도 100과 실제 `RobotArm`의 출력 비율 변환을 사용한다.

근접 상승에서는 초기 각도 오차가 1.5° 이하일 때 추가 선행량을 0°로 두고, 1.5–2.4°에서 선행량을 연속적으로 늘려 2.4° 이상에서 기존 0.9°를 유지한다. 기존 0.35° 정지창과 선행량이 겹쳐 시작 위치에서 곧바로 정착에 들어가는 경우를 줄이는 소프트웨어 변경이다. 하강 선행량, 출력 비율과 램프, 600ms 정착, 상승 보정 종료 검사 기준 500ms(실제 출력시간은 센서·루프 시점에 따라 달라짐), 기본 하강 보정 35%, 기한·안전 검사는 그대로다. 기존보다 초기 출력이 길어질 수 있으며, 실측의 작은 반응 원인이나 수정 후 실물 효과가 확정된 것은 아니다.

```sh
python3 -m unittest tests.test_bounded_shoulder_native -v
```

16개 테스트에서 합성 제어 조건 28개와 응답 변조를 사용해 다음을 확인한다.

- 근접 상승은 0.35° 정지창 전까지 출력을 유지하고 교차 후 OFF·600ms 정착을 거쳐야 성공한다. 1.5°·2.4° 경계의 양쪽과 경계값, 오버슈트 후 역보정, 센서 고장·취소·기한 종료 및 종료 후 재출력 차단도 확인한다.
- 시험에서 기록한 LEDC duty와 램프를 입력으로 하는 무관성 합성 응답(PWM 1당 0.03°/s, 센서 양자화 360°/4096)은 같은 2초 한도 안에서 목표 도달과 정착을 확인한다. 이 상수는 실물에서 맞춘 값이 아니다. 반대로 센서가 1 count만 움직인 뒤 정체하면 기존 `NO_PROGRESS`로 비성공 종료한다.
- 같은 센서 입력에서 짧은 전체 기한은 재정착 도중 `timed_out`, 충분한 기한은 목표 도달과 정착 확인 후에만 `completed`가 된다.
- 무반응 상태에서는 긴 기한이 추가 보정을 허용해도 성공하지 않는다. 기본 하강 보정의 35% 설정도 유지한다.
- 초기 100% 구동의 실제 PWM 램프와 이후 75% 보정·재정착을 연결한다. 반환된 ID·목표·출력·기간·부팅 ID는 응답에서 기대값을 만들지 않고 고정 요청과 대조한다.
- 정확한 기한과 늦은 제어 루프에서 타이머가 출력을 끊는다. 종료 기록 지연은 `overrunMs`에 남기며 정상 완료로 바꾸지 않는다.
- 150ms 제어 갱신 제한, 취소·STOP·센서 오류·안전 차단, 중복 ID·변경된 중복 요청, 시계 wrap과 종료 후 재출력 차단을 검사한다.

시험의 각도·1150/2000ms 등의 값은 분기 검증용 입력이다. 실제 동작의 내부 단계 재현, 마찰·하중 모델, 다음 실물 실행 프로필 또는 양방향 집기 성능의 근거가 아니다. 제어기 API·출력 한도·전체 기한의 의미는 유지하며, 기존 `timed_out`·`outcome_unknown` 기록도 보존한다.

양안 실행기의 `allow_rolled_history=True` 경로는 이미 마지막에 읽는 `/collection_status`로 M4의 현재 상태도 확인한다. 전체 `/status`의 안전·설정·센서 flags·관절 범위 검사는 유지하고, **20ms age 상한은 더 나중의 compact 응답에서 검증**한다. 같은 부팅 ID·ARMED·5축 OFF·출력 cursor가 먼저 확인돼야 하며, compact 자체의 센서 flags·비활성 상태·age·각도가 유효해야 한다. 현재 각도와 목표에는 전체 상태에서 확인한 soft limit을 적용한다. 추가 GET이나 읽기 재시도, 시간 한도 연장은 없다. nonrolled 경로의 기존 20ms 검사는 그대로다.

두 응답의 원본·해시·호스트 수신 시각은 `m4PreflightEvidence`로 분리해 보존한다. 미제출·종료 불명확·알려진 종료 모두 해당 명령의 증거를 유지하며, 앞 응답의 age를 뒤 값으로 덮어쓰지 않는다. [compact M4 회귀](../tests/test_m4_compact_preflight.py)는 full26/compact20 허용과 full20/compact21 거부, 결측·안전 오류·범위·부팅/출력 증명 불일치 및 원장 보존을 확인한다. 이 소프트웨어 검증은 촬영 중 신선도나 다음 실물 동작의 성공을 보장하지 않는다.

## 유한 M2 관측 파일럿

`tools/run_visual_action_pilot.py`는 기본적으로 계획 파일과 네이티브 도구의 SHA-256만 검사한다. `--observe-only`는 새 카메라 수집을 시작하지만 모터 포트를 만들지 않는다. `--execute`는 같은 카메라 경로와 기존 제한 행동 실행기를 연결하며, 계획 전체의 해시·제어기 주소·새 출력 디렉터리·영속 저널을 명시해야 한다. 자동 ARM·재시도·원점 복귀·학습은 없다. 출력과 저널은 `.local/`에 보관한다. 같은 제어기의 저널을 새 실행마다 초기화하지 않는다.

```sh
# 카메라를 열지 않는 빌드와 계획 검사
bash tools/macos/build_camera_probe.sh .local/tools/mac-camera-stream
pio run -e esp32dev_m2_visual_pilot
python3 tools/run_visual_action_pilot.py --plan <plan.json> --helper <mac-camera-stream>

# 각 촬영/구동 범위를 확인한 후에만 사용. 출력 디렉터리는 매번 새 경로.
python3 tools/run_visual_action_pilot.py --plan <plan.json> --helper <mac-camera-stream> \
  --observe-only --confirm-plan-sha256 <plan-sha256> --output-dir .local/visual-actions/observation-01

# ARM 전에 같은 영속 저널과 새 계획 ID로 검사. 차단 시 촬영/ARM을 진행하지 않는다.
python3 tools/run_visual_action_pilot.py --plan <plan.json> --helper <mac-camera-stream> \
  --check-journal --journal .local/visual-actions/commands.sqlite

# 런타임 인증정보는 MOTIONBRAIN_HTTP_TOKEN 환경변수로만 전달.
python3 tools/run_visual_action_pilot.py --plan <plan.json> --helper <mac-camera-stream> \
  --execute --confirm-plan-sha256 <plan-sha256> --controller-url <controller-url> \
  --output-dir .local/visual-actions/pilot-01 --journal .local/visual-actions/commands.sqlite
```

계획 스키마는 `motionbrain.visual_action_pilot.v1`이며 정확한 필드와 범위는 `learning/visual_action_live.py:validate_plan`에 둔다. `request`는 기존 계약을 사용한다. `camera`에는 장치·세션·구도 ID, 크기·반전·회전, 프레임/시간/바이트 한도, 샘플 주기와 최대 프레임 나이를 지정한다. `points`는 `{id,x,y,reference}` 배열로 최소 두 이동점과 한 고정 기준점을 포함한다. `beforeSeconds`, `afterSeconds`, `maxTravelPx`, `referenceLimitPx`, `maxDispatchLagSeconds`, `helperSha256`, `startPoseId`도 필수다. 예시 구조는 합성 입력만 포함한 `tests/test_visual_action_live.py:plan`을 참고한다. 실제 부팅 ID·구도·좌표는 해당 현장 상태로 정한다.

- 카메라 한도: 2–15초, 최대 600프레임·2GiB 원본 BGRA, 크기 최대 1920×1080. 설정 FPS는 원래 카메라 프레임률을 바꾸지 않는 샘플링 상한이다. 샘플링으로 제외한 프레임과 드라이버가 드롭한 프레임을 구분하며 드롭은 중단한다.
- 호스트 기한: 첫 관측 준비 최대 32초, 카메라 프로세스 최대 47초와 별도 유한 종료 처리. 네이티브 시작 대기 30초·전체 45초. 지정 촬영 시간 뒤 프로세스 종료코드와 영속 terminal까지 확인한다.
- 실행 한도: 한 번에 M2 양수 PWM 1–180, 최대 1,500ms, 명령 하나. `WRIST_UP_IS_FORWARD=true`에 따른 논리적 위 방향이며 배선·자세에서 실제 방향은 확인해야 한다. 일반 램프를 유지하므로 요청 PWM과 실제 PWM trace는 다를 수 있다.
- `esp32dev_m2_visual_pilot`만 `/actions`를 켜고 `m2_up_pwm180_ms1500` 프로필을 광고한다. 호스트는 프로필·부팅 ID·ARMED·안전 센서·다른 출력 OFF를 확인한다. 일반 `esp32dev`의 `/actions` 기본 비활성은 유지된다. 이 프로필은 `/actions` 범위를 줄일 뿐 기존 수동 API까지 봉쇄하지 않는다. 다른 명령 소유자의 동시 사용을 피하고 실제 출력 이력을 검사해야 한다.
- 새 계획의 프레임 나이는 최대 0.5초이며 샘플 간격보다 최소 0.1초의 여유를 요구한다. 이것은 PTS와 호스트 시계 변환에 기반한 관측 가드이며 광학 노출 시각 보증이 아니다. 기존 광학 100ms·M4 20ms 계약을 바꾸지 않는다.
- 표식 없는 LK 추적은 수동 지정한 자연 모서리를 고정 ID로 추적한다. 왕복 오차 1px·영상 오차·경계·초기 질감을 검사하고 소실 시 임의 재탐색하지 않는다. `confidence` 0/1은 검사 통과 여부이며 보정된 확률이 아니다. 이동 한도·기준점 흔들림·추적 소실·영상 지연·저장 실패는 중단 신호를 보낸다. 영상 한도는 물리 충돌 방지 장치나 각도 제한을 대신하지 않는다.
- HTTP는 메인 스레드의 전체 요청 기한을 사용한다. POST/조회/취소 각각 최대 0.8초, 사전 확인의 세 GET은 전체 최대 2.4초다. 카메라 중단 신호는 진행 중 HTTP가 반환하거나 기한에 도달한 뒤 취소 요청으로 전달되므로 즉시 정지를 보장하지 않는다. 펌웨어의 1,500ms 종료와 호스트 취소는 별도 경로다. 취소 확인만으로 결과 불명을 성공으로 바꾸지 않는다.

실물 연결 기록은 `motionbrain.visual_action_session.v2`, `mode=live_observation`으로 구별한다. 원본은 `native-camera/`, 검증한 호스트 수신 근거는 그 아래 `host-ingress/`, 수집기 원본·감사 로그는 기존 구조로 남긴다. `at`은 호스트 생산자가 프레임을 받아 처리하기 시작한 시각이며 저장 완료 시각이 아니다. stdout 읽기·native callback·PTS를 따로 보존한다. 전·중·후 구간은 호스트 수신 순서 기준이며 광학 노출이나 실제 드라이버 작동 경계로 해석하지 않는다. 수집기 원본 복사 때문에 디스크 사용은 네이티브 BGRA 한도의 약 두 배와 메타데이터 여유가 필요하다.

무출력 관측은 행동 전이를 만들지 않고 원본과 `observation-result.json`만 남긴다. 실행 기록도 물리 정착은 자동 판정하지 않으며 `trainingEligible=false`, `controlEligible=false`를 유지한다. 저장 실패의 미완료 기록은 보존하고 별도 감사한다.

## 실행 저널 준비 검사와 명시적 해소

`--check-journal`은 제어기·카메라에 접근하지 않고 기존 저널을 읽는다. 결과 불명, 중단된 대기/예약, 이미 사용한 계획 ID가 있으면 종료코드 2와 차단 이유를 반환한다. ARM 전에 이 검사를 수행한다. `--execute`도 인증정보를 읽거나 카메라를 만들기 전에 검사하고, 독점 잠금을 얻은 뒤 다시 확인한다. 직접 `LiveActionSession`을 쓰는 경로도 촬영 시작 전에 검사한다. 저널 잠금·형식 검사 실패는 진행 불가로 처리한다. 존재하지 않는 파일은 최초 실행에만 빈 저널로 인식하므로, 기존 제어기에 새 경로를 지정해 차단을 우회하면 안 된다. 다른 호스트·직접 수동 입력은 파일 잠금으로 막을 수 없다.

`outcome_unknown`은 원본 결과로 계속 보존한다. 제한 행동 저널에만 별도 `action_resolutions` 근거를 추가해 **미래의 새 ID**를 허용할 수 있다. 기존 ID·원본 실행 결과·영상·수집 감사는 바꾸지 않으며 학습 가능 판정도 올리지 않는다. 기존 ROS M4 저널의 정책은 바뀌지 않는다. 같은 부팅에서 일치하는 종료 응답과 완전한 출력 이력, IDLE·5축 OFF·센서 정상·다른 제어 입력 없음이 확인될 때만 지원한다. 이후 다른 행동이 기록됐거나 부팅이 바뀌었거나 출력 이력이 유실됐다면 이 절차로 해소하지 않는다. OFF는 드라이버 쓰기 근거이며 물리적 정착이나 전원 분리 증명이 아니다.

관리 도구는 카메라·ARM·모터·취소·업로드를 호출하지 않는다. `status`는 읽기 전용이며 기존 `.local/` 저널만 받는다. `recover`는 정확히 검토한 상태 해시를 요구하고 중단된 `pending`/`validating`을 `not_sent`, `dispatching`을 `outcome_unknown`으로 기록한다. 원래 행과 새 행은 `action_history`에 함께 보존하며 결과 불명 차단은 유지한다. 실행 중 다른 결과 불명에 막힌 새 요청도 `not_sent` 이유를 즉시 영속화하여 나중에 다시 실행되지 않게 한다.

```sh
python3 tools/manage_action_journal.py --journal .local/visual-actions/commands.sqlite status
# 중단된 대기/예약이 있는 경우에만, 출력된 snapshotSha256와 행 내용을 검토 후 적용
python3 tools/manage_action_journal.py --journal .local/visual-actions/commands.sqlite recover \
  --confirm-snapshot-sha256 <reviewed-snapshot-sha256>

# 제어기 GET만 수행. 저널은 바꾸지 않고 새 비공개 디렉터리에 검토용 근거를 저장
python3 tools/manage_action_journal.py --journal .local/visual-actions/commands.sqlite prepare \
  --command-id <unknown-command-id> --controller-url <controller-url> \
  --output-dir .local/visual-actions/resolution-01
# 근거와 미래 새 ID 허용 범위를 명시적으로 확인한 후에만 적용
python3 tools/manage_action_journal.py --journal .local/visual-actions/commands.sqlite resolve \
  --evidence .local/visual-actions/resolution-01/resolution-evidence.json \
  --confirm-sha256 <reviewed-evidence-sha256> --controller-url <controller-url>
python3 tools/manage_action_journal.py --journal .local/visual-actions/commands.sqlite status
```

준비와 적용 때 각각 GET 5회를 수행한다. 요청별 전체 기한은 0.6초, 관측 묶음의 검증 한도는 4초이며 실패 시 자동 재시도하지 않는다. 준비·적용 각각 읽기 전후의 부팅 ID와 명령 수가 해당 종료 응답의 마지막 명령 번호와 일치해야 한다. 적용 직전 새로 읽은 종료 응답도 준비 근거와 같아야 한다. 해소·이력 테이블은 추가만 가능하며 수정·삭제를 거부한다. SHA-256은 검토한 내용과 행의 결합을 검사하며 출처 인증을 대신하지 않는다. 해소 후에도 새 실물 실행의 자세·여유 공간·현장 대기·횟수·촬영·출력 범위를 별도로 확인해야 한다.

## 고정된 점 그룹의 상대 관측 계산

`learning.visual_link_observation.CausalLinkObserver`는 이미 추적된 점으로 부모·자식 링크의 **2D 투영 상대 방향**과 현재까지의 관측 품질을 계산한다. 표준 라이브러리만 사용하며 영상 추적·카메라·네트워크·모터·학습을 시작하지 않는다. 기존 단발 실행기의 제어·적격 판정은 바꾸지 않는다.

관측 시작 전에 다음 여섯 그룹의 점 ID를 고정한다. 그룹마다 서로 다른 점 3–8개를 지정하고, 그룹 사이에 ID를 공유하지 않는다.

| 그룹 | 역할 |
| --- | --- |
| `background_a`, `background_b` | 팔 밖의 서로 다른 배경 패치. 카메라·장면의 이동 검사 |
| `parent_proximal`, `parent_distal` | 부모 링크 방향을 정의하는 두 패치 |
| `child_proximal`, `child_distal` | 움직이는 자식 링크 방향을 정의하는 두 패치 |

`observer.update(at, features)`에는 하나의 시간 영역에서 초 단위로 표현한 엄격히 증가하는 시각과 수집기의 `{id,x,y,visible,confidence}` 점 목록을 전달한다. 호출자는 같은 영상 구도·스트림·PTS epoch임을 확인해야 한다. 이 모듈에는 광학 노출이나 제어기 시계 변환 기능이 없다.

패치의 고정된 점 집합 중심을 사용해 자식 방향에서 부모 방향을 뺀다. 부모 링크가 움직이는 것을 전역 배경 이동으로 취급하지 않는다. 배경 이동은 두 외부 배경 그룹의 점마다 별도로 확인한다. 점 소실·낮은 신뢰도·패치 변형·링크 투영 길이 변화·시각 역행·과도한 프레임 간격이 발견되면 `valid=false`와 이유를 기록하고 해당 관측 인스턴스를 계속 무효로 유지한다. 점을 다시 보았다고 같은 에피소드에서 자동 복구하거나, 마지막까지 살아남은 점으로 앞선 결과를 다시 계산하지 않는다.

기본 품질 설정은 배경 점 이동 2px, 패치 내 점 사이 거리 변화 2px, 링크 투영 길이 변화 15%, 링크 최소 길이 20px, 신뢰도 0.5, 프레임 최대 간격 0.25초다. 신뢰도는 생산자가 제공한 검사값이며 보정된 확률로 해석하지 않는다. 설정은 관측용이며 물리 관절 범위·충돌 여유나 안전 정지 상한이 아니다. 크게 달라지는 원근·다른 구도에는 별도 표현 검토가 필요하다.

`stableWindow`는 현재까지 받은 0.75초 이상·최소 6표본에서 **각 패치의 점별 시간 지름 p90**이 모두 0.5px 이하일 때만 참이다. 영역 중심만 확인하지 않으므로 회전·양방향 움직임의 상쇄와 느린 누적 이동을 놓치지 않도록 검사한다. 이후 움직임이 보이면 현재 창은 다시 거짓이 되며 과거 결과는 변경하지 않는다. 최대 64프레임의 유한 창을 사용하고 한도를 넘으면 임의 표본 삭제 대신 품질 오류로 처리한다.

`stableWindow=true`는 과거 관측 창의 안정 후보일 뿐 미래 정착 보증이 아니다. 출력 OFF 이후 정착을 판단하려면 호출자가 창 전체를 OFF 확인 이후의 관측과 연결해야 한다. 모듈은 `trainingEligible=false`, `controlEligible=false`를 유지하며 오류 자체가 STOP 명령을 보내지는 않는다. 실제 수집기의 실행 가드·정지 경로 연결은 별도 구현·검증 대상이다.

공개 `PointTracker`/단발 `LiveActionSession`에 자동 연결하지 않았다. 기존 추적기는 최대 12점인 반면 이 계산기의 최소 입력은 18점이므로, 여섯 그룹을 보존하는 생산자 어댑터를 검증한 뒤 사용해야 한다. 점의 부품 소속과 가림을 확인하는 현장 검토도 필요하다. 별도 생산자 어댑터를 사용한 M2 실측은 위 실험 요약에 한정하며, 공개 단발 CLI의 자동 연결 검증으로 확대하지 않는다.

```sh
python3 -m unittest discover -s tests -p test_visual_link_observation.py
```

## Rerun 로컬 재생

`tools/export_visual_actions_rerun.py`는 닫힌 기록의 원본·해시를 감사한 뒤 영상·추적점·명령·결과를 `host_ingress` 시간축의 로컬 `.rrd`로 내보낸다. 제어기 부팅 ms와 카메라 PTS는 메타데이터로 보존하며 같은 시계인 것처럼 변환하지 않는다. 별도 GUI·서버·로그인·외부 전송을 시작하지 않는다.

```sh
# rerun-sdk가 별도로 준비된 환경에서만 실행. 출력 부모도 새 디렉터리여야 한다.
python3 tools/export_visual_actions_rerun.py .local/visual-actions/pilot-01 \
  --output .local/visual-actions/replay-01/view.rrd
```

이 수집기 형식의 내보내기 호출 계약은 모의 SDK로 검증했으며 실제 SDK·Viewer 연결은 미검증이다. 별도의 고정 평가 어댑터는 실제 SDK·Viewer에서 두 카메라와 예측·오차 재생을 확인했으며 [시각화 안내](robot-visualization.md#실제-고정-평가의-재생과-비교)에 사용법을 둔다. 한 어댑터의 검증을 다른 형식으로 확대하지 않는다. 도구가 없거나 연결이 지연돼도 원본 기록을 보존하고 관측을 막지 않는다. `.rrd`에도 원본 영상이 포함되므로 비공개로 취급한다. [Rerun 시간축](https://rerun.io/docs/concepts/logging-and-ingestion/timelines)과 [데이터 저장](https://rerun.io/docs/getting-started/data-in)을 따른다.

## M2 상대 방향의 첫 예측 실험

`learning/joint_collection.py`는 초기 계획 템플릿으로, 시작 자세 두 구간(A 7~10°/B 3~6°), 양방향, 요청 기간 700/900ms의 8조건을 네 논리 그룹에 배정한다. 목표 행동 32개와 자세 맞춤 행동을 구분한다. 각 조건의 맞춤은 최대 2회, 세션당 최대 16회로 제한하며 예산이 끝나면 추가 명령을 만들지 않는다. 이 모듈 자체에는 장치·카메라 접근이 없다. 투영 방향 구간과 픽셀 이동 검사는 물리 관절 한계나 충돌 방지를 보장하지 않는다.

논리 그룹 전체를 학습 16개·검증 8개·시험 8개로 나눈다. 실측에서는 보충 촬영을 원래 그룹에 유지했다. 같은 세션의 자세 맞춤이나 인접 프레임을 다른 분할로 보내지 않는다. 같은 날 같은 구도의 순차 세션 보류 시험이므로 다른 날짜·구도에 대한 일반화 시험으로 해석하지 않는다. 과거 표현 개발용 조사와 추적점 시험을 이 시험 세트에 섞지 않는다.

`learning/joint_prediction.py`는 명령 전 상대 방향·속도와 요청 방향·기간으로 명령 시작 4초 뒤의 투영 방향 변화를 예측한다. 실제 출력 로그와 동작 후 값은 입력에 사용하지 않는다. 선형 회귀와 세 릿지 후보의 정규화·적합은 학습 16개만 사용하고, 검증 오차로 후보 하나를 선택한다. 선택에 시험 라벨을 사용하지 않는다. 선택된 후보의 MAE·RMSE·편향·방향 정확도를 무변화·속도 유지 기준선과 비교한다. 적격 여부, 시도 분모와 실패 기록은 별도로 보존한다.

공개 수치 모듈의 회귀 테스트는 합성 자료를 사용한다. 별도 원본 심사를 거친 실제 32개에 이 예측 모듈을 적용한 [첫 결과](evidence/2026-10-31-first-action-prediction.md)는 완료했다. 이 공개 수집 경로 자체는 예측 기반 제어에 연결하지 않았으며, 별도 실행기의 [M2 모델 선택 단발 목표 접근](evidence/2026-10-31-first-model-goal-approach.md)과 구분한다. 실측 중 시작 구간을 A 7~12°/B 2~7°로 조정하고, 일부 구간의 맞춤 한도·촬영별 등록·정착 대기를 보완했다. 이는 공개 초기 계획 모듈의 기본값을 자동 변경하지 않는다. 일회용 반복 실행기·원본·모델·개별 운영 기록은 공개 트리에 포함하지 않는다.

# 로봇 모델과 학습 결과를 눈으로 확인하기

[문서 색인](README.md) · [프로젝트](../README.md) · [실물 보정](arm-calibration.md) · [학습 설계](visual-action-learning.md)

다섯 도구를 연결해 팔 모델과 저장된 실제 평가를 확인한다. RViz는 관절·좌표계, Gazebo와 MuJoCo는 같은 URDF에서 변환한 가상 팔, Rerun은 실제 평가의 두 카메라와 사전 예측·실측, W&B는 모델·기준선 지표를 담당한다. W&B의 로컬 지표 미리보기는 W&B 웹 대시보드와 구분한다. 이 기본 표시 연결에는 실물 제어·실시간 자세 추종·가상 데이터 수집·정책 학습을 포함하지 않는다. 아래의 Gazebo 정책 실행과 접촉 진단은 별도로 선택하는 경로다.

현재 카메라 영상·관측점·실측 M4를 계속 갱신하려면 별도의 [읽기 전용 실시간 표시](live-observation.md)를 사용한다. 아래 저장 평가 재생과는 다른 입력 경로이며, 실물 제어·학습·전체 팔 자세 추종을 수행하지 않는다.

## 저장 영상에서 M3 턱끝 비교

부위별 색은 `render_side`와 `render_near`가 원본의 색과 윤곽을 분석해 그린다. Rerun은 그 결과를 표시한다. 측면 표시와 M3가 녹색 표식 두 개를 찾으면 같은 검은 턱 윤곽 검출기를 쓰므로, 두 점이 겹쳐도 독립적인 검증이 되지 않는다.

[표식 비교 모듈](../learning/m3_marker_replay.py)은 동일한 측면 구도에서 녹색 두 점으로만 노란 성분의 탐색 창을 정한다. 두 점의 중점에서 노란 중심까지의 변위를 원본 픽셀과 표식 간격 단위로 남긴다. 정규화한 좌표의 첫 축은 왼쪽에서 오른쪽 녹색 점으로 향하고, 둘째 축은 화면에서 시계 방향으로 90도 회전한 축이다.

```python
from learning.m3_marker_replay import TipReference, compare

# 같은 부착 상태와 구도에서 시간순으로 검증한 정지 원본 4장과 별도 평가 영상
reference = TipReference.fit(idle_rgb_frames, view_id)
result = compare(test_rgb_frame, view_id, reference)
```

입력은 색칠 전 1920×1080 RGB 배열(`uint8`)이다. 호출부에서 촬영 출처·정지 상태·순서와 두 카메라의 시각을 확인한다. 기준 4장에서 표식에서 윤곽 끝까지의 정규화 벡터 중앙값을 고정한다. 평가 영상에서 그 벡터로 추정한 점과 실제 윤곽 끝의 거리가 2px 미만이고 노란 성분이 같은 턱 윤곽 안에 있어야 `agrees`가 참이다. 검은 윤곽을 채울 때는 노란 성분 전체를 제외해 어두운 노란 픽셀이 스스로 경계를 닫는 일을 막는다. 기준 영상의 재사용, 검출 실패, 경계 밖 픽셀은 별도 사유로 남긴다. 기준 4장이 모두 검증되지 않으면 기준 생성을 거부한다. 이때 `compare`에 `None`을 넘기면 관측값만 남고 일치로 집계되지 않는다.

이 값은 같은 화면에서의 기하학적 일치만 뜻한다. 자세나 부착 위치가 달라지면 투영 관계가 바뀔 수 있다. 하트 모양, 턱 가장자리, 고정점, 배경, 집게 위 영상과 실행 전 검사는 그대로 유지한다. 비교 결과는 학습과 구동에 사용하지 않는다.

### 손목과 턱의 방향을 반영한 비교

[방향 비교 모듈](../learning/m3_direction_replay.py)은 같은 네 장과 평가 영상을 사용해 전완축 추정, 턱 방향만 적용한 추정, 턱 방향과 윗변 위치를 함께 적용한 추정을 비교한다.

```python
from learning.m3_direction_replay import DirectionReference, anchor_evidence, compare_direction

direction = DirectionReference.fit(idle_rgb_frames, view_id)
comparison = compare_direction(test_rgb_frame, view_id, direction)
anchor = anchor_evidence(test_rgb_frame, view_id)
```

손목의 분홍 표식에서 인접 녹색 표식으로 향하는 방향과 턱 아랫변 20열의 직선 방향을 대조한다. 화면 오른쪽이 0도이고 아래쪽으로 돌면 양수다. 이 각도는 영상에 투영된 방향이다. 두 번째 추정은 노란 중심에서 끝까지의 기준 벡터를 턱 방향에 맞춰 회전한다. 세 번째 추정은 턱을 따라가는 성분을 유지하고 수직 성분을 표식 위 19열에서 측정한 윗변 위치와 기준 영상의 윗변 대비 끝점 거리로 계산한다.

세 오차는 각각 `baseline.errorPx`, `rotatedErrorPx`, `errorPx`다. 기준이 없으면 `None`으로 방향만 관측한다. 기준 재사용이나 판독 실패는 `reason`과 함께 분모에 남긴다. 윗변을 읽은 열과 평가용 윤곽 끝 5열은 분리하지만 같은 영상과 턱을 쓴다. 개발 영상에서 정한 창과 각도 범위는 다른 구도나 새로운 움직임에서 별도 검증해야 한다.

고정점은 방향 추정과 분리해 기존 시작 검사의 지정 픽셀과 노란 성분을 확인한다. `anchor_color_only`는 해당 색 검사만 통과한 결과다. 촬영 내부 배경 정합, 과거 구도와의 일치, M3 실행 조건은 별도로 확인한다. 이 비교에 쓰는 짧은 윗변 구간은 기존 턱 전체 검사를 바꾸지 않는다.

### 배경 후보와 턱끝 이동의 동시 검토

[배경 비교 모듈](../learning/m3_background_replay.py)은 정지 촬영의 첫 장을 고정하고 이후 원본에서 배경과 턱끝 변화를 함께 확인한다. 아래 예에서 `first`와 `current`는 같은 촬영의 1920×1080 RGB PIL 영상이다. `first`는 위 방향 기준 4장에 포함되어야 한다.

```python
from learning.m3_background_replay import BackgroundReplay

replay = BackgroundReplay(first, view_id, direction)
evidence = replay.check(current, view_id)
```

현재 개발 구도에서 로봇과 떨어진 벽면 두 곳, 배경지 상단과 이음새, 왼쪽 탁상 모서리, 오른쪽 위 경계를 비교한다. 각 후보는 88×90 원본 영역과 주변 ±9px를 기존 고정점과 같은 기준으로 검사한다. 왕복 추적한 특징점의 중앙 변위와 변위 편차의 90백분위수도 각각 0.5px 미만이어야 한다. 첫 장은 안정성 평가에서 제외한다. 다른 구도에서는 원본에서 배경만 보이는지 확인하고 `corner=(x, y)`로 왼쪽 모서리를 별도 지정한다. 움직이는 동안 위치를 다시 고르지 않는다.

모서리와 기존 전체 배경 검사를 모두 통과한 경우에만 첫 장의 윤곽 끝에서 현재 윤곽 끝과 추정 끝까지의 거리를 비교한다. 양쪽이 모두 2px 이상인 `tip_change_only`는 영상상 이동을 뜻한다. 경계 양쪽으로 판단이 갈리거나 배경 확인에 실패하면 이동 판단을 보류한다. 방향 기준이 없으면 배경만 비교할 수 있다. 구도 변화나 가림의 원인을 단정하거나 변위를 빼서 진행하지 않는다.

이 결과는 고정 노란 점, 턱 전체 윤곽, 집게 위 영상과 실행 전 검사를 대체하지 않는다. 방향과 배경 진단이 모두 일치해도 실행·학습 자격은 항상 거짓이다.

## 설치와 모델 표시

Mac에서는 Docker Desktop을 실행한다. 컨테이너는 호스트 플랫폼의 ROS2 Jazzy 이미지를 사용한다. Apple Silicon에서 x86 이미지의 Qt GUI가 정지하면 네이티브 arm64 이미지를 다시 빌드한다. Mesa 소프트웨어 OpenGL을 사용하되 Gazebo의 Qt Quick 백엔드를 `software`로 바꾸지 않는다. Gazebo 장면 플러그인에는 OpenGL이 필요하다.

저장소 루트에서:

```bash
python3 -m venv --system-site-packages .local/venvs/visual-tools
.local/venvs/visual-tools/bin/python -m pip install -r tools/visualization/requirements.txt
.local/venvs/visual-tools/bin/rerun analytics disable
.local/venvs/visual-tools/bin/python tools/visualization/prepare.py \
  --models-only --output .local/visual-tools
docker compose -f tools/visualization/compose.yaml build rviz
docker compose -f tools/visualization/compose.yaml up -d
.local/venvs/visual-tools/bin/mjpython tools/visualization/mujoco_viewer.py \
  .local/visual-tools/model.xml
```

`--output`은 기존 폴더를 덮어쓰지 않는다. 전체 평가 준비로 이미 같은 폴더에 모델이 있다면 `--models-only`는 생략한다. Mac 이외에서는 MuJoCo 실행기에 `python`을 사용할 수 있다.

| 도구 | 여는 방법 | 조작과 해석 |
| --- | --- | --- |
| RViz | [로컬 화면](http://127.0.0.1:6081/vnc.html?autoconnect=true&resize=scale) | 별도 `joint_state_publisher_gui` 창의 슬라이더로 가상 관절값 변경. 실측 팔 상태가 아님 |
| Gazebo | [로컬 화면](http://127.0.0.1:6082/vnc.html?autoconnect=true&resize=scale) | 가상 팔·바닥. 보기용 관절 목표 자세로 시작하는 가상 물리 실행이며 일시정지 가능 |
| MuJoCo | 위 명령의 네이티브 창 | 마우스로 시점 이동, `Control`에서 가상 위치 구동기 목표 변경 |

컨테이너에는 실물 HTTP 미러나 모터 실행기를 시작하지 않는다. ROS는 별도 도메인·localhost 발견, Gazebo는 별도 partition을 사용한다. Compose는 전용 bridge 네트워크를 사용하고 GUI 포트는 Mac의 loopback에만 공개한다. 컨테이너의 네트워크 기능 전체를 차단하는 구성은 아니지만 실물 연결 노드·출력 경로를 시작하지 않는다. 종료는 `docker compose -f tools/visualization/compose.yaml stop`으로 하며 네이티브 창은 닫는다.

## 외형과 보기용 자세

공개 이미지의 [RViz](assets/arm-rviz.png)는 현재 URDF를 띄운 화면이고, [Gazebo](assets/arm-gazebo.png)는 그 형상에서 생성한 SDF의 뷰포트다. [MuJoCo](assets/arm-mujoco.png)는 같은 URDF에서 만든 MJCF를 사진 기반 표시 자세로 렌더링했다. 세 장면은 각 도구에서 선택한 시점과 표시 자세를 사용한다.

기본 화면은 OWI-535 사진·조립도를 참고해 직접 작성한 외형 근사다. 노랑·검정 베이스 층판, 평행 링크, 관절 케이스, 실제 손목 힌지와 구분한 M2 모터 케이스, 양쪽 집게, 흰 카메라 지지대를 같은 URDF의 여러 visual로 표현한다. 제조사 CAD나 정밀 스캔은 아니며, 케이스 지름·두께·나사·카메라 장착 치수는 외형 추정이다. 실측한 관절 중심 간 치수와 구분한다.

베이스 옆에 떠 있던 카메라 상자, 편심 0을 나타내던 얇은 파란 원판은 제거했다. 카메라 외형은 집게 몸체에 연결했지만 외부 좌표 보정을 뜻하지 않는다. 기존 `camera_link`는 호환용 미보정 프레임으로 남고 외형은 그리지 않는다. RViz 좌표축은 기본으로 숨기며 필요할 때 Displays의 TF를 켠다.

일부 RViz 버전은 [한 링크의 여러 visual에 첫 재질을 공유하는 문제](https://github.com/ros2/rviz/issues/1293)가 있다. RViz 입력만 색별 고정 표시 링크로 나누어 색을 보존한다. 원래 관절·도구 프레임과 모든 형상의 위치는 그대로이며 추가 `rviz_visual_*` 프레임은 외형 표시용이다. 이 파생물은 MuJoCo·Gazebo 물리 모델 생성에 사용하지 않는다.

세 Viewer의 보기용 관절 목표는 [`display-pose.json`](../tools/visualization/display-pose.json)에 둔다. 현재는 기존 치수와 측면 사진에서 추정한 어깨 63°·팔꿈치 −109°·손목 32°의 정적 근사이며, yaw와 집게 각도는 가정이다. 접힌 자세를 재현하는 표시용 팔꿈치 범위와 실물 제어 범위의 차이는 [사진 근사 절차](arm-calibration.md#사진과-기존-치수로-근사-자세-맞추기)를 참고한다. 이 기본 파일 자체가 실물 센서를 읽지는 않으며, 아래의 명시적 갱신 경로로 마지막 M4 실측값을 반영할 수 있다. 표시용 팔에는 중력을 보상한다(MuJoCo body `gravcomp=1`, Gazebo robot link `gravity=false`)고 지정하되 실제 엔진의 지원 여부와 별개로 물리 보정은 미완료다. Gazebo는 속도 명령과 표시 전용 effort 한도 10을 사용하는 임시 위치 추종기로 목표를 유지한다. 소스 URDF의 effort 계약은 바꾸지 않는다. 이는 실물 PWM·토크·하중 반응이 아니며 동역학 식별에는 사용할 수 없다. 선택적 시험 물체의 중력은 유지한다. 노랑·검정 부품이 구분되도록 배경·조명을 조정하고, 측면 사진과 비교하기 쉽게 기본 시점을 맞췄다.

두 집게는 하나의 개방 입력을 반대 방향으로 따르는 단순 회전 연동이다. ROS는 URDF mimic, MuJoCo는 joint equality, Gazebo Harmonic은 설치된 Bullet Featherstone의 mimic constraint를 사용한다. 실제 집게의 다절 링크·개구폭·접촉·마찰 모델을 식별한 것은 아니다. 외형 개수로 임시 질량이 늘지 않도록 링크별 질량·관성을 한 번만 지정한다.

마지막으로 확인한 M4 센서값을 세 표시 도구에 반영하려면, 검토한 단일 근사 기준점과 측정 근거를 명시한다. 실측값·출처·환산 자세는 `.local/`에만 저장하며 나머지 네 관절은 기존 가정값을 유지한다.

```bash
python tools/visualization/update_pose.py \
  --sensor-deg <마지막_M4_센서값> --anchor .local/<근사_기준점.json> \
  --evidence .local/<측정_근거> --output .local/<현재_표시_자세.json> --apply-viewers
.local/venvs/visual-tools/bin/mjpython tools/visualization/mujoco_viewer.py \
  .local/visual-tools/model.xml --pose-file .local/<현재_표시_자세.json>
```

`--apply-viewers`는 이미 실행 중인 `motionbrain-visual-rviz`와 `motionbrain-visual-gazebo`만 갱신한다. RViz는 첫 적용 때 표시용 발행기로 전환하며 컨테이너를 한 번 재시작한다. 이후 같은 자세 파일을 갱신하면 MuJoCo와 RViz가 다시 읽고, Gazebo에는 저장 자세를 다시 전달한다. 화면에는 마지막 M4 값의 근사 환산·다른 관절 미확인·실시간 추종 아님·동역학 미보정을 표시한다. 이 경로는 실물 ROS 노드·센서 통신·모터 명령을 사용하지 않으며, 기준점의 비활성 제어 보정을 활성화하지 않는다.

초록 상자는 독립 낙하 진단 물체였으며 기본 화면에는 없다. 필요하면 `prepare.py --models-only --physics-test-object --output .local/physics-diagnostic`처럼 별도로 생성한다. 그 물체의 낙하·바닥 접촉은 로봇의 집기 성공을 뜻하지 않는다.

## 수집 파일 추종과 M1 평가 표시

양안 정책 실행의 `decisions.jsonl`과 `actions.jsonl`을 RViz에 연결하려면
아래 경로를 사용한다. 선택된 명령, 후보 점수, 원본 프레임·시각,
검증된 출력 OFF 이후 좌표 변화와 사전 예측 오차를 같은 세션에서 표시한다.
원본 영상은 기존 Rerun 표시 경로를 함께 사용한다.

```bash
python3 tools/visualization/policy_trace.py \
  --source .local/<양안_수집_세션> --output .local/visual-tools/policy
docker compose -f tools/visualization/compose.yaml \
  -f tools/visualization/compose.policy.yaml up -d rviz
```

기본은 `REPLAY`로 표시하는 저장 기록 재생이다. 현재 촬영에서는 기존
`tools/run_dual_view_policy.py` 명령에 `--rviz-trace .local/visual-tools/policy`를
추가한다. 이 옵션은 새 장치 요청이나 구동 명령 없이 저장 기록을 읽는다.
`FRESH`는 원본 관측의 시간 예산 내 표시이며, 수집 종료·지연 뒤에는
`STALE`로 바뀐다. 호스트 부팅·수집 세션이 다른 기록은 live로 추종하지 않는다.
마지막 명령의 제어기 종료 상태와 호스트 취소 확인은 따로 표시한다.
취소를 요청한 뒤 제어기가 이미 완료된 동작을 보고하면 `completed`와
`unconfirmed`가 함께 나타난다. 취소 시도 기록이 없으면 `not_recorded`,
해당 필드가 없는 이전 스냅샷은 `unavailable`이다. 같은 값은
`/motionbrain/policy_trace_status`의 `commandId`, `controllerState`,
`hostCancelStatus`로 확인할 수 있다. 진단 수준은 표시 자료의 유효 상태를 나타낸다.
화면의 팔 모델 자세는 여전히 표시용 가정이며, 관측 좌표를 실제 3D 위치나
mm 단위 여유로 환산하지 않는다.

측정은 명령에 결합된 서로 다른 사전 관측 2쌍 이상과 검증 OFF 뒤의
서로 다른 사후 관측 2~4쌍 중앙값으로 계산한다. 다음 명령의 전송 결과가
불명확하여 구간을 나눌 수 없으면 앞선 명령의 측정을 확정하지 않는다.
예측이 없는 닫기·들기도 유효한 실측은 표시하며 예측 오차는 생략한다.
이 표시는 평가 횟수를 늘리거나 제어 허용을 부여하지 않는다.

수집기가 저장한 외부 영상 파일을 따라 표시하는 경로는 추가 카메라 요청 없이
동작한다. 저장 중·수신 지연·수집 종료 후 마지막 기록을 구분하며, 광학 노출에
동기화된 실시간 영상이나 실물 관절 추종을 뜻하지 않는다.

M1 턱축 모델의 전용 표시기는 원본·사전 예측·고정 모델과 평가 분모를 검증해
Rerun으로 보낸다. 아래 500ms 들기 평가 어댑터와는 다른 관측 계약이다.
두 경로의 명령 예시와 검증은 [실험 파이프라인](experiment-pipeline.md#다섯-도구의-역할)을
따르고, M1 전용 표시기는 [고정 후 평가 절](experiment-pipeline.md#m1-shaft-전용-수집고정-후-평가)을
참고한다. 여러 화면의 같은 원본을 새 평가 표본으로 세지 않는다.

## 실제 고정 평가의 재생과 비교

공개 저장소에는 비공개 원본 영상이 없다. 이 절의 어댑터는 `motionbrain.fixed_scene_lift.short500.v1` 형식의 모델과 평가 원본을 지원한다. 다른 관측 계약이나 M1 원호 모델을 자동 혼합하지 않는다. `EXPERIMENT_DIR`에는 해당 형식의 로컬 원본 폴더를 직접 지정한다.

```bash
.local/venvs/visual-tools/bin/python tools/visualization/prepare.py \
  --experiment "$EXPERIMENT_DIR" --output .local/visual-evaluation
.local/venvs/visual-tools/bin/python tools/visualization/serve.py .local/visual-evaluation
```

[실험실](http://127.0.0.1:8790)에서 두 영상의 전후 스냅샷, 사전 예측·실측·오차, 모델과 명령 평균·무변화 기준을 비교한다. [실제 Rerun Viewer](http://127.0.0.1:9090/?url=http%3A%2F%2F127.0.0.1%3A8790%2Fevaluation.rrd)도 같은 기록을 연다. `replay_step`은 전후 재생 순번이다. 카메라·제어기 시계를 합친 실시간 축이나 동시 촬영의 증거가 아니다. 서로 다른 평가 사례의 곡선도 분리한다.

준비 도구는 모델·사전 결정·결과·이미지의 해시와 관측 계약을 확인하고, 평가 분모와 기준선 오차를 다시 계산한다. 원본을 변경하거나 재학습하지 않는다. `.rrd`와 복사된 영상은 비공개 `.local/`에만 저장한다. 서버는 허용한 파일만 제공하며 디렉터리·경로 이탈·symlink 이탈을 차단한다. 종료는 서버 터미널의 `Ctrl+C`다. 8790 또는 9090 포트가 사용 중이면 기존 서버를 덮어쓰지 않는다.

W&B SDK는 지표·평가표를 `offline` 모드로 기록한다. 로컬 비교 화면은 같은 검증 지표를 표시한다. 웹 게시 후보에는 모델 해시, 학습·평가 개수, 방법별 MAE, 사례별 예측·실측·모델 선택 여부만 포함한다. 원본 이미지·장치 주소·카메라 식별자·소스 코드는 게시하지 않는다.

```bash
# 외부 전송 없는 게시 내용 미리보기
.local/venvs/visual-tools/bin/python tools/visualization/publish_wandb.py \
  --experiment "$EXPERIMENT_DIR"
```

별도 게시 승인과 사용자의 정상 W&B 로그인이 완료된 경우에만 같은 명령에 `--publish`와 필요한 `--entity`를 추가한다. 프로젝트 공개 범위·요금·계정 조건은 게시 전에 확인한다. 오프라인 실행 폴더를 통째로 동기화하는 대신 위 허용 목록으로 새 실행을 만든다. 포털에 웹 링크를 연결하려면 `--receipt .local/visual-evaluation/wandb-publication.json`처럼 새 영수증 경로를 지정한다. 영수증의 모델 해시·지표·평가 사례가 현재 실험과 일치할 때만 링크와 검증 문구를 표시한다.

## 선택적 Gazebo 닫기·들기 검증

[격리된 Gazebo 정책 실행](gazebo-policy-validation.md)의 계획에 `terminalPickVerification: true`, `maxActions: 2`를 명시하고 `profiles`를 `gripper/close`, `shoulder/up` 두 개로만 구성하면 닫기→들기 전용 모드를 사용한다. CLI도 `--max-actions 2`여야 한다. 모드는 실제 JSON 불리언만 받으며 정책 해시·프로필·관측 시간 예산과 함께 Gazebo 연결 및 출력 폴더 생성 전에 검사한다. 기본 일반 접근 모드와 혼합하지 않는다.

```bash
docker compose -f tools/visualization/compose.gazebo-policy.yaml run --rm policy \
  --output /output/terminal-pick-check \
  --plan /workspace/.local/gazebo-policy/terminal-plan.json --max-actions 2
```

이 절의 닫기·들기 전이는 Gazebo에서 검증할 수 있다. [두 카메라 실물 실행기](relative-action-selection.md)는 현재 내려놓기·해제를 지원하지 않아 닫기 제출 전에 `return_path_unavailable`로 중단한다. 전용 닫기·들기 계획에도 같은 제한이 적용된다.

공통 실행기가 닫기 명령 ID에 결합된 OFF 영수증과 OFF 뒤의 서로 다른 신선한 양안 관측 두 쌍을 확인해야 들기를 허용한다. 종료 불명확·OFF 미확인·다른 닫기 ID·이전 또는 만료 영상은 들기를 차단한다. HTTP 전용 플래그 대신 Gazebo의 관절 읽기와 카메라 원본 시각을 사용한다. 일반 접근의 `timed_out` 중단은 유지하며, 전용 닫기에서 확인된 시간 제한 영수증을 사용하는 의미도 기존 실행기와 같다.

양안 반응 정책에서 닫기를 취소한 뒤 들기를 재검토하려면 같은 명령의 수신 확인 이후 유효한 양안 관측에서 `close_stop_held_geometry_observed`가 나오고 호스트와 제어기가 취소 적용을 확인해야 한다. 도중에 영상 판독 실패·정렬 이탈·물체 이동 등으로 보류한 이력이 있으면 이후 보유 형상이 보여도 진행하지 않는다. 수동 개입(`operator_override`), 제어 차단(`state_changed`), 취소 미확인, 동작 조회 실패로 인한 방어 취소도 전이를 차단한다. 영상 판단으로 취소한 뒤 출력 기록만 다시 읽어 확인한 경우는 구분한다.

일반 접근에서도 남은 명령 횟수가 있을 때 판독 실패 등으로 취소하면 `action_cancelled`로 끝낸다. 정책이 다른 행동이나 예정 이동량 도달을 확인해 취소한 경우 정지 뒤 새 관측을 받되, 같은 실행에서 취소한 행동을 다시 고르면 `cancelled_action_reselected`로 중단한다. 닫기 뒤에는 같은 닫기 ID를 가진 새 영상 두 쌍으로 등록된 들기만 한 번 판단한다. 일반 양안 반응 정책은 어깨, 기존 광각 개발 정책은 팔꿈치로 든다. 일반 닫기의 시간 초과는 진행을 중단한다.

실행기는 다음 판단이나 들기 완료 관측으로 넘어가기 전에 해당 명령의 비영 출력, 방향, PWM 상한, 기한, 마지막 0과 앞 명령의 순번·시계를 대조한다. 실물 경로에서는 정지 확인 때 읽은 출력 번호와 이어지고 마지막 다섯 기록이 M1부터 M5까지의 강제 정지여야 한다. 모의 속도 포트는 구동한 축의 발행 기록만 확인한다. 검사가 실패하면 원래 제어기 종료 상태와 `transitionOutputError`를 함께 남기고 중단한다. 모의 발행과 제어기 기록 모두 물리적 정지 시각을 입증하지 않는다.

실물 어깨 명령은 같은 요청의 검증된 상태에서 기본 속도를 읽어 요청 백분율을 곱한 뒤 소수점 아래를 버린다. 값이 없으면 제출하지 않는다. 모의 어깨 속도는 255에 백분율을 곱해 반올림한다. 취소가 확인돼도 대상 축의 영점이나 종료가 기한을 넘으면 다음 동작을 제출하지 않는다.

실물용 실행기와 모의 실행기 모두 [닫기 출력 검사](../learning/dual_view_capture.py)의 기존 시간 기준을 적용한다. 마지막 음수 출력 직후 M1의 첫 0 기록이 요청 시간보다 1ms 넘게 늦으면 닫기 근거를 거부한다. 이 검사를 통과해도 제어기의 `timed_out` 판정은 유지한다.

공통 실행기는 마지막 들기 명령이 완료되면 `observe_after_lift`, 요청한 취소가 확인되면 `lift_cancelled`로 기록한다. 두 경우 모두 추가 명령 없이 정지 후 관측을 남긴다. 실물용 실행기는 취소 시 종료 코드 1을 반환한다. Gazebo 실행 명령의 종료 코드는 계약 검사 결과이므로 개별 실행 결과는 `policy.outcome`에서 확인한다. 어느 결과도 물체를 들고 유지했다는 증거가 되지 않는다.

이 연결은 관측 특징만 모의 입력하고 실제 정책·공통 실행기와 가짜 world를 거치는 소프트웨어 회귀로 검증했다. 실제 Gazebo RGB 영상에서 전용 모드의 닫기·들기와 실물 실행은 미검증이며 집기 성공을 뜻하지 않는다. 현재 어깨보다 낮은 들기 목표는 기존 후보 검사에서 제외하며, 가상 초기 자세·목표각의 호환성을 성공용으로 바꾸지 않는다. 기본 `contractChecks`의 `normal` 통과는 확인된 종료와 OFF를 뜻하며, 정확한 시간 내 `completed`를 보장하지 않는다.

## 선택적 엔진 내부 유한 출력

기본 host 제어 경로에서는 정지 명령의 실제 속도를 읽는 동안 가상 시각이
진행하므로 정확한 pulse 기한에도 1ms 초과가 생길 수 있다. 다음 실험 옵션은
기존 `JointController`를 단일 Python 시스템으로 교체한다. 공통 실물 실행기와
정책의 timeout 판정은 바꾸지 않는다.

```bash
python3 tools/visualization/gazebo_policy_world.py \
  --source .local/visual-tools/world.sdf --output .local/gazebo-engine/world.sdf \
  --visual-development-scene --engine-deadline
MOTIONBRAIN_GAZEBO_DIR="$PWD/.local/gazebo-engine" \
  docker compose -f tools/visualization/compose.gazebo-policy.yaml run --rm \
  -e GZ_PARTITION=motionbrain_policy_engine_example policy \
  --output /output/run --engine-deadline
```

1ms 스텝과 표준 방향의 임시 속도 계수 `.001 rad/s/PWM` 전용이다. 엔진은
한 소유자·한 활성 ID만 수락하고, 같은 ID의 내용 변경·다른 epoch·50ms 수락
유효기간이 지난 요청을 거부한다. 실제 수락 경계부터 요청 기간을 계산하며,
만료 경계의 `PreUpdate`에서 다섯 출력 모두 0을 쓴다. 취소가 만료와 같은
경계에 도착하면 만료를 먼저 처리한다. 전송·종료가 불명확한 명령을 다시 보내지 않는다.

출력 적용 경계와 `PostUpdate`의 실제 속도 확인 시각은 별개다. 시작은 요청한
축의 추종을 확인하고, 비명령 축의 결합 반응은 원본 수치로 남긴다. OFF는
최대 50ms 안에 다섯 축 모두 기존 `1e-5 rad/s` 기준을 만족하는 첫 스텝에서
확정한다. 그때까지 다음 명령·새 관측에 의한 제어 진입을 허용하지 않는다.
기한 내 확인이 없으면 해당 epoch는 불변 `outcome_unknown`으로 차단된다.
OFF 이후 관측 기준은 적용 경계가 아니라 확인된 시각 이후이며, `/clock`이
영수증 시각에 도달하기 전에는 공통 실행기에 응답하지 않는다.

엔진 전용 상태 조회는 OFF 적용 원장과 같은 명령의 `stopping` 상태를 확인한
경우에만 남은 50ms 확인 창을 1ms씩 진행한다. 이 동안 새 출력·취소를 보내지
않고 실제 정지 결과를 읽어 공통 실행기에 반환한다. 아직 출력 중이면 바로
반환하므로 기존 영상 기반 취소가 유지되며, 확인 실패나 시간 초과를 정상
완료로 바꾸지 않는다. 다음 행동에는 정지 확인 뒤의 새 양안 관측이 필요하다.

전용 서버 로그 폴더의 `engine-steps.jsonl`에는 5개 SDK 쓰기가 성공한 매 스텝의
요청 벡터·실제 속도·관절 위치를 기록한다. 오류 뒤 정지 계획을 실제 OFF 쓰기로
기록하지 않으며, unknown 이후 안전 출력과 실측은 원래 실패 영수증과 분리한다.
이 옵션의 normal probe는 550ms `completed`, 초과 0과 실제 OFF를 요구한다.
소프트웨어 모의 엔진 검증과 실제 엔진 진단을 구분하며, 결합 움직임·질량·마찰을
실물 동역학으로 보정한 경로가 아니다. 닫기·들기 완주와 실물 집기는 미검증이다.

중력 0의 영상 개발 장면에서 정상·취소·종료 영수증 누락을 각각 1회 실행해
3개 계약 검사를 통과했다. 정상 명령은 550개의 1ms 비영 출력 스텝 뒤 종료했고,
11ms 뒤 실제 5축 OFF를 확인했다. 영수증 누락은 엔진이 정지했어도 호스트에서
불명확한 결과로 남아 후속 명령을 차단했다. 앞선 개발 시험 2회는 속도 확인
실패로 중단했으며 성공 횟수에 포함하지 않는다. 두 번째 시험에서 다른 축의
결합 반응을 거부한 원인을 확인했다. 이 결과는 제어 연결 검증이며 반복 집기
성능이나 실물 반응의 근거가 아니다.

## 선택적 Gazebo 접촉 진단

정책용 SDF에 양턱·팔·베이스의 주 형상 17개 충돌체, 양턱 접촉 센서,
동적 물체와 탁상 접촉을 추가할 수 있다. 원래 표시 장면을 덮어쓰지 않는다.

```bash
python3 tools/visualization/gazebo_contact.py \
  --source .local/<정책_장면>/world.sdf --output .local/<접촉_장면> \
  --object-mass 0.02 --friction 0.6
```

생성한 `world.sdf`를 별도의 Gazebo 서버에서 실행한다. 기존 정책 검증과
같이 외부 네트워크가 없는 컨테이너와 `motionbrain_policy_`로 시작하는
전용 `GZ_PARTITION`을 사용한다. 같은 컨테이너에서 ROS 환경을 읽은 뒤
다음 명령으로 최대 10초의 가상 시각만 진행하며 접촉·물체 자세를 기록한다.
저장소가 `/workspace`에 마운트된 구성을 가정한다.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=/workspace:$PYTHONPATH
python3 tools/visualization/gazebo_contact_record.py \
  --manifest .local/<접촉_장면>/contact-model.json \
  --output .local/<새_접촉_기록> --seconds 4
```

물체 자세와 접촉 메시지는 원본 가상 시각이 정확히 같은 경우에만 비교한다.
접촉 메시지가 없는 시점은 미채점으로 남기고 보유 구간을 끊는다. 명시적인
빈 접촉 메시지는 접촉 없음으로 구분한다. 양턱 접촉·탁상 이탈·물체 하단
상승 1cm 이상이 관측상 3초 이어지는지 계산하지만, 이것은 가상 지표다.
실행 중인 world의 해시를 서버에서 확인하는 기능은 없어 기록의
`runningWorldBinding` 한계가 남는다. manifest만으로 실행 장면의 치수나
매개변수가 일치했다고 주장할 수 없다.

기본 물체 질량 20g·마찰 0.6은 가정이다. 허용 입력 범위는 질량 1~200g,
마찰 0~2이며 실물 측정 범위를 뜻하지 않는다. 로봇 질량·관성·중력 보상과
속도 구동기는 원본 모델의 임시값을 유지한다. 탁상 낙하 진단에서 접촉
메시지와 높이 변화를 확인했으며, 실물 식별·독립 집기 비교는 미완료다.

## 검증 범위와 한계

실물 크기·관절 기준은 [치수 원본과 보정 절차](arm-calibration.md)를 따른다. 공통 JSON에서 FK 기본값과 5개 URDF 치수를 대조하고, 별도 후보 URDF·MuJoCo·Gazebo 모델을 생성할 수 있다. 어깨 높이·링크 길이의 수동 판독과 사진 기반 표시 자세를 반영했으며, 촬영별 첫 프레임 등록과 M4 읽기 전용 근사 기준점 후보는 별도 도구로 확인한다. 이 근거가 화면을 실제 팔의 현재 자세로 자동 갱신하지 않으며 전체 기하·관절 영점 보정은 미완료다.

URDF·FK·IK의 위치·방향 일치와 MuJoCo 변환 후 `tool0` 일치를 소프트웨어로 검사한다. Gazebo SDF의 문법과 GUI 표시, 실제 SDK의 Rerun 기록·W&B 오프라인 기록은 별도로 확인한다.

시뮬레이션 질량·관성·구동기는 임시값이다. 기본 표시 장면에는 팔의 충돌이
없으며, 위 선택적 접촉 장면에서만 근사 충돌체와 접촉 관측을 추가한다.
물리 모델 식별·실물 보정·정책 학습·집기 성공은 미완료다. 실제 평가 두 건의
지표를 여러 조건의 일반화나 전체 팔 연속 집기 성과로 확대하지 않는다.

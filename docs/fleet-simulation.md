# 이동로봇과 고정 팔 시뮬레이션

[가상 팔의 검증 범위](gazebo-policy-validation.md)

## 8A Office 실행과 기록 검증

Docker가 실행 중인 환경에서 저장소 루트를 기준으로 실행한다. 첫 빌드는 ROS 패키지, [Office 소스](https://github.com/open-rmf/rmf_demos/tree/8635fa8023051be0fe1734a45524928d84e847df)와 모델을 내려받는다. 호스트의 ROS 설치나 장치 연결은 필요 없다.

```bash
bash tools/fleet_sim/run.sh
```

첫 줄의 `Office` 뒤에 실행 기록 디렉터리가 표시된다. [실행 스크립트](../tools/fleet_sim/run.sh)는 매번 새 디렉터리만 쓰기용으로 연결한다. 실행 컨테이너는 외부 네트워크·포트 공개·장치 전달 없이 동작한다. 읽기 전용 이미지, 임시 `/tmp`, 실행별 Gazebo 파티션과 ROS 도메인을 사용한다. 기존 관제 서비스나 하드웨어 드라이버를 시작하지 않는다.

[실행기](../tools/fleet_sim/office.py)는 루프백 WebSocket 수신기를 연 뒤 `rmf_demos_gz office.launch.xml`을 화면 없이 시작한다. [공식 예제](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/README.md#office-world)의 배송과 순찰을 각각 한 번만 발행한다. 사용자가 로봇을 지정하지 않는다.

1. 요청마다 `/clock` 발행자 1개와 모의 시간 3초 이상, L1 지도와 문 3개, 일정 참가자·플릿·최근 위치가 일치하는 `tinyRobot` 2대, 배차 구독자와 WebSocket 연결을 확인한다. 준비 한도는 45초다.
2. 요청을 디스크에 기록하고 준비와 기한을 다시 확인한다. 15초 안에 요청 ID에 대응하는 성공 응답과 예약 ID를 받아야 한다. 접수 중 응답만 오거나 연결이 끊기면 자동 재전송하지 않는다.
3. 배차 확정, 실행 중 담당, 기체의 작업 ID와 완료 상태를 대조한다. 담당 기체의 연속된 같은 작업 구간에서 첫 관측점 대비 최대 평면 변위가 1m 이상이어야 한다. 수신 시점에 담당이 확인되어도 위치 원시각이 해당 점유 시작 전이거나 현재 모의 시각보다 앞서면 변위에 넣지 않는다. 기체가 다른 작업을 보고하면 중단한다. 완료 대기는 임무별 600초다. 대기 한도는 모두 호스트 단조 시계로 잰다.
4. Gazebo 서버 종료 응답과 프로세스 종료를 확인한 뒤 ROS 실행기를 종료한다. 하위 프로세스 이름과 PID별 정상 종료 기록이 모두 있어야 한다. [종료 보정](../tools/fleet_sim/fix_shutdown.py)은 빌드 이미지 안에서 원본 해시를 대조하고, 시계가 멈춘 뒤의 어댑터 대기와 HTTP 서버 종료 뒤의 ROS 스레드를 정리한다. 화면 없이 실행할 때 쓰지 않는 RViz 표시 노드도 제외한다. 지도·배차·이동 규칙은 그대로 둔다.

### 관측 결과와 한계

Ubuntu 24.04 arm64 컨테이너에서 ROS 2 Jazzy, `rmw_fastrtps_cpp`, Gazebo Harmonic, `rmf_fleet_adapter` 2.7.3과 `rmf_demos_fleet_adapter` 2.4.1을 사용했다. **최종 구성으로 순차 실행 1회, 임무 2/2건 완료, 하위 프로세스 10/10개 정상 종료**를 확인했다. 동시 배차나 반복 성공률은 측정하지 않았다.

| 임무와 설정 | 자동 배정 | 요청 → 완료 관측 시각 | 경과 시간 | 최대 평면 변위 |
| --- | --- | --- | --- | --- |
| 배송 `pantry → hardware_2` | `tinyRobot2` | 3.00 → 87.71초 | 84.71초 | 5.315m |
| 순찰 `coe ↔ lounge`, `rounds=3` | `tinyRobot1` | 87.72 → 423.30초 | 335.58초 | 10.331m |

시간은 모의 시계 기준이다. 변위는 첫 관측점에서 가장 멀리 떨어진 거리다. 수신 기록 7,224건을 호스트에서 다시 검증해 두 임무의 판정이 컨테이너 결과와 일치했다. 일정 등록 메시지 9건을 참가자 번호로 대조했고, `hardware_door`와 `coe_door`에서 각각 배송·순찰 담당의 세션을 확인했다.

개발 중 첫 준비 점검은 비활성 네트워크 인터페이스 때문에 발행 전에 중단됐다. 네트워크 차단은 유지하고 활성 인터페이스가 루프백뿐인지 확인하도록 수정했다. 이후 개발 2회 모두 두 임무가 끝났지만 하위 프로세스 일부가 강제로 종료돼 위 결과에서 제외했다. 종료 처리 수정 후에는 **지도 불일치**도 따로 시험했다. 기대하는 문 목록에 존재하지 않는 문 하나를 추가하자 45초 뒤 준비 실패 1/1회, 발행 0건, 하위 프로세스 정상 종료 10/10개를 확인했다.

최종 배송에서 실행 중 상태는 모의 5.20초, 배차 확정 토픽은 5.93초에 수신했다. 도착 순서대로 상태를 덮어쓰면 실행 중인 임무가 배차 단계로 되돌아갈 수 있다. `/fleet_states`의 기체 `seq`가 계속 0인 경우에도 새 위치와 중복 위치를 구별하려면 `/robot_state`의 원시각을 함께 사용해야 한다.

배송은 `coke_dispenser`와 `coke_ingestor`를 사용했다. 사용하지 않은 `coke_dispenser_2`에는 물품 모델을 찾지 못했다는 경고가 있었다. 가상 물품의 이동은 데모 플러그인이 담당한다. 팔의 파지나 충돌 없는 통행은 여기서 판정할 수 없다. 경합 시험의 순찰은 아래에서 제안한 `patrol_C → coe`로 경로가 다르므로 두 시험의 시간을 합산하거나 같은 기준으로 채점하지 않는다.

### 기록 읽기

`.local/fleet-sim/office.*/`에서 해당 회차만 선택한다. `result.json`은 요청부터 정상 종료까지 기록을 다시 읽어 검증한 결과다. 실행 도중 오류가 나면 `failed.json`, `launch.log`, 빌드 문제는 `build.log`를 확인한다. 시작 전 오류나 강제 중단으로 결과가 없으면 미확인으로 남긴다. 원본 기록은 로컬에만 보관한다.

```bash
# 실행 첫 줄에 표시된 디렉터리로 교체한다.
run='.local/fleet-sim/office.XXXXXXXX'
python3 -B tools/fleet_sim/evidence.py "$run/events.jsonl"
python3 -B -m unittest discover -s tests -p 'test_fleet_simulation.py'
```

[기록 검증기](../tools/fleet_sim/evidence.py)는 Python 표준 라이브러리만 사용하며 ROS 발행 경로가 없다. `events.jsonl`에서 `run_id`와 수신 순번 `seq`를 따라 읽는다. `sim_ns`는 수신기가 마지막으로 본 모의 시각이고 `received_ns`는 로컬 단조 시각이다. 기체 위치의 원시각은 `robot.data.stamp`다. `request`는 발행 직전의 의도이며 대응하는 `response`를 확인해야 한다. `graph.yaml`은 해당 회차에서 생성한 주행 그래프다.

| 관측한 연결 | 관측한 QoS | 확인할 내용 |
| --- | --- | --- |
| `/clock`, `/robot_state` | RELIABLE · VOLATILE | 시계 1개. 위치 발행자 3개 중 소속이 확인된 2대만 수집한다. 배경 모델 MiR100은 제외한다. |
| `/map`, `/fleet_states` | RELIABLE · TRANSIENT_LOCAL | 건물·층·문, 플릿별 기체와 작업 ID. 기체의 원본 위치와 따로 기록한다. |
| `/rmf_traffic/participants`, `/rmf_traffic/itinerary_set` | RELIABLE · TRANSIENT_LOCAL | 참가자 번호와 기체명, 계획별 시각과 경유점. 전체 일정 변경을 복원하려면 후속 일정 미러가 필요하다. |
| `/door_states`, `/door_supervisor_heartbeat` | RELIABLE · VOLATILE | 문 모드 변경과 세션 요청자. 물리적 통과나 접촉 판정은 별도로 검증해야 한다. |
| `/task_api_requests`, `/task_api_responses` | RELIABLE · TRANSIENT_LOCAL | 요청은 구독 측 QoS를 조사했다. 응답의 예약 ID로 배차와 담당을 연결한다. |
| `/dispatch_states` | RELIABLE · VOLATILE | 플릿 배차 확정과 내부 WebSocket의 `task_state_update`를 대조한다. 두 경로의 수신 순서는 바뀔 수 있다. |

[빌드 정의](../tools/fleet_sim/Dockerfile)는 ROS 기반 이미지의 다이제스트를 지정한다. [준비 코드](../tools/fleet_sim/prepare.py)는 데모 소스와 [Open Robotics의 Gazebo Fuel](https://fuel.gazebosim.org/1.0/OpenRobotics/models) 모델 18개([버전과 SHA-256](../tools/fleet_sim/models.lock), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/))를 검증한다. [주요 패키지 22개](../tools/fleet_sim/packages.lock)의 릴리스가 다르면 빌드에 실패한다. 배포판 재빌드 번호와 간접 의존성은 달라질 수 있다. 실행별 `image.id`, `packages.tsv`, `assets.sha256`, `run.json`으로 이미지·전체 패키지·지도와 모델·CPU 및 RMW를 대조한다.

## 8D 고정 팔 작업장 실행

[공정 제어](../tools/arm_cell/cycle.py)

기존 [시각화 이미지](../tools/visualization/Dockerfile)와 [URDF 변환기](../learning/robot_visualization.py)를 사용한다. Docker를 준비한 뒤 저장소 루트에서 실행한다. 이미지가 이미 있으면 빌드는 생략한다. 실행 컨테이너에는 외부 네트워크와 장치를 연결하지 않는다.

```sh
docker compose -f tools/visualization/compose.yaml build rviz
bash tools/arm_cell/run.sh normal
bash tools/arm_cell/run.sh drop-a
python3 -B -m unittest tests.test_arm_cell
```

[실행기](../tools/arm_cell/run.sh)는 각 실행 첫 줄에 새 디렉터리를 표시한다. `world.sdf`와 `image.id`로 환경을 확인하고 `frames.jsonl`에서 관측·목표·점유를 대조한다. 예상한 종료 조건과 서버 종료를 확인한 실행만 `report.json`을 생성한다. 단절 시험의 예상 결과는 공정 보류다. 파일이 없으면 첫 오류와 Gazebo·브리지 로그를 확인한다.

- [Gazebo와 ROS 2 연결](../tools/arm_cell/sim.py)은 두 베이스를 y = −0.4 m와 +0.4 m에 고정한다. `/clock` 하나와 팔별 `/factory/{arm_a,arm_b}/joint_states`를 사용한다. 각 `q`는 베이스·어깨·팔꿈치·손목·집게의 관측각(rad)이다. 시뮬레이터가 다섯 축을 초기화하고 공정에서는 베이스 회전각만 바꾼다.
- [공정 제어](../tools/arm_cell/cycle.py)는 두 팔을 +0.28, −0.28 rad로 준비시킨다. 관측 시각 구간이 겹치면서 양쪽 모두 목표 방향으로 0.001 rad 이상 변한 표본 쌍을 요구한다. 한 팔씩 ±0.68 rad 검사 자세를 거쳐 0 rad로 복귀한다. 공용 설비 점유는 복귀 확인까지 유지한다.
- 모의 20 ms 간격을 기준으로 표본을 수집한다. 두 팔 모두 각 축의 목표 오차가 0.012 rad 이내이고 직전 표본 대비 변화가 0.002 rad 미만인 상태를 새 관측으로 120 ms 이상 확인한다. 120 ms 초과 관측 지연, 시계 역행이나 단계별 5초 기한 초과 시 다음 단계로 진행하지 않는다. 벽시계 감시와 모의 시각은 별도로 처리한다.
- 최종 구성의 정상 시험 1/1회에서 두 팔이 동시 준비 후 A와 B가 순서대로 점유하고 복귀했다. 모의 시각 1.444초에 A가 점유하고 2.864초에 B로 넘어갔으며 4.284초에 반납을 마쳤다. 단절 1/1회에서 A가 설비를 사용할 때 관제 입력에서 A 표본을 누락시켰다. A의 관측이 만료된 시점에 마지막 관측의 경과 시간은 A 122 ms, B 2 ms였다. A 점유를 유지한 채 B 검사 지시 0건으로 종료했다. 이는 관제 입력 장애에 대한 시험이다. 진행 중인 동작의 물리 정지를 보장하지 않는다.

두 팔은 중력 0의 미보정 모델이며 검사 설비는 논리 자원이다. 파지·접촉·작업 영역 간섭·검사 품질은 이 단계에서 판정하지 않는다. 실제 모터의 동역학, 카메라와 학습 정책은 사용하지 않는다.

## 8F 가상 공급과 분류

[고정 팔 두 대의 모델](../tools/arm_cell/sorting_world.py)은 8D와 같은 URDF를 변환한다. 공유 구역의 충돌과 양쪽 턱의 접촉을 매 적분 단계에서 비교하려고 MuJoCo 3.3.7을 사용한다.

저장소 루트에서 Python 3.12와 화면 밖 렌더링이 가능한 그래픽 환경을 준비한다. 매번 새 출력 경로를 사용한다.

```sh
python3 -m venv .local/sort-venv
. .local/sort-venv/bin/activate
python -m pip install -r tools/arm_cell/requirements-sorting.txt
python -m unittest tests.test_arm_sorting
python -m tools.arm_cell.evaluate_sorting .local/sort-rule
# 기존 RelativeResponsePolicy v1 JSON을 보유한 경우에만 두 조건을 비교한다.
python -m tools.arm_cell.evaluate_sorting .local/sort-pair --policy "$POLICY_JSON"
```

[평가 실행기](../tools/arm_cell/evaluate_sorting.py)는 장면과 정책의 해시를 기록한다. 규칙만 실행해도 된다. 비교에 사용한 기존 비공개 정책의 SHA-256 앞 12자리는 `142ebba30c7b`이다. 해당 파일이 없으면 같은 고정 정책의 결과를 재현할 수 없다. 별도 학습은 하지 않는다.

- **배치** — 시드 8100~8109마다 초기화한다. 두 베이스는 y = ±250 mm에 고정한다. 한 번에 한 팔만 분홍 기둥 앞에서 집게를 연 채 시작하고 상대 팔은 대기한다. 공급대와 동·서 분류함은 높이 25 mm다. 주문에 따른 목적지를 미리 정한다. 물체 종류를 추론하는 시험은 아니다. 기본 오프셋은 각 축 ±2.5 mm 이내다. 8107은 x = 6 mm로 치우치고 8108·8109는 각각 외부·집게 영상 하나를 검게 가린다.
- **입력** — 모의 시각 400·440 ms의 외부 1920×1080, 집게 320×240 RGB 두 쌍을 쓴다. 두 조건의 시각·관절·물체 상태·속도·목표가 동일한 경우 각 시각에 한 번 렌더링한 원본을 복사한다. 입력 해시를 대조한다. [규칙](../tools/arm_cell/sorting.py)은 기존 분홍색 마스크의 위치·크기·채움 비율을 확인한다. [고정 정책](../learning/relative_response_policy.py)은 원래 관측기와 응답 모델을 사용한다. 비교 대상은 초기 닫기 결정이다. 두 번 모두 닫기를 선택해야 공통 궤적을 실행한다. 이후 들기·이송·내려놓기·해제·이격은 사전에 정한 동작이다.
- **사후 근거** — 20×20×64 mm, 20 g 자유 물체에 중력 9.81 m/s²를 적용한다. 물체를 턱에 고정하지 않는다. 2 ms마다 양턱 접촉의 양의 법선력, 지지면과의 분리, 회전을 반영한 물체 하단 상승 10 mm 이상이 3초 연속인지 확인한다. 목적지에서 해제한 뒤 마지막 1초 동안 분류함 내부에 물체 전체가 들어오고 바닥에 안정적으로 놓여야 한다. 실행별 `trace.jsonl`과 단계별 원본 PNG를 남긴다. `report.json`은 비교표와 축소 영상이다. 요약에는 회전과 전체 표본이 없으므로 2 ms 판정을 재현할 수는 없다.
- **한계** — 중력 보상된 팔, 임의의 구동·마찰 계수, 근사 충돌체다. 상대 팔의 충돌체가 공유 영역(중심 기준 x ±180 mm, y ±75 mm)에 들어오는지 검사한다. 같은 팔 내부의 자기 충돌과 장식물은 제외한다. 공정 간 물체 인계·실물 접촉·실제 카메라 보정·자율 접근 성능은 검증하지 않았다.

### 고정 조건 비교 결과

입력 해시가 일치한 10쌍에서 다음 결과를 얻었다. 첫 개발 실행은 별도로 렌더링한 한 쌍에서 픽셀 채널값 하나가 달라 비교에서 제외했다. 이후 입력을 공유하고 이격 검사를 적용한 최종 묶음만 집계했다.

| 닫기 판단 | 시도 | 실행 | 분류 완료 | 보류 | 개입 | 판정 불가 | 충돌 관측 | 공급대 밖 유실 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 분홍색 마스크 규칙 | 10 | 7 | 7 | 3 | 0 | 0 | 0 | 0 |
| 기존 고정 정책 | 10 | 0 | 0 | 10 | 0 | 0 | 0 | 0 |

규칙 기준은 위치 편차 1회와 영상 가림 2회에 보류했다. 7회 실행에서 하단 최대 상승은 53.04~53.21 mm였다. 충돌은 의도한 양턱과 물체의 접촉을 제외한 팔의 충돌을 센다. 고정 정책은 10회 모두 외부 영상에서 단일 직립 기둥 조건을 충족하지 못했다(`side_single_upright_prism_required`). 닫기 이후의 고정 정책 성능은 평가할 수 없다.

진단용으로 두 번째 집게 영상의 분홍 영역 중심을 알려진 기둥 윗면 높이에 투영했다. 집게 영상이 가려진 1회를 제외한 9회의 평면 위치 오차 중앙값은 0.055 mm, 최대는 0.210 mm였다. 고정된 가상 배치의 진단값이며 정책 입력에 사용하지 않았다.

### Gazebo ROS 2 접촉 대조

[첫 배치 대조](../tools/arm_cell/gazebo_sorting.py)는 같은 URDF, 공급대·분류함, 물체 크기와 초기 오프셋, 두 팔의 시작 관절값, 공통 목표 궤적을 Gazebo에 별도로 구성한다. 이미지 정책을 다시 평가하지 않는다. [8D 이미지](#8d-고정-팔-작업장-실행)와 위의 분류 평가 가상환경에서 `python -m tools.arm_cell.gazebo_sorting`을 실행한다. 외부 네트워크를 끈 컨테이너에서 [초기 자세](../tools/arm_cell/sorting_initial.py)를 첫 물리 단계 전에 적용한다. [ROS 2 감독기](../tools/arm_cell/contact_probe.py)가 양팔의 관절과 시계를 읽고 A에만 지시한다. Gazebo의 물체 접촉 쌍과 자세를 원시각 기준으로 대조한다. 접촉 쌍은 양의 법선력 측정과 구분한다.

[판정기](../tools/arm_cell/gazebo_result.py)는 지시 구간의 2 ms 접촉 시계열과 10 ms 자세 시계열을 요구한다. 한 표본이라도 비면 분류 판정을 보류한다. 실행 경로에 `result.json`을 남기고 전체 판정이 불가능하면 종료 코드 1을 반환한다. 이송 시작까지의 별도 보유 판정과 전체 분류를 구분한다. 전 구간의 로봇 충돌을 판정하는 시험은 아니다.

개발 중 초기 자세 적용 전에는 두 팔이 물체에 겹쳐 해당 실행을 제외했다. 초기화 후 시드 8100의 전체 궤적 2회(목표 실시간 배율 1.0과 0.8 각 1회)에서 두 번 모두 지지면을 벗어난 양턱 접촉과 하단 상승 10 mm 이상을 4.75초 확인했다. 두 번 모두 해제 구간 중 접촉 표본이 2개씩 누락됐다. 최종 위치가 서쪽 분류함 안이어도 **전체 판정 불가 2/2**로 유지한다. 누락 원인은 미확인이다.

# 다중 로봇 관제 설계와 시뮬레이션 검증 계획

[관제 화면](../web/ops/README.md) · [운영 API](../services/ops/README.md) · [배포와 복구](../services/ops/DEPLOY.md) · [가상 팔의 검증 범위](gazebo-policy-validation.md)

**시뮬레이션 전용.** [8A 실행기](#8a-office-실행과-기록-검증)는 Gazebo Office에서 Open-RMF에 배송과 순찰을 차례로 요청한다. [8B 관제 화면](../web/ops/README.md#다중-로봇-기록-재생)은 완료된 실행의 위치·배정·문 세션을 재생한다. [8C 모의 배차](#8c-웹-배차와-미결-처리)는 별도 원장에 임무를 등록하고 실행 중인 Office를 관측한다. 동시 경합과 가상 팔 인계는 후속 설계다.

> 운영자는 배송이 늦어졌을 때 어느 로봇이 맡았고, 어디서 누구를 기다렸으며, 팔이 물품을 인수했는지 한 화면에서 설명할 수 있어야 한다. 통신이 돌아와도 이미 실행됐을 수 있는 작업을 다시 보내지 않는다.

전체 시연 목표는 한 층, 동종 자율이동로봇(AMR) 2대, 자동문, 고정 팔 작업대 1곳이다. 배송 한 건과 반대 방향 순찰 한 건을 같은 시계에서 추적한다. 시연의 마지막은 인계 응답을 잃은 뒤 화면을 다시 열어 **최초 차단 사건과 팔 실행 횟수**를 확인하는 장면이다. 이종 이동로봇 간 입찰, 다층 승강기, 실물 제어, 실제 물체를 잡는 성능과 새 모델 학습은 범위 밖이다.

[개발 순서와 완료 조건](#개발-순서와-완료-조건) · [고정 시험과 판정표](#고정-시험과-판정표) · [연결 구조](#연결-구조와-책임) · [인계 조건](#팔-인계의-실행-조건) · [운영 API](#운영-api와-저장-구조)

## 8A Office 실행과 기록 검증

Docker가 실행 중인 환경에서 저장소 루트를 기준으로 실행한다. 첫 빌드는 ROS 패키지, [Office 소스](https://github.com/open-rmf/rmf_demos/tree/8635fa8023051be0fe1734a45524928d84e847df)와 모델을 내려받는다. 호스트의 ROS 설치나 장치 연결은 필요 없다.

```bash
bash tools/fleet_sim/run.sh
```

첫 줄의 `Office` 뒤에 실행 기록 디렉터리가 표시된다. [실행 스크립트](../tools/fleet_sim/run.sh)는 매번 새 디렉터리만 쓰기용으로 연결한다. 실행 컨테이너는 외부 네트워크·포트 공개·장치 전달 없이 동작한다. 읽기 전용 이미지, 임시 `/tmp`, 실행별 Gazebo 파티션과 ROS 도메인을 사용한다. 기존 관제 서비스나 하드웨어 드라이버를 시작하지 않는다.

[실행기](../tools/fleet_sim/office.py)는 루프백 WebSocket 수신기를 연 뒤 `rmf_demos_gz office.launch.xml`을 화면 없이 시작한다. [공식 예제](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/README.md#office-world)의 배송과 순찰을 각각 한 번만 발행한다. 사용자가 로봇을 지정하지 않는다.

1. 요청마다 `/clock` 발행자 1개와 모의 시간 3초 이상, L1 지도와 문 3개, 일정 참가자·플릿·최근 위치가 일치하는 `tinyRobot` 2대, 배차 구독자와 WebSocket 연결을 확인한다. 준비 한도는 45초다.
2. 요청을 디스크에 기록하고 준비와 기한을 다시 확인한다. 15초 안에 요청 ID에 대응하는 성공 응답과 예약 ID를 받아야 한다. 접수 중 응답만 오거나 연결이 끊기면 자동 재전송하지 않는다.
3. 배차 확정, 실행 중 담당, 기체의 작업 ID와 완료 상태를 대조한다. 담당 기체의 연속된 같은 작업 구간에서 첫 관측점 대비 최대 평면 변위가 1m 이상이어야 한다. 기체가 다른 작업을 보고하면 중단한다. 완료 대기는 임무별 600초다. 대기 한도는 모두 호스트 단조 시계로 잰다.
4. Gazebo 서버 종료 응답과 프로세스 종료를 확인한 뒤 ROS 실행기를 종료한다. 하위 프로세스 이름과 PID별 정상 종료 기록이 모두 있어야 한다. [종료 보정](../tools/fleet_sim/fix_shutdown.py)은 빌드 이미지 안에서 원본 해시를 대조하고, 시계가 멈춘 뒤의 어댑터 대기와 HTTP 서버 종료 뒤의 ROS 스레드를 정리한다. 화면 없이 실행할 때 쓰지 않는 RViz 표시 노드도 제외한다. 지도·배차·이동 규칙은 그대로 둔다.

### 관측 결과와 한계

Ubuntu 24.04 arm64 컨테이너에서 ROS 2 Jazzy, `rmw_fastrtps_cpp`, Gazebo Harmonic, `rmf_fleet_adapter` 2.7.3과 `rmf_demos_fleet_adapter` 2.4.1을 사용했다. **최종 구성으로 순차 실행 1회, 임무 2/2건 완료, 하위 프로세스 10/10개 정상 종료**를 확인했다. 동시 배차나 반복 성공률은 측정하지 않았다.

| 임무와 설정 | 자동 배정 | 요청 → 완료 관측 시각 | 경과 시간 | 최대 평면 변위 |
| --- | --- | --- | --- | --- |
| 배송 `pantry → hardware_2` | `tinyRobot2` | 3.00 → 87.71초 | 84.71초 | 5.315m |
| 순찰 `coe ↔ lounge`, `rounds=3` | `tinyRobot1` | 87.72 → 423.30초 | 335.58초 | 10.331m |

시간은 모의 시계 기준이다. 변위는 첫 관측점에서 가장 멀리 떨어진 거리다. 수신 기록 7,224건을 호스트에서 다시 검증해 두 임무의 판정이 컨테이너 결과와 일치했다. 일정 등록 메시지 9건을 참가자 번호로 대조했고, `hardware_door`와 `coe_door`에서 각각 배송·순찰 담당의 세션을 확인했다.

개발 중 첫 준비 점검은 비활성 네트워크 인터페이스 때문에 발행 전에 중단됐다. 네트워크 차단은 유지하고 활성 인터페이스가 루프백뿐인지 확인하도록 수정했다. 이후 개발 2회 모두 두 임무가 끝났지만 하위 프로세스 일부가 강제로 종료돼 위 결과에서 제외했다. 종료 처리 수정 후에는 **지도 불일치**도 따로 시험했다. 기대하는 문 목록에 존재하지 않는 문 하나를 추가하자 45초 뒤 준비 실패 1/1회, 발행 0건, 하위 프로세스 정상 종료 10/10개를 확인했다.

최종 배송에서 실행 중 상태는 모의 5.20초, 배차 확정 토픽은 5.93초에 수신했다. 도착 순서대로 상태를 덮어쓰면 실행 중인 임무가 배차 단계로 되돌아갈 수 있다. 8B는 예약 ID로 두 근거를 연결하고 각각의 관측 시각을 표시한다. `/fleet_states`의 기체 `seq`가 계속 0인 경우에도 새 위치와 중복 위치를 구별하려면 `/robot_state`의 원시각을 함께 사용해야 한다.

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

## 8B 다중 로봇 기록 재생

[실행 안내](../web/ops/README.md#다중-로봇-기록-재생) · [변환 코드](../ros2_ws/src/motionbrain_fleet_sim/motionbrain_fleet_sim/replay.py) · [조회 API](../services/ops/fleet.py) · [중계기](../web/ops/fleet.mjs) · [웹 화면](../web/ops/src/Fleet.tsx)

완료된 Office 한 회차를 읽기 전용으로 연다. 실행 중인 로봇과 연결되지 않는다. 아래 설계의 운영 DB, 발행 브리지, 일정 미러와 분리된 단계다.

1. 8A의 정상 종료와 두 임무의 배정·수행·완료를 재검증한다. 기록의 실행 번호와 지도 해시가 일치해야 한다. 위치는 원시각으로 늦은 표본을 거르고, 계획은 참가자 번호로 기체를 찾아 `plan_id`와 `itinerary_version`을 구분한다.
2. Node는 전용 유닉스 소켓의 FastAPI 한 곳에서 초당 최대 5회 공유 시계를 읽는다. 구독을 시작하거나 장애에서 복구할 때 전체 기록을 보낸다. 이후에는 공유 시각과 실행·지도·순번 정보를 보낸다. 기록 크기는 원본 사건 32 MiB, 변환 결과 JSON 90만 문자 미만으로 제한한다. 더 큰 기록의 분할 조회는 후속 과제다.
3. 수신기는 사건과 기체별 위치의 마지막 원본 순번이 해당 시각의 기록과 일치하는지 대조한다. 서버 세대가 바뀌면 기존 기록을 버린다. 탭별 일시 정지와 시간 탐색은 브라우저에서 처리한다. 한 문 세션 메시지에 여러 문이 포함되면 각 변화에 별도 사건 번호를 부여한다. 동일 시각을 선택할 때도 선택한 사건 이후의 상태를 미리 적용하지 않는다.

**검증 범위.** 8A 최종 기록 1회에서 위치 1,660건, 일정 9건, 상태 변화 110건을 읽었다. Chrome에서 장비실 문이 열린 시점의 기체 2대 표시 좌표를 원본과 대조하고, 완료된 두 임무의 예약 ID와 담당을 확인했다. 소켓 종료와 무응답을 각각 한 번 유도했고 재접속 후 선택한 시점이 유지됐다. 재생 탭이 보낸 쓰기 요청과 WebSocket 명령은 0건이었다. 재생 프로세스에는 ROS 발행 코드가 없다. 이 시험에서 별도 DDS 패킷 계측이나 동시 주행·실물 검증은 수행하지 않았다.

## 8C 웹 배차와 미결 처리

[웹 실행 안내](../web/ops/README.md#office-모의-배차) · [원장과 시험 방법](../services/ops/README.md#office-모의-배차-원장) · [발행 브리지](../services/ops/office_worker.py) · [Chrome 통합 시험](../web/ops/tests/dispatch.browser.mjs)

실행마다 하나의 시뮬레이션과 PostgreSQL 볼륨을 사용한다. 웹에서 지정할 수 있는 임무는 Office의 기본 배송과 순찰이다. 담당 로봇은 Open-RMF가 고른다. 원장에는 한 건만 등록할 수 있다. 웹에서 임의의 ROS 토픽이나 경로, 외부 주소를 전달할 수 없다.

| 확인할 내용 | 판정 근거 |
| --- | --- |
| 등록과 발행 | 등록 영수증은 DB 저장 결과다. 준비가 끝나면 지도 해시와 발행권 소진을 먼저 커밋하고 격리된 자식 프로세스에 한 번 전달한다. 발행 확인이 사라지면 실제 발행 여부는 미확인으로 남긴다. |
| 접수와 수행 | 요청 ID로 예약을 확인한 뒤 요청자, 플릿 확정, 수행 보고와 플릿의 실제 작업 소유자를 대조한다. 접수 전 배정 사건을 소급해서 사용하지 않는다. |
| 정상 완료 | 담당 로봇의 작업 소유 중 관측 변위 1 m 이상, RMF 완료, 독립적으로 읽은 사건의 판정과 자식 결과 일치, 하위 프로세스 10개 정상 종료가 필요하다. |
| 취소 | 발행권 소진 전에는 원장에서 종결한다. 실행 중에는 동일 예약에 취소 요청을 한 번만 보내고 긍정 응답과 담당 로봇의 취소 상태, 종료를 확인한다. 완료와 경합하거나 확인이 끊기면 미결이 될 수 있다. |
| 장애와 재접속 | 같은 화면을 다시 열면 기존 원장을 읽는다. 지도 관측에 오류가 있어도 원장 조회는 유지한다. API가 재시작되면 진행 건을 보류 또는 미결로 남긴다. 관리자의 중단 종결은 성공·취소 판정을 만들지 않는다. |

최종 구성의 헤드리스 Chrome 배송 시험 1/1회에서 조회 계정의 등록 제한을 확인한 뒤 운영자로 등록했다. 새로고침 후에도 요청 ID·예약 ID·담당 기체가 실행 기록과 일치했다. `tinyRobot2`의 요청은 모의 3.04초, 완료는 87.71초였고 최대 변위는 5.309 m였다. 발행 1건과 하위 프로세스 정상 종료 10/10개를 확인했다.

별도 시험에서 수행 중 취소 1/1회는 요청과 취소가 각 한 번 발행되고 취소 상태와 긍정 응답을 모두 확인했다. 발행 확인 유실·접수 응답 유실·발행 직후 DB 중단은 각각 1회 시험했다. 3/3회 모두 원장에 미결로 남았고 원본의 발행 기록은 임무마다 1건이었다. DB 중단 시험은 같은 볼륨을 다시 열고 원장 시작 처리를 거쳤다. 이 결과로 임의의 네트워크 장애에서 RMF의 정확히 한 번 실행을 보장할 수는 없다.

웹의 지도는 이 실행에서 수신한 관측을 표시한다. 계획 선은 마지막으로 받은 경로이며 전체 일정 미러나 충돌 예측을 제공하지 않는다. 원본 관측은 실행 디렉터리의 `simulation/`에 보관한다. 8B 재생기는 배송과 순찰이 모두 검증된 8A 기록 전용이다.

## 운영 사례에서 가져온 결정

공급사와 운영팀의 공개 설명을 읽고 검증할 상황을 골랐다. 각 제품의 내부 구현이나 Open-RMF 채택 여부는 공개 근거가 있는 범위에서만 해석한다.

| 공개 사례와 확인 범위 | MotionBrain에 적용할 결정 | 확인할 질문 |
| --- | --- | --- |
| [네이버랩스 1784·ARC](https://www.naverlabs.com/blogDetail?seq=34020)와 [FLOW 배송 절차](https://naverlabs.com/blogDetail?seq=10034907)는 여러 서비스와 시설을 연결하고 도착 알림과 수령 확인을 구분한다. | 배송 전체에 임무 ID 하나를 부여하고 문 통과, 정차, 인계, 인수 확인을 각각 기록한다. | 목적지에 도착해도 팔이 응답하지 않으면 어느 단계가 남는가? |
| [클로봇 CROMS](https://clobot.co.kr/croms)와 [적용 사례](https://www.clobot.co.kr/solution_example)는 다른 로봇과 설비, 물류 업무를 한 관제에서 연동한다. | 장치별 능력과 허용 시설을 등록하고 어댑터에서 공통 사건으로 변환한다. | 등록되지 않은 작업대와 지원하지 않는 조합을 발행 전에 거부하는가? |
| [헝가리 TE Connectivity의 MiR Fleet](https://mobile-industrial-robots.com/cases/te-connectivity)은 MiR200 6대의 운송 임무 우선순위와 이동을 관리한다. | 운영자가 목적을 정하고 배정과 경로 조정은 RMF에 맡긴다. | 동시 투입 때 대기 시간·두 작업의 최종 종료 시각이 순차 투입과 어떻게 다른가? |
| [Open Robotics와 싱가포르 NCS](https://www.openrobotics.org/blog/2022/9/22/open-rmf-capabilities-extended-in-collaboration-with-ncs)는 Robotmanager와 Open-RMF의 연계를 설명한다. | 기존 운영 서비스가 사용자와 이력을 관리하고 전용 브리지만 RMF에 접속한다. | 배차는 성공했지만 운영 DB가 끊긴 경우를 복구할 수 있는가? |
| [InOrbit의 장애 분석](https://www.inorbit.ai/product)은 과거 로봇 데이터를 다시 탐색하는 기능을 제공한다. | 경보에서 해당 시점의 지도·일정·관측·판단·결과로 이동한다. | 목록 밖으로 밀린 임무도 같은 근거로 재구성되는가? |

[rmf-web](https://github.com/open-rmf/rmf-web)은 초기에 상태를 대조할 참조 화면으로 쓸 수 있다. 운영 계정·작업 이력·장애 처리는 기존 서비스를 유지한다. [VDA 5050](https://www.vda.de/en/news/publications/publication/vda-5050)은 상위 제어기와 이동로봇의 작업·상태 교환, [MassRobotics 표준](https://www.massrobotics.org/what-is-the-massrobotics-amr-interoperability-standard/)은 기종 간 위치·상태 공유 요구가 생길 때 비교한다. 현재는 Office 어댑터로 필요한 동작을 먼저 검증하고 두 규격의 호환성을 주장하지 않는다.

## 시험 장면을 고른 근거

[Office 지도](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/rmf_demos_maps/maps/office/office.building.yaml)의 L1, `graph_idx=0`에 있는 양방향 통행로 30개를 사용했다. 원본 `vertices`의 0부터 시작하는 번호로 양 끝점을 잇고, 도면상 직선 길이를 가중치로 최단 경로를 구했다. 번호는 생성된 주행 그래프의 ID와 다를 수 있다.

| 목적 | 출발 → 도착 | 계산한 원본 정점 순서 | 해석 |
| --- | --- | --- | --- |
| 기본 배송 | `pantry → hardware_2` | `44 → 43 → 45 → 46 → 66 → 50` | 46–66이 `hardware_door` 선분을 가로지른다. |
| 공식 순찰 예시의 한 구간 | `coe → lounge` | `52 → 64 → 49 → 40 → 48 → 59 → 47` | `coe_door`를 지나지만 배송 구간과 공유하는 변이 없다. |
| **경합 시험 후보** | `patrol_C → coe` | `55 → 46 → 45 → 43 → 61 → 60 → 41 → 49 → 64 → 52` | 배송과 `43–45–46` 두 변을 반대 방향으로 쓴다. |

두 기체가 각 출발점에서 등속으로 출발한다고 가정했다. 지도 `measurements` 3개의 거리/도면 길이 비율을 산술평균한 약 0.0084655 m/도면 단위와 [기체 설정](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/rmf_demos/config/office/tinyRobot_config.yaml)의 선속도 0.5 m/s를 적용하면 공유 구간을 점유하는 시간은 배송의 경우 출발 후 2.95초부터 13.72초까지, 순찰은 1.41초부터 12.18초까지다. 순찰 출발을 0·10·20초 늦추면 두 구간의 겹침은 각각 약 **9.22·2.31·0초**다.

이는 시험 입력을 고르는 단순 계산이다. 충전소에서 출발점까지의 이동, 회전·가속, 적재 대기, 배차와 우회는 제외했다. 실제 시험은 같은 초기 배치에서 요청 간격을 바꾸고 **관측한 출발 시차**와 수정된 일정을 기록한다. 두 임무가 한 대에 몰리거나 시공간 경합이 발생하지 않았다면 그 회차를 남기고 경합 대응은 미검증으로 표시한다. 별도 재현 시험에서만 기체를 지정하고 자동 배차 결과와 분리한다.

## 연결 구조와 책임

아래는 동시 운행과 팔 인계까지 포함한 목표 구조다. 현재 웹 배차는 분리된 Office 전용 API·원장과 프로세스 내부 브리지를 사용한다. 운영 DB의 장치별 작업과 연결하지 않는다.

```mermaid
flowchart LR
    UI["React 관제"] <-->|"조회·인증된 임무 요청"| GW["Node.js 중계"]
    GW <-->|"허용된 API"| OPS["FastAPI 운영 서비스"]
    OPS <-->|"임무·점유·사건"| DB[("PostgreSQL")]
    subgraph SIM["격리된 시뮬레이션"]
        B["MotionBrain 브리지"]
        R["Open-RMF 배차·일정"]
        F["플릿 어댑터·문 관리자"]
        G["Gazebo Office"]
        H["인수 처리기·가상 팔"]
        B <-->|"요청·배정·상태"| R
        R <--> F
        F <--> G
        F <-->|"인수 요청·결과"| H
        B <-->|"인계 허가·결과"| H
        G -->|"위치·문·접촉 관측"| B
    end
    B <-->|"내부 API"| OPS
```

- **관제**는 임무 의도와 허용된 작업대, 사용자 권한, 감사 이력과 화면을 담당한다. **RMF**의 Dispatcher는 플릿에 입찰을 요청하고 플릿 어댑터가 기체와 실행 일정을 관리한다. 한 플릿의 두 기체에 대한 배정만 측정한다. [교통 일정의 충돌](https://osrf.github.io/ros2multirobotbook/rmf-core_faq.html)은 계획상 점유 영역의 문제다. Gazebo에서 관측한 기체 간 거리와 접촉을 별도로 판정한다.
- **실행 경계**는 새 `ros2_ws/src/motionbrain_fleet_sim`에 둔다. `rclpy`로 작업·시설 메시지를 변환하고 일정 읽기만 작은 C++ 노드로 분리한다. 기존 [팔 임무 상태기](../ros2_ws/src/motionbrain_mission/motionbrain_mission/mission_flow.py)는 검출·정렬·확인을 다룬다. AMR 배차에 이 상태기를 확장하거나 하드웨어 인터페이스를 기동하지 않는다.
- **격리**는 별도 Compose 프로젝트·빈 DB 볼륨·전용 비밀·내부 네트워크로 구성한다. 시뮬레이터와 브리지는 같은 격리 환경에 두고 실행별 `ROS_DOMAIN_ID`와 `GZ_PARTITION`을 쓴다. 호스트 네트워크·장치 전달·운영 원장·실물 주소·하드웨어 드라이버를 제외한다. ROS와 Gazebo 포트는 외부에 열지 않는다. 관제는 기존 루프백 경계를 유지한다. 기본 배포에서는 기능을 끈다.
- **버전**은 [기존 ROS 2 CI](../.github/workflows/ros2.yml), [Gazebo 지원 조합](https://gazebosim.org/docs/harmonic/ros_installation/), [공식 데모](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/README.md#office-world)에 맞춰 Ubuntu 24.04·ROS 2 Jazzy·Gazebo Harmonic을 쓴다. [Jazzy 의존성 목록](https://github.com/open-rmf/rmf/blob/jazzy/rmf.repos)에서 시작해 실제 빌드된 전 저장소 SHA, 이미지 다이제스트, RMW, 지도·모델 해시와 CPU 아키텍처를 고정한다. 아래 링크의 소스 검토 버전은 빌드 성공을 보증하지 않는다.

## RMF에서 읽을 근거

| 사건 | 연결 지점과 판정 |
| --- | --- |
| 요청과 접수 | [배송 요청 예제](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/rmf_demos_tasks/rmf_demos_tasks/dispatch_delivery.py)와 같이 `task_api_requests`에 `ApiRequest`를 발행한다. 자동 배차는 `dispatch_task_request`, 시험용 지정은 `robot_task_request`로 분리한다. `task_api_responses`에서 같은 `request_id`의 [응답 유형](https://github.com/open-rmf/rmf_internal_msgs/blob/e0abb56ea8ee1ac99abd1cd86c46fb8c3bcc3466/rmf_task_msgs/msg/ApiResponse.msg)을 확인한다. `TYPE_ACKNOWLEDGE`는 접수 중이다. `TYPE_RESPONDING`의 성공·오류를 구분하고 성공 시 `state.booking.id`를 보존한다. |
| 배정과 완료 | [Dispatcher](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_task_ros2/src/rmf_task_ros2/Dispatcher.cpp)의 `dispatch_states`로 입찰·선정·할당 실패를 관측한다. 내부 WebSocket 수신기를 `server_uri`로 설정해 [TaskManager](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_fleet_adapter/src/rmf_fleet_adapter/TaskManager.cpp)의 `task_state_update.data`에서 `booking.id`, `assigned_to.group/name`, `status`를 대조한다. 대기 중 담당 변경은 이력으로 남긴다. 접수 응답이나 플릿 선정만으로 실제 담당·완료를 확정하지 않는다. |
| 지도와 궤적 | 생성된 `nav_graphs/0.yaml`과 건물 지도, 월드 변환을 같은 버전으로 묶는다. [플릿 상태](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_fleet_adapter/src/rmf_fleet_adapter/agv/FleetUpdateHandle.cpp#L1186-L1203)의 `/fleet_states`는 `seq=0`, `path=[]`일 수 있다. [일정 미러](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_traffic_ros2/include/rmf_traffic_ros2/schedule/MirrorManager.hpp)의 참가자·일정 버전·시각별 계획, 플릿 보고 위치, Gazebo 사후 궤적을 별도 층으로 그린다. 일정 누락 시 경유점을 직선으로 이어 계획을 만들어 내지 않는다. |
| 경합과 시설 | `rmf_traffic/negotiation_notice`와 `negotiation_conclusion`을 [conflict_version과 resolved](https://github.com/open-rmf/rmf_internal_msgs/blob/e0abb56ea8ee1ac99abd1cd86c46fb8c3bcc3466/rmf_traffic_msgs/msg/NegotiationConclusion.msg)로 연결한다. 사전 경로 조정, 실제 협상, 결과 미수신을 구분한다. [문 관리자](https://osrf.github.io/ros2multirobotbook/simulation.html)와 [DoorOpen](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_fleet_adapter/src/rmf_fleet_adapter/phases/DoorOpen.cpp)에 맞춰 요청·해당 문 `door_states`의 열림·`door_supervisor_heartbeat`의 해당 세션·통과·세션 반납·닫힘을 각각 기록한다. |
| 시계와 신선도 | Office의 `/clock` 발행자는 하나로 유지하고 참여 노드는 `use_sim_time=true`를 쓴다. `run_id`, 지도 버전, 원본 `sim_ns`, 브리지 수신 순번·단조 시각, DB `recorded_at`, 화면 수신·표시 시각을 분리한다. 큰 정수는 JSON에서 10진 문자열로 보낸다. 다른 프로세스의 단조 시각끼리 빼지 않는다. 과거 메시지의 재수신·연결 심박은 새 관측으로 인정하지 않는다. 시계 정지·역행·세대 변경 시 캐시와 허가를 폐기한다. `run_id`는 한 번 띄운 환경에만 쓰며 시계 역행 시 새 실행으로 분리한다. |

지도 좌표는 층과 좌표계, m·rad, 원점·회전·축 방향을 포함한다. 화면에서만 Y축을 변환한다. 서로 일직선상에 없는 기준점 3개 이상으로 맞추고 별도 검증점과 방향으로 오차를 측정한다. 지도 해시·층 불일치나 허용 오차 초과 시 겹쳐 그리기와 인계를 차단한다. [데모 플릿 관리자](https://github.com/open-rmf/rmf_demos/blob/8635fa8023051be0fe1734a45524928d84e847df/rmf_demos_fleet_adapter/rmf_demos_fleet_adapter/fleet_manager.py)의 경로 명령 번호를 RMF 작업 ID로 변환하지 않는다.

## 팔 인계의 실행 조건

공식 Office의 `coke_dispenser`와 `coke_ingestor`는 물품을 순간 이동시키는 모의 시설이다. 먼저 그대로 배송을 검증한다. 팔을 연결하는 장면에서는 `pantry`의 `pickup.handler=mb_supply`와 `hardware_2`의 `dropoff.handler=mb_arm_in`을 짝으로 바꾼다. 두 전용 처리기는 같은 모의 화물의 출고와 인수를 기록한다. 기본 순간 이동 처리기와 섞거나 한 요청에 두 처리기가 응답하지 않도록 한다.

1. **식별과 점유.** [Delivery](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_fleet_adapter/src/rmf_fleet_adapter/tasks/Delivery.cpp#L143-L146)는 현재 작업 ID를 `request_guid`로 넘긴다. `transporter_type`에는 플릿 소유자 정보가 들어간다. 한 임무의 한 번의 하차만 지원한다. `(run_id, booking_id, target_guid, 방향)`으로 요청을 찾고 실제 담당 기체·도착 기체·작업대·화물 명세를 대조한다. 팔과 작업대 점유, 인계 번호를 한 트랜잭션에서 확보한다.
2. **실행 전 확인.** 팔 동작을 허가하기 직전에 실행 중인 임무, 유효한 점유, 신선한 위치·속도, 정차 지속, 작업 구역 내 기체 한 대, 팔 준비·출력 OFF, 적재 확인을 모두 요구한다. 초기 시험값은 위치 반경 0.30 m, 선속도 크기 0.02 m/s 이하, 각속도 크기 0.05 rad/s 이하를 모의 시간 1초 연속 관측하는 것이다. 원본 나이와 연속 표본 간격은 각각 모의 0.5초 이내, 마지막 수신 후 경과 시간은 단조 시계로 1초 이내로 제한한다. 독립 위치·속도 관측을 확보하지 못하면 보류한다. 전용 장면의 적재는 모의 화물 ID와 보유 주체를 기록한 소프트웨어 상태로 한정한다. 물리적 운반·접촉으로 해석하지 않는다.
3. **한 번 실행.** 허가한 한 축의 방향·출력·기한, 나머지 축의 OFF, 점유와 AMR 정차·신선도 유지, 취소 여부를 실행 중 확인한다. 하나라도 어긋나면 취소한다. [기존 가상 팔 포트](../learning/gazebo_engine_port.py)와 [제한 실행기](../learning/action_execution.py)로 모의 관절 한 축의 유한 동작 한 건을 연결한다. [기존 시험 진입점](../tools/run_gazebo_policy.py)은 별도 월드를 직접 진행하고 사전 시험도 수행하므로 인계마다 통째로 호출하지 않는다. 팔은 별도 Gazebo 파티션과 시계로 격리하고, 두 월드 사이는 인계 ID와 양쪽 실행 세대·결과로 연결한다. 한 월드의 시간을 다른 월드의 정차 시간으로 쓰지 않는다.
4. **종료와 인수.** 동작 종료·5축 출력 OFF·관절 정지·AMR 정차 유지와 모의 화물 귀속 변경을 확인하고 인수 결과를 저장한 뒤 `ingestor_results`에 `SUCCESS`를 응답한다. RMF의 같은 작업 완료까지 있어야 배송 완료다. 기체가 구역을 벗어났다는 관측 전에는 작업대를 다음 기체에 주지 않는다. 취소·관측 만료 시 후속 허가를 막고 진행 중인 팔은 독립적으로 취소·종료를 확인한다. 결과가 불명확하면 점유를 유지하고 실행 회차를 중단한다.

**반복 요청은 정상적으로 발생한다.** [Jazzy IngestItem](https://github.com/open-rmf/rmf_ros2/blob/5ba578b329c805a3c71592f6f7188cbfe16d7d9f/rmf_fleet_adapter/src/rmf_fleet_adapter/phases/IngestItem.cpp)은 벽시계 1초마다 요청할 수 있고 ACK 뒤 큐에서 ID가 사라지면 완료로 추정할 수 있다. 이 단계의 `cancel()`도 동작을 수행하지 않는다. `ingestor_requests` 중복에는 저장된 ACK 또는 확정 결과만 반환한다. 전용 처리기는 `ingestor_results`로만 응답하고 `ingestor_states`를 발행하지 않는다. 실패나 미결일 때 빈 큐가 성공으로 해석되는 일을 막기 위해서다. `ACK → FAILED` 응답 유실 뒤 같은 요청이 오면 저장한 실패 영수증을 반환한다. 취소 요청·외부 완료가 팔의 정지를 대신할 수 없다. 인계 중 AMR 이탈, 취소와 성공의 경합, ACK 후 처리기 재기동을 각각 주입한다.

## 운영 API와 저장 구조

[기존 스키마](../services/ops/schema.sql)의 `jobs.device_id`는 필수이며 `one_owner`는 보류·미결 장치도 점유한다. [저장 로직](../services/ops/store.py)은 `runtime` 한 행으로 쓰기 순서를 정하고 API 인스턴스를 구분한다. 이 경로에는 업무 전이만 기록한다. 배차 전 임무와 고빈도 위치를 가짜 장치·팔 명령으로 저장하지 않는다.

| 추가할 데이터 | 키와 불변 조건 |
| --- | --- |
| `ops.fleet_runs`, `ops.missions` | 실행 세대·지도·환경·시드, 임무 UUID·유형·버전·상태·최초 차단 사건을 저장한다. 임무 수준 장애는 `fleet_events`에 연결해 배차 전에도 기록한다. 배차 실패도 임무 1건이다. |
| `ops.mission_legs` | 이동·팔 단계를 분리한다. 배정 후보는 사건으로 보존하고 실제 실행 기체 확인 시 장치별 `jobs`와 `attempts(job_id, number)`를 연결한다. 기존 장치 출처는 `simulation`만 허용하고 팔은 인계 준비부터 점유한다. 재배정으로 이전 시도를 덮어쓰지 않는다. |
| `ops.fleet_requests`, `ops.fleet_events` | 요청 키, 사용자·경로·본문 지문, `run_id`, 브리지 세대, `request_id`, 응답의 `booking_id`를 연결한다. 발행 시도는 요청별 최대 한 번이다. 실행 안에서 배차 ID는 임무 하나에만 연결된다. 임무 버전별 전이와 근거를 추가 전용으로 남긴다. |
| `ops.handoffs`, `ops.resource_claims` | 인계 키와 단계별 영수증을 보존한다. 활성 점유는 실행·자원별 부분 유일 인덱스로 배타 처리한다. 기한 경과만으로 점유를 풀지 않는다. |

### 요청 한 건의 경로

1. `operator`가 `POST /v1/fleet/missions`로 `run_id`와 허용된 `scenario_id`를 보낸다. 예를 들어 `office_delivery`는 서버가 출발지·목적지·처리기를 결정한다. `Idempotency-Key`는 UUID다. 같은 키·같은 요청에는 최초 영수증을 반환하고, 본문·사용자 충돌이나 변경 요청의 오래된 `version`은 409로 거절한다. 응답에는 `mission_id`와 버전을 담는다.
2. 내부 전용 브리지가 준비 검사 후 발행권을 가져간다. 한 API 워커에서 현재 인스턴스·실행·브리지 세대를 잠금 아래 검사하고, 발행권 소진과 외부 요청 ID를 **먼저 커밋**한다. 새로 권한을 받은 호출만 한 번 발행한다. 영수증 재조회는 발행권이 없다. 커밋 직후 죽어 실제 발행이 0건일 수도 있다. 결과 미확인을 감수하고 중복 발행을 막는다.
3. `queued → dispatching → accepted → executing → handing_over → succeeded`를 임무 기준으로 기록한다. 순찰은 인계 단계를 생략한다. `assigned_to`의 실제 실행과 대조한 장치별 전이는 기존 `assign → check → start` 규칙을 사용한다. `held`는 실행 전 근거 부족, `unresolved`는 발행·실행 결과 불명이다. 확정된 거절·실패·취소는 각각 구분한다. 장치별 시도와 임무 전체의 성공률은 별도로 집계한다. 배차 전 오류도 첫 사건 ID로 조회할 수 있어야 한다.
4. `POST /v1/fleet/missions/{id}/cancel`은 별도 키와 버전을 쓴다. 발행권이 남아 있을 때만 같은 잠금에서 이를 무효화하고 취소를 확정한다. 소진 뒤에는 송신 직전이라도 `cancel_pending`으로 둔다. 브리지는 취소를 알면 송신을 막는다. 작업 ID와 담당 주체가 확정된 경우에만 취소 요청을 한 번 보낸다. 배차 대기·선정 중은 Dispatcher의 `cancel_task` 서비스, 배차 완료·기체 지정 작업은 TaskManager의 `cancel_task_request`를 쓴다. 경계에서 거부되거나 응답이 없으면 다른 경로로 재시도하지 않는다. 늦은 배정과 종료를 대조하고 근거가 부족하면 미결로 남긴다. 늦은 성공이나 순서가 뒤집힌 응답은 원본과 함께 대조하며 이미 닫은 상태를 자동으로 되돌리지 않는다. 일반 `/v1/jobs` 등록·전이 경로에서 전용 장치와 소유 작업에 대한 우회를 차단한다.
5. 재시작·응답 유실 시 `request_id`와 `booking.id`, 사용 가능한 요청 라벨·사건을 대조한다. Dispatcher의 응답 캐시는 프로세스 메모리에 한정된다. ROS의 `reliable + transient_local` 구독에 이전 발행이 재전달될 수 있어 송신자는 요청 단위로 종료하고 Dispatcher 교체 시 기존 실행 전체를 격리한다. 기존 송신자와 시뮬레이터의 종료가 확인되기 전 새 세대를 열지 않는다. 이전 세대의 메시지는 읽기 대조에만 쓴다. `admin`은 미결 사유와 처분을 남기고 중단으로 종결할 수 있다. 자동 재발행·자동 재개·성공 대체는 없다.

## 운영자가 보는 화면과 장애 복구

[기존 중계](../web/ops/gateway.mjs)의 `/live`와 [단일 팔 모의 조작](../web/ops/simulator.mjs)은 유지한다. [`/v1/monitor`](../services/ops/api.py)의 최근 작업 30개·작업별 사건 12개와 [기존 메시지 형식](../web/ops/src/protocol.ts)은 전체 임무 복원에 쓰지 않는다.

| 화면 | 조작과 근거 |
| --- | --- |
| `#fleet` 지도 | [메뉴와 기능 조회](../web/ops/src/main.tsx)에 `fleet`을 추가한다. 상단에 ‘시뮬레이션 전용’, 실행 번호·시계·연결 상태를 고정한다. 2D 지도에 계획 점선, 관측 실선, 방향·대기 위치·문·작업대를 표시한다. 기체별 관측 만료 시 마지막 위치와 경과 시간을 표시하고 보간을 멈춘다. 기체 목록과 키보드로도 같은 대상을 선택한다. |
| 임무 상세 | 배차 요청·담당 변경·문 대기·정차·팔 인계·종료를 한 시간축에 둔다. 선택한 사건에서 당시 계획과 관측, 최초 보류 사유와 관련 작업 ID를 함께 본다. 현재 상태와 과거 재생을 분리하고 재생 중 쓰기 요청을 금지한다. |
| 장애 상세 | 확인·조치·해결 이력과 원인을 분리한다. ‘요청 응답 없음’, ‘정차 관측 만료’, ‘팔 종료 확인 불가’에 서로 다른 증거를 제시한다. 재접속 뒤에도 임무 ID·선택 사건·키보드 초점을 복원한다. |

**읽기.** 브리지는 별도 자격으로 내부 API에 사건과 기체별 최신 관측을 전달한다. FastAPI 한 워커가 위치 최신값만 메모리에 유지하고 Node가 전용 `GET /v1/fleet/snapshot`을 공유 조회해 읽기 전용 `/fleet` WebSocket으로 보낸다. 초기 화면 갱신은 최대 5 Hz다. 전이 시점의 위치·일정 버전·근거는 DB에 보존하고, 정밀 궤적과 접촉 원본은 실행별 로컬 기록에 남긴다. 재생에 쓸 축약 궤적은 시간 구간별로 분할 저장한다. 자료가 없으면 구간 누락을 표시한다.

**재동기화.** 스냅샷에는 `instance, run_id, map_hash, event_cursor, pose_seq`를 싣는다. DB의 일관된 조회 시점과 기체별 관측 시점을 구분한다. 늦은 클라이언트에는 위치를 최신값으로 합치고 버퍼 상한 초과 시 연결을 닫는다. 전이는 `GET /v1/fleet/missions/{id}/events?after=…`로 페이지 끝까지 보충한다. ID는 연속을 가정하지 않는다. 세대가 달라지면 캐시를 버리고 새 스냅샷부터 대조한다. 선택된 과거 임무는 읽기 전용으로 유지한다.

**쓰기.** 새 `/fleet-control` 연결에서만 [기존 소켓별 인증 방식](../web/ops/access.mjs)을 적용한다. Host·Origin, 메시지 크기·형식, 역할과 작업 종류를 매번 검사하고 등록·취소·미결 종결만 해당 API로 전달한다. 조회 계정의 승격, 임의 URL·토픽·속도·관절 명령은 허용하지 않는다. 토큰은 URL·로그·브라우저 영구 저장소에 남기지 않는다. 브리지 자격은 사용자·기존 중계 자격과 분리한다. 기존 POST 16 KiB 제한을 유지한다.

**운영과 복구.** `ops` 스키마에 반복 적용 가능한 `fleet.sql`을 추가해 [새 설치와 기존 볼륨](../services/ops/compose.yaml), [백업 복원](../services/ops/recovery.py)에서 같은 버전과 권한을 확인한다. 복원 검증은 이관 뒤 일반 API의 `store.takeover`와 브리지를 기동하지 않고 읽기 전용 연결로 백업 시점의 임무·사건 수, 최종 버전과 미결 점유를 대조한다. 복원본에서 발행하지 않는다. DB 준비와 시뮬레이션 발행 준비를 분리한다. DB 쓰기 불가, 브리지 단절, 필수 관측 누락 시 새 발행을 차단한다. 중단·대조는 가능한 범위에서 유지하고 기록 공백을 표시한다. Grafana에는 배차 대기·구간 대기·미결 수·마지막 관측 나이·재동기화 지연을 둔다. Prometheus 라벨은 유형·결과 등으로 제한하고 임무 ID는 사건 조회에 쓴다.

## 개발 순서와 완료 조건

1인 개발 기준 추정이다. **첫 7–10일은 두 대의 운송 관제와 경합 확인**, 이어서 5–8일은 팔 인계와 복구 검증에 배정한다. 설치 환경과 가상 팔 결합에 따라 조정한다. 단계별로 해당 시험과 문서를 같이 반영한다.

| 순서 · 예상 작업일 | 바꿀 경로와 의존성 | 다음 단계로 넘어갈 근거 |
| --- | --- | --- |
| A · 1~2일 | [Office 실행기](../tools/fleet_sim/)에서 빌드 입력을 검사하고 격리 실행·종료와 기록 검증을 수행한다. | 두 기체와 시계 1개, 기본 배송·순찰 각 1건에서 요청→배정→종료를 대조한다. 문·일정·기체 관측의 실제 토픽과 QoS를 기록한다. |
| B · 2일 | [기록 재생](#8b-다중-로봇-기록-재생)에서 `motionbrain_fleet_sim`, FastAPI 조회, Node 구독과 React 지도를 연결한다. | 같은 기록을 재생해 지도와 실제 배정, 기체별 신선도, 늦은 메시지 폐기를 확인한다. 재생 중 RMF 발행 0건. |
| C · 2~3일 | `services/ops/fleet.sql`·`dispatch.py`, 전용 API와 브리지 발행, 인증된 웹 양식을 연결한다. B의 구독에 실제 임무를 싣는다. | 웹에서 배차 한 건을 끝까지 추적한다. 권한 거부·동시 등록·중복·DB 중단·응답 유실 후 동일 임무의 외부 발행은 최대 1회다. |
| D · 2~3일 | A~C에 일정 미러, 시설 사건, 경합 시험과 초기 장애 재생을 더한다. | 두 대의 실제 실행 및 경합 조정 근거, 문 통과, 접촉·기한 판정을 확보한다. 한 대만 움직이면 다중 검증은 미완료다. |
| E · 3~5일 | C·D에 `mb_supply`·`mb_arm_in`과 가상 팔을 연결한다. 모의 응답으로 실패 경계를 먼저 검증한 뒤 Gazebo 팔 실행으로 교체한다. | 정상 인계와 조건 부족·중복·응답 유실을 구분한다. 모의 응답만으로 팔 연동을 완료 처리하지 않는다. |
| F · 2~3일 | [관제 CI](../.github/workflows/ops.yml)와 ROS 2 빌드·시험 패키지 목록, Docker 복사 허용 목록, 모니터링과 복원 검사를 갱신한다. | 새 설치·기존 DB 이관·별도 복원에서 이전 이력 보존과 발행 차단을 확인한다. 브라우저 회귀, 아래 고정 시험과 측정 조건을 공개 가능한 형태로 요약한다. |

### 고정 시험과 판정표

개발 중 경로와 임계값을 조정한 뒤 지도·기체·소프트웨어·초기 자세·시드·요청 순서·시간 한도·판정 규칙을 고정한다. 각 조건의 최초 실행부터 결측·중단·개입·미시작을 남긴다. 아래 수치들은 시험 계획이며 측정값이 아니다.

| 시험 | 입력과 분모 | 통과 기준 또는 보고할 값 |
| --- | --- | --- |
| 배차·경합 | 같은 두 임무를 순차 요청, 동시 요청, 순찰 10초·20초 지연으로 투입한다. 조건별 5회, 총 20회·40임무다. 순차도 RMF를 사용한다. | 조건별 양쪽 완주 수/5와 임무 성공 수/10, 실제 배정, 일정 변경·협상, 최소 간격, 접촉, 문 대기, 두 임무가 끝날 때까지의 시간을 비교한다. 기한은 첫 요청부터 모의 300초, 멈춤 감시는 벽시계 600초로 시작한다. 더 빠르다고 가정하지 않는다. |
| 시설·시계 | 문 열림 누락, 세션 불일치, 기체 관측 단절, 시계 정지·역행, 지도 불일치를 각각 3회 주입한다. | 유효한 문 세션 없이 통과 0건, 유효성 상실 뒤 새 인계 0건. 실제 통과·진행 여부는 Gazebo에서 대조한다. 화면 경고만으로 통과 처리하지 않는다. |
| 인계 | 정상 5회, 중복 요청·두 기체 동시 접근·팔 응답 유실·ACK 후 실패 응답 유실·취소 경합·처리기 재시작 각각 3회. | 정상은 같은 임무의 인수·종료·출력 근거 5/5를 목표로 한다. 이중 점유·중복 팔 실행·거짓 완료 0건. 실패 영수증 재조회 일치 3/3. 유실 시 이미 한 번 실행됐을 가능성을 보존한다. |
| 복구 | 발행권 커밋 직전·직후 중단, 소진 후 송신 직전 취소, 배차 확정과 취소 경합, 송신 후 응답 유실, DB 중단, API 교체, Dispatcher 교체, 백업 복원을 각각 3회 시험한다. | 발행권 없는 송신·중복 작업 생성·미결 자동 재개·결과 불명인 취소 확정 0건. DB 이력과 별도 수신 기록을 대조한다. 복원 시점 이후의 누락 가능성을 표시한다. |
| 웹 부하 | 두 기체, 조회 탭 10개, 10분, 탭별 강제 재접속 3회. 30개 작업·12개 사건을 넘기는 이력도 넣는다. | WebSocket 수신→DOM 반영 직후 첫 애니메이션 프레임 p95 ≤ 200 ms, 일반 조회 p95 ≤ 300 ms, 네트워크 복구→복구 시점의 서버 커서 이상 반영 30/30회 각각 ≤ 3초. 표본 수·병합·누락·타임아웃·단절·CPU·메모리와 실제 갱신률을 병기한다. |

- **차단 조건**은 실물 경로 노출, 기체 간 또는 기체와 문·벽 사이의 접촉, 이중 점유·발행, 근거 없는 완료다. 발생 즉시 해당 실행을 중단하고 첫 원인을 남긴다. Gazebo 물리 단계의 접촉과 형상 간격을 기록하고 알려진 겹침을 검출하는 대조 시험을 먼저 한다. 계측이 없거나 끊긴 구간은 판정 불가다. 계획상 양보·우회가 확인된 경합 한 건 이상과 양쪽 완주가 있어야 경합 대응을 입증한다. 협상 자체는 통지와 결론이 모두 있을 때만 주장한다.
- **회귀 검사**는 매 변경에서 메시지·DB·브라우저 계약을 검사하고, 통합 변경에는 격리한 헤드리스 Office 단기 시험을 포함한다. 전체 반복 시험은 고정한 환경에서 별도로 수행한다. 단일 장치 [기존 모의 운전](../services/ops/soak.py)과 다중 로봇 부하를 합치지 않는다. 웹 지연 지표에는 로봇 제어·물리 정지 기한을 적용하지 않는다.
- **분석 증거**는 정상과 실패를 같은 임무 구조로 남긴다. 결정 전에 이용 가능한 상태·후보·배정 근거와 결정 후 궤적·접촉·인수 판정을 분리한다. 먼저 규칙 기반 정차 판정을 도착 이벤트만 보는 오프라인 기준과 비교해 잘못 허용한 건수·불필요한 보류·판정 불가를 집계한다. 사후 정답은 별도 Gazebo 원본으로 채점하고, 기준선은 실행에 연결하지 않는다. [기존 추론 서비스](../services/vision/README.md)의 `controlEligible=false`는 유지한다.
- **재현 자료**는 실행 환경과 명령, 분모가 있는 결과표, 정상과 유실 사례의 짧은 화면 재생, 최초 차단 사건에서 원인까지의 설명으로 구성한다. RViz는 좌표·일정 확인, Rerun은 시간축 대조에 쓴다. MuJoCo는 팔 접촉 가정을 따로 비교할 필요가 있을 때, W&B는 고정 모델·정책 비교가 생길 때 검토한다. 원본과 자격 정보는 공개하지 않는다.

# MotionBrain 관제 운영 백엔드

FastAPI와 PostgreSQL 16으로 모의 작업과 과거 기록을 관리한다. API는 작업의 단계, 양안 관측, 추론 모델, 명령 기록, 출력 확인과 장애 이력을 연결한다. 등록 가능한 장치 출처는 `simulation`과 `recording`이다. 실행 중이라는 표시는 운영 기록의 상태다. 서버에는 실물 명령 전송, 자동 재개, 카메라 접속과 학습 경로가 없다.

React 콘솔을 포함한 Ubuntu 설치와 재시작은 [관제 플랫폼 배포와 복구](DEPLOY.md)를 따른다.

[다중 로봇 관제 설계](../../docs/fleet-simulation.md)에서 Office 모의 배차의 검증 범위와 고정형 로봇팔 작업장의 점유·복구 시험 계획을 설명한다.

## Office 기록 조회

[8A의 정상 종료 기록](../../docs/fleet-simulation.md#8a-office-실행과-기록-검증)은 별도 [FastAPI 앱](fleet.py)에서 읽는다. 재생은 기본 배포에서 꺼져 있다. 운영 DB 접속이나 ROS 설치 없이 저장소 루트에서 Python 3.12 이상으로 검증할 수 있다.

```sh
python3 -m venv .local/fleet-venv
. .local/fleet-venv/bin/activate
python -m pip install -r services/ops/requirements-fleet.txt httpx==0.28.1
python -m unittest services.ops.test_fleet
```

서버 시작 시 선택한 디렉터리 한 곳의 `run.json`, `assets.sha256`, `graph.yaml`, `events.jsonl`, `result.json`을 대조한다. 완료·순서·지도 확인에 실패하면 시작하지 않는다. 해시 검사는 파일 혼입을 검출한다. 신뢰할 수 있는 로컬 실행 기록만 사용한다.

전용 유닉스 소켓에서 `GET /v1/fleet/snapshot`만 제공한다. 첫 조회에 모의 시계가 시작되고 시계가 끝에 도달하면 멈춘다. 최초 응답은 그래프·관측·계획·상태 전이 전체를 포함한다. 같은 프로세스에 `?known=<instance>`로 조회하면 시계와 실행·지도 식별자, 사건·위치별 마지막 수신 순번만 돌려준다. 시간은 모의 밀리초이며 `at`은 수신 시각, 위치의 `stamp`는 시뮬레이터 원시각이다. `pose_seq`는 기체별 최신 관측의 기록 순번이다. 이 경로에서는 팔 제어 서비스와 운영 DB 수명 주기를 시작하지 않는다.

## 시작과 종료

저장소 루트에서 Python 3.12와 Docker Compose v2를 사용한다. 프로젝트 이름과 로컬 포트를 워크트리마다 다르게 지정한다. 아래에서 인증 정보 생성은 처음 한 번만 실행한다.

```sh
export OPS_SECRETS="$PWD/.local/ops-secrets"
export COMPOSE_PROJECT_NAME=motionbrain-ops-dev
export OPS_PORT=18475
python3.12 -m services.ops.bootstrap "$OPS_SECRETS"
docker compose -f services/ops/compose.yaml up --build -d --wait
curl -fsS "http://127.0.0.1:$OPS_PORT/readyz"
```

종료할 때는 같은 환경 변수를 유지하고 `docker compose -f services/ops/compose.yaml down`을 실행한다. 볼륨에 기록이 남는다. 최초 빈 볼륨에서만 `schema.sql`을 적용한다. 기존 볼륨은 업그레이드 전에 백업한다. Compose는 DB가 준비되면 일회성 `migrate` 서비스에서 `decisions.sql`을 한 트랜잭션으로 적용한 뒤 API를 기동한다. 버전 1의 감사·명령 이력 테이블 추가와 해당 권한 부여만 지원한다. 기존 행이나 사용자 토큰은 변경하지 않는다. 기본 스키마 버전이 다르거나 적용에 실패하면 새 API를 기동하지 않는다. 자격 증명 파일을 덮어쓰지 말고 볼륨과 함께 보호한다.

DB는 내부 네트워크에서만 접근한다. API는 전용 DB 계정으로 실행하고 호스트에는 루프백으로만 공개한다. DB 관리자 비밀번호는 API에 제공하지 않는다. API 계정은 감사 이벤트를 수정하거나 삭제할 권한이 없다. 신뢰할 수 있는 로컬 개발 환경에서 사용한다. 외부 공개용 TLS, 조직 계정 연동, 자격 증명 교체 자동화는 포함하지 않는다.

## API 사용

`/healthz`는 프로세스 응답, `/readyz`는 현재 쓰기 인스턴스와 DB 연결 및 기능별 저장 권한, `/openapi.json`은 요청 규격을 제공한다. 사용자용 `/v1` 경로에는 `Authorization: Bearer <토큰>`이 필요하다. 토큰을 명령 인수나 로그에 넣지 않는다. `actors.json`은 사용자 이름별로 `role`과 서로 다른 64자리 16진수 `token`을 저장한다. 기본 예제는 사용자 역할별 한 계정과 전용 중계 계정 gateway를 생성하며 운영자를 구분하려면 개인별 항목을 사용한다. 변경한 설정은 API 재생성 시 반영된다.

`/readyz`의 `features`에는 기본 운영(`operations`), 권한 이력(`decisions`), 모의 명령 이력(`history`), 중계 계정을 포함한 인증 모의 조작(`authenticatedSimulation`) 준비 여부가 표시된다. DB가 읽기 전용이거나 운영 테이블·필수 권한이 없으면 503을 반환한다. 중계 계정이 있으면 명령 이력도 필수다. 시작 전에는 인스턴스 인계를 차단하고 기동 중에는 새 작업 등록·할당·실행 시작·인증 모의 명령 허용을 차단한다. 기존 영수증 대조와 중단·복구는 해당 기록을 쓸 수 있는 범위에서 유지한다. 준비 검사는 열 형식·제약 조건 전체나 백업 복원 성공을 보장하지 않는다.

| 역할 | 범위 |
|---|---|
| viewer | 본인 역할, 장치, 작업·시도, 이벤트와 장애 조회 |
| operator | 조회, 작업 등록, 단계·근거 기록과 일반 상태 변경 |
| admin | 운영자 권한, 장치 등록과 미결 건 수동 종결 |

다음 예제는 모의 장치와 대기 작업을 한 번 등록한다. 같은 장치 ID를 다시 등록하면 충돌 응답이 온다.

```sh
python3.12 -m venv .local/ops-venv
source .local/ops-venv/bin/activate
python -m pip install -r services/ops/requirements-test.txt
python - <<'PY'
import json, os, uuid
from pathlib import Path
import httpx

users = json.loads((Path(os.environ['OPS_SECRETS']) / 'actors.json').read_text())
with httpx.Client(base_url='http://127.0.0.1:' + os.environ['OPS_PORT'], trust_env=False,
                  headers={'Authorization': 'Bearer ' + users['admin']['token']}) as client:
    def post(path, data):
        return client.post('/v1/' + path, headers={'Idempotency-Key': str(uuid.uuid4())},
                           json=data).raise_for_status().json()
    post('devices', dict(id='sim-arm', label='모의 팔', source='simulation'))
    job = post('jobs', dict(device_id='sim-arm', title='기둥 집기'))
    print(job['job_id'], job['state'], job['version'])
PY
```

- 사용자 계정의 POST는 UUID 형식의 `Idempotency-Key`와 최대 16 KiB의 JSON 본문을 요구한다.
- 장치·작업 API에서는 키를 요청과 함께 보관한다. 응답 유실 후 동일한 사용자·경로·본문·키를 보내면 최초 영수증을 반환한다. 현재 상태는 작업 상세에서 다시 읽는다. 같은 키를 다른 요청에 쓰거나 오래된 버전으로 갱신하면 409다.
- `GET /v1/me`, `/v1/devices`, `/v1/jobs?device_id=sim-arm`, `/v1/jobs/{job_id}`에서 역할·점유·작업·시도별 결과를 조회한다.
- `POST /v1/jobs/{job_id}/events`는 작업의 현재 `version`과 `kind`를 받는다. 일반 상태 변경에는 `reason`도 필요하다. 상태별 허용 동작은 아래 표와 같다.
- `GET /v1/events?after=0&limit=100`은 ID 오름차순의 감사 이력이다. 마지막 ID를 다음 `after`에 사용한다. `job_id`로 작업을 지정할 수 있다. 트랜잭션 취소로 ID 간격이 생길 수 있다. `GET /v1/incidents`는 열린 장애, `?open_only=false`는 종결 기록도 반환한다. 장애의 `opened`와 `closed`는 근거 이벤트 ID다.

| 현재 상태 | 허용 동작과 결과 |
|---|---|
| queued | assign → assigned, 장치 독점과 새 시도 생성 |
| assigned | check → checking, hold → held, skip → not_started |
| checking | start → running, hold → held, skip → not_started |
| held | check → checking, skip → not_started |
| running | succeed → succeeded, fail → failed, abort → aborted, interrupt → unresolved |
| unresolved | 관리자가 recover로 사유를 기록해 aborted로 종결 |
| failed, aborted, not_started | retry → queued, 직전 시도 보존 |
| succeeded | 종결 |

검사·실행 중 `stage`의 `name`과 `decision`을 기록하고 반환된 이벤트 ID를 `stage_id`로 사용한다. 보류 후 재검사할 때는 새 단계를 생성한다. 해당 단계의 근거에는 시간대가 있는 원본 시각 `observed_at`을 넣는다. 서버 기록 시각은 `recorded_at`이다. 새 원시각은 `2026-12-29T10:00:00.123456+09:00`처럼 날짜와 시·분·초를 T로 연결하고 Z 또는 ±HH:MM을 붙인다. 소수 초는 최대 6자리다. 숫자·숫자 문자열·과도한 정밀도는 422로 거부한다. 기존에 변환된 값의 원래 정밀도는 복원하지 않는다.

- `observation`은 `side` 또는 `near` 카메라, 프레임 ID와 이미지 SHA-256을 기록한다. 외부 카메라 추론은 [추론 API](../vision/README.md)의 응답에서 `sourceFrameId`, `detectionSourceFrameId`, `imageSha256`, `modelSha256`, `pillarSource`, `controlEligible`만 골라 `detection`에 넣는다. 두 ID나 이미지 해시가 다르면 거부한다.
- `command`는 기존 명령 ID와 원장 단계만 기록한다. `output`은 같은 시도·단계·명령에 귀속시킨다. 응답 수신, 5축 출력 OFF, 기계 정지와 장면 안정은 독립 항목이다. 미측정 상태는 null로 남긴다. 기록은 운영자가 제출한 근거이며 실물 안전 판정에 사용할 수 없다.
- 실행 중 미결 명령이나 출력 OFF 미확인 건은 일반 종료할 수 없다. `interrupt` 후 관리자가 이력을 확인하고 종결한다. `recover`는 실물 결과를 확정하지 않으며 원본 이벤트를 변경하지 않는다.

## 일관성과 복구

한 인스턴스와 워커 하나로 실행한다. 작업 버전·시도·장애·감사 이벤트를 한 트랜잭션에서 변경한다. 작은 단일 장치 환경에 맞춰 DB의 한 행으로 쓰기 순서를 직렬화한다. 새 인스턴스가 시작하면 이전 인스턴스의 조회와 쓰기를 차단하고 검사 중인 작업은 보류, 실행 중인 작업은 미결로 전환한다. DB 오류 시 새 기록을 거부한다. 타임아웃 뒤에는 영수증과 최신 상태를 대조한다.

`python -m unittest -v services.ops.test_stack`은 별도 임의 이름·포트·일회용 볼륨으로 Compose를 실행한다. 실제 PostgreSQL에서 권한, 동시 중복 요청, 장치 점유, 시도 보존, 단계 간 증거 연결, DB 중단과 API 재시작을 확인한 뒤 해당 테스트 자원만 정리한다.

## 기존 명령 원장 대조

저장소 루트에서 위 Python 환경과 `OPS_SECRETS`, `OPS_PORT`를 사용한다. `JOB_ID`는 장치 출처가 `recording`인 작업의 UUID, `JOURNAL`은 기존 제어기 명령 원장의 절대 경로다. 기본 조회 계정을 바꿨다면 `--actor`로 viewer 역할의 계정 이름을 지정한다.

```sh
python -m services.ops.reconcile "$JOB_ID" "$JOURNAL"
python -m unittest services.ops.test_reconcile
```

대조 도구는 호스트에서 실행한다. 처음 읽은 작업 버전까지의 이벤트를 조회한 뒤 기존 `journal_snapshot`의 공유 잠금과 읽기 전용 SQLite 트랜잭션을 사용한다. 원장을 컨테이너에 연결하거나 서버로 전송하지 않는다. 원장이 점유 중이거나 원본이 없으면 대조를 중단한다. 원장을 생성·복구하거나 명령을 전송하지 않는다.

비교 대상은 해당 작업에 등록된 명령 ID와 원장 단계다. 원장 요청의 지문과 알려진 종료 기록을 검사한다. 출력에는 명령 ID 대신 감사 이벤트 번호를 사용한다. `outcome_unknown`의 사후 확인 근거가 유효하면 `resolutionVerified`만 참으로 표시한다. 원래 결과는 유지한다.

종료 코드 0은 모든 대상의 ID·단계가 일치했다는 뜻이다. 1은 누락 또는 불일치, 2는 대조 불가다. 명령이 한 건도 없는 작업은 대조 불가로 처리한다. 이 결과는 전체 원장의 완전성, 5축 출력 OFF, 기계 정지나 집기 성공을 보증하지 않는다.

## 실시간 관제용 조회

인증된 `GET /v1/monitor`는 장치·작업·대기·실행·열린 장애의 전체 건수, 최대 30개 작업과 작업별 최근 이벤트 12개를 같은 DB 시점에서 읽는다. 열린 장애를 먼저, 그다음 실행·검사·할당을 우선하며 같은 순위에서는 마지막 이벤트가 최신인 작업부터 정렬한다. 목록 밖의 작업도 전체 건수에 포함된다. 전체 이력은 기존 `/v1/events`에서 조회한다.

`totals.warnings`는 현재 실행 중·미결 시도에서 일반 종료를 막는 명령 수다. `warnings`는 그중 결과 불명을 우선해 등록순 30건까지 제공한다. 장애 전환과 별개로 명령 근거를 확인하는 목록이다. 모니터 응답과 중계 서버는 함께 갱신한다.

반환된 `cursor`를 다음 요청의 `since`로 전달하면 서버 인스턴스와 마지막 이벤트가 같을 때만 204를 반환한다. 인스턴스 교체 시 같은 이벤트 번호여도 새 응답을 받는다. 성공한 200 응답은 전체 화면을 대체한다. 이 경로의 이벤트·장애·단계 번호는 JavaScript 정밀도 손실을 막기 위해 문자열로 전달한다. 연결이 끊기면 이전 화면은 과거 시점으로만 취급한다.

## 모의 조작 권한 감사

`POST /v1/simulation/decisions`는 인증된 사용자의 모의 조작 요청에 대한 역할 판정을 PostgreSQL에 추가한다. 요청 본문에는 `console_id`(연결별 UUID)와 `action`만 넣는다. `action.kind`는 `claim`(mode 필요), `jog`(axis와 direction 필요), `arm`, `cycle`, `release`, `stop`, `disarm`, `intervene` 중 하나다. 사용자의 이름과 역할은 서버가 인증 정보로 확인한다.

- operator와 admin은 권한 허용(200), viewer는 거부(403)로 저장한다. 인증 실패(401)와 잘못된 본문(422)은 판정 전에 거부한다. 요청마다 새 UUID를 `Idempotency-Key`로 보낸다. 감사 API는 장치·작업 API와 독립적으로 키를 관리한다. 감사 API에 같은 키를 다시 보내면 409이며 허용을 재발급하지 않는다.
- `GET /v1/simulation/decisions?limit=20`으로 최신순 조회한다. 다음 페이지는 마지막 항목의 id를 `before`로 전달한다. 모든 인증 계정이 조회할 수 있다. API DB 계정은 행을 변경하거나 삭제할 수 없다.
- 이 기록은 역할에 따른 허용·거부만 증명한다. API에 직접 보낸 요청도 포함되며 콘솔 ID는 요청자가 제공한다. 조작권 획득, 모의 출력 시작과 종료, 실제 장치 동작의 근거로 사용하지 않는다. 작업 이력과 모니터 집계에는 포함하지 않는다.

일반 기동 시 자동 설치된다. 감사 테이블과 권한만 다시 적용하려면 기존 볼륨을 백업한 뒤 동일한 Compose 환경에서 아래 명령을 사용한다. 기존 작업 테이블과 볼륨은 유지한다.

```sh
docker compose -f services/ops/compose.yaml run --rm migrate
docker compose -f services/ops/compose.yaml up --build -d --wait
```

## 모의 명령 실행 이력과 장애 처리

새 환경에서는 위의 초기화를 사용한다. 기존 환경은 백업 후 전체 Compose를 다시 기동해 이력 테이블을 추가한다. 기존 `actors.json`에는 보안 난수로 생성한 별도 64자리 소문자 16진수 토큰과 `role` 값이 `gateway`인 `gateway` 항목 하나를 추가하고 API를 다시 생성한다. 기존 사용자 토큰을 재사용하지 않는다. 이 계정은 Node 모의 중계 전용이다. 사용자 로그인이나 브라우저 입력에 사용하지 않는다. 중계 계정이 없는 경우 기존 조회·작업 API는 계속 동작한다.

- 중계 서버가 사용자 인증과 `X-Simulation-Gateway` 헤더를 함께 제출한 권한 판정만 명령 이력에 등록한다. 별도 API 호출이나 과거 권한 이력에 실행을 추정해 붙이지 않는다.
- 중계 전용 `POST /v1/simulation/commands/{request_key}/events`는 같은 헤더로 증거를 추가한다. 명령 키와 1부터 증가하는 position을 조합해 순서를 검사한다. 중복·누락·시간 역행·종료 후 변경을 거부한다. 사용자 토큰만으로는 기록할 수 없다.
- 사용자 `GET /v1/simulation/commands`는 최신 20건을 반환한다. `limit`은 최대 200이며 `before`에 마지막 id를 넣어 이전 페이지를 읽는다. `target`에는 명령 키를 지정한다. 요청 권한 거부, 모의 서버 거부, 설정 적용, 출력 대기·시작·단계 사이 OFF·완료와 중단을 구분한다. 경과 시간은 중계가 요청을 받은 시점 기준이다. DB 기록 시각과 다르며 중단이 먼저 적용되면 권한 기록 순서와도 다를 수 있다.
- 마지막 기록 이후 10초 동안 종료 근거가 없으면 조회 시 결과 미확인으로 분류한다. 실행을 재개하거나 실패로 단정하지 않는다. 원인 요청의 적용 기록이 없거나 거부된 경우 중단 요청자도 미확인으로 남는다.
- 운영자와 관리자는 거부·중단·결과 미확인 건에 `POST /v1/simulation/commands/{request_key}/reviews`로 `stage`와 `note`(1~320자)를 보낸다. 확인(`acknowledged`), 조치(`action`), 해결(`resolved`) 순으로 한 번씩만 기록한다. 새로고침 후 기록을 확인하고 개인 정보·비밀은 입력하지 않는다. 확인이 시작되면 실행 근거를 고정한다. 해결은 장애 처리 상태만 바꾸며 원래 모의 결과와 별개다.

## 관측·명령 시간축과 운영 통계

인증된 `GET /v1/analysis`는 동일한 DB 스냅샷에서 운영 작업의 명령과 통계를 읽는다. 별도 조작 콘솔의 `simulation_commands`에는 카메라·작업 연결 근거가 없으므로 합산하지 않는다. 실물이나 저장 영상 원본에 접근하지 않는다.

- 최신 등록 명령 20건을 조회한다. `job_id`로 특정 작업을 지정하고, `before`에 마지막 명령의 `event_id`를 넣어 이전 기록을 읽는다. 통계는 화면의 30개 작업과 명령 페이지 범위에 관계없이 전체 작업 기준이다.
- 작업을 지정하면 `stops`에 최초·최근 보류, 미결, 미시작, 중단 또는 실패 전환을 최대 두 건 반환한다. 명령 페이지와 독립적이며 동일 시도에서 직전 검사·시작 이후 마지막 단계와 카메라별 마지막 등록 관측을 제공한다. 직접적인 원인 또는 입력으로 확정하지 않는다.
- 명령 등록 시 `frames`에 외부 관측과 집게 위 관측의 이벤트 번호를 넣을 수 있다. 예를 들어 `"frames": {"side": 41, "near": 42}`는 각 번호가 같은 작업·시도·단계의 해당 카메라이며 원시각이 명령보다 늦지 않을 때만 허용된다. 직접 연결한 관측도 실제 모델 입력이었다는 증거는 아니다. 명령이 등록된 뒤 추가한 관측은 소급 연결하지 않는다.
- `frames`가 없는 기록은 동일 조건을 충족하는 선행 관측이 카메라별로 한 건일 때만 문맥으로 표시한다. 후보가 여러 건이면 선택하지 않는다. 출력은 명령 ID에 대응하는 기록만 사용한다. `offset_ms`와 `output_ms`는 시간대가 있는 각 `observed_at`에서 명령 원시각을 뺀 값이다. 시간대 오프셋의 절댓값은 16시간 미만이어야 한다. DB가 시각을 변환할 수 없는 기존 관측은 비교에서 제외한다. 시계 동기화를 검증하지 않으며 DB 수신 지연이나 기계 반응 시간으로 해석할 수 없다.
- 장치와 검출 모델 통계는 모의 작업과 과거 기록을 분리한다. 할당 한 번이 한 시도다. 재시도는 새 할당부터 별도 시도로 세고 대기 작업 수는 따로 표시한다. 성공·실패·중단·미시작·보류·미결·진행 중의 합이 전체 시도 수다. 보류·미결 이력과 상태 전환에 `intervention: true`가 명시된 시도는 중복 가능한 보조 집계다. 재할당 요청(`retry`)의 개입 값은 요청 이력에만 남긴다. 그 외 전환 중 한 번이라도 참이면 해당 시도의 `manual`은 참이고, 거짓만 명시하면 거짓, 모두 생략하면 null이다. `intervention_unreported`는 모두 생략된 시도 수다. 미기재와 개별 전환의 거짓은 시도 전체의 무개입을 입증하지 않는다.
- `success_without_output`은 성공으로 등록됐지만 출력 기록이 없는 시도 수다. `has_output`은 출력 기록 존재 여부만 나타낸다. 운영자가 기록한 성공이나 출력 기록만으로 실물 동작·파지 성공을 확정할 수 없다.
- 같은 시도에서 외부 관측의 검출 모델 SHA-256이 한 종류면 해당 모델에, 여러 종류면 `multiple`, 없으면 `none`에 한 번만 집계한다. 모델별 수치는 검출 기록이 포함된 시도의 운영 결과이며 제어 모델 정확도나 고정 정책 평가 점수가 아니다.

## Office 모의 배차 원장

[별도 Compose 설정](fleet-compose.yaml)은 기존 DB 초기화 뒤 [임무 원장](fleet.sql)을 설치한다. 실행마다 새 프로젝트와 PostgreSQL 볼륨을 사용한다. 전용 앱은 운영 DB 주소를 받지 않으며 로컬 임시 포트로 해당 DB에만 접속한다. 실행 디렉터리가 이미 있다면 기존 원장의 실행 번호를 대조한다. 운영 API와 장치 작업은 이 프로젝트에서 시작하지 않는다.

[등록과 상태 전이](dispatch.py)는 한 실행에서 배송 또는 순찰 한 건을 허용한다. 등록은 허용된 시나리오와 실행 번호, 요청 키를 받는다. 동일한 사용자가 같은 키·본문을 다시 보내면 처음 저장한 영수증을 돌려준다. 별도 키로 같은 실행에 등록하거나 다른 사용자가 키를 재사용하면 거절한다. 상세 감사 기록을 포함하는 `GET /v1/fleet/missions`는 인증된 계정에만 열고 등록과 취소는 operator와 admin, 미결 중단 종결은 admin에게만 허용한다.

준비 확인 후 브리지에서 발행권 소진과 외부 요청 ID를 먼저 커밋한다. 송신 직전의 중단도 가능하므로 소진은 발행 성공을 의미하지 않는다. API 재시작 시 대기 중이던 건은 보류, 소진 뒤의 진행 건은 미결로 남긴다. 미결을 자동 재개하거나 같은 임무에 새 발행권을 주지 않는다. 취소는 버전을 대조하며 소진 전만 즉시 확정한다.

앞의 가상환경에서 `python -m unittest services.ops.test_dispatch`를 실행하면 Docker에서 일회성 테스트 DB를 만들고 권한·중복·경합·취소·DB 중단과 복구를 확인한 뒤 테스트 볼륨을 정리한다.

[전용 앱](office_api.py)은 [웹 중계](../../web/ops/README.md#office-모의-배차)가 소유한 비공개 유닉스 소켓에만 바인딩한다. 로컬 화면의 읽기 전용 구독은 `/v1/fleet/snapshot`의 임무·전이 요약과 지도만 보여준다. 제어 채널은 계정 확인 후 등록·취소·중단 종결만 전달한다. [실행기](office_worker.py)는 격리한 Office의 표준 입출력으로만 명령과 사건을 주고받는다. 지도 검증 실패 시 원장은 계속 조회할 수 있다.

가상환경과 Docker가 준비된 상태에서 아래 명령으로 발행 확인 유실·응답 유실·발행 직후 DB 중단·실행 중 취소를 재현한다. 각 시험은 별도 DB와 시뮬레이터를 사용한다. CI에서는 이미지 실행을 제외한 기록·원장·사건 검사를 수행한다.

```sh
docker build --iidfile .local/office-test.id tools/fleet_sim
FLEET_TEST_IMAGE="$(cat .local/office-test.id)" python -m unittest -v services.ops.test_office_worker
```

## 고정 팔 생산 원장

[생산 작업 API](production.py)는 작업장마다 [새 PostgreSQL 볼륨](production-compose.yaml)과 별도 계정을 만든다. 기존 `ops.devices`, `jobs`, `attempts`, `events`를 재사용하고 [주문·공정·점유·요청 영수증](production.sql)을 연결한다. Office와 운영 DB 양쪽에서 독립된 모의 작업장이다.

- 한 작업장은 이력까지 주문 50건을 보관한다. 표준 검사는 누적 배정 수가 적은 팔을 선택하고 동률이면 A가 먼저다. 연속 검사는 A 복귀가 확인된 뒤 B 공정을 대기열에 넣는다. 긴급 주문, 최초 등록 순으로 다음 공정을 추천한다.
- 인증한 `GET /v1/production`은 작업장·API 세대·마지막 순번과 주문, 공정, 전이 이력, 다음 배정 후보를 돌려준다. `POST /v1/production`은 동일 주체·요청 키·본문에 처음 영수증을 돌려준다. 주문 번호는 작업장 안에서 재사용할 수 없다.
- `operator`와 `admin`이 등록·다음 공정 시작·취소를 요청한다. 시작은 화면에서 확인한 순번과 추천 주문을 대조하고 취소는 주문 버전을 대조한다. 거래 하나에서 팔과 공용 검사 설비를 함께 확보한다. 발행권을 소진한 뒤의 취소와 실행 결과 유실은 미결로 남긴다. 관리자 중단 종결은 실행 종료를 확인할 수 있는 경우에만 허용한다. 미결을 완료로 바꾸거나 자동 재시도하지 않는다.

[생산 원장 복원](../../docs/fleet-simulation.md#생산-원장-복원)은 저장소 루트에서 `python -m unittest -v services.ops.test_production_restore`로 검사한다. 첫 공정만 실제 Gazebo로 수행하려면 기존 모의 이미지가 있는 환경에서 `CELL_GAZEBO_TEST=1`을 지정한다. 시험에서 새로 만든 원본과 복원 볼륨만 정리한다.

앞의 Office 기록 조회 가상환경에서 `python -m unittest -v services.ops.test_production services.ops.test_dispatch`로 두 원장을 검증한다. 시험 전용 DB에서 요청 경합, 중복, 취소, 세대 교체와 DB 중단·복구를 재현한다.

[실행 감독기](production_worker.py)는 공정 하나마다 별도의 Gazebo 월드를 시작한다. 두 팔의 초기 자세를 관측한 뒤 배정한 팔에만 준비·검사·복귀 목표를 보낸다. 각 단계의 허가 기록을 먼저 커밋하고 작업 ID·점유 세대·취소 여부를 다시 대조한다. 허가 기록만으로 ROS 발행이나 기계적 정지를 확정하지 않는다. 프로세스가 정상 종료된 뒤 관절 기록과 결과 파일을 대조해 공정 전이를 다시 계산한다. 각 공정의 모의 시계는 독립적이다.

[기존 Gazebo 이미지](../../docs/fleet-simulation.md#8d-고정-팔-작업장-실행)가 있으면 저장소 루트에서 `CELL_GAZEBO_TEST=1 python -m unittest -v services.ops.test_production_worker`로 가상 팔 연속 검사와 취소 경합을 시험할 수 있다. 원본은 시험별 비공개 디렉터리에 남으며 시험 DB 볼륨만 정리한다.

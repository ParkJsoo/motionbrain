# 관제 플랫폼 배포와 복구

## 단일 호스트 설치

Ubuntu 24.04, Docker Engine 28 이상과 Compose v2.30 이상, Python 3.12를 기준으로 한다. 저장소 루트에서 실행한다. Docker 접근 권한이 있는 신뢰된 전용 사용자와 로컬 파일 시스템을 사용한다. 포트와 프로젝트 이름은 다른 설치와 겹치지 않게 정한다. 운영 DB와 모의 조작은 한 설치에 API 한 개, 중계 서버 한 개를 사용한다. 카메라와 하드웨어 장치를 연결하지 않는다.

```sh
export COMPOSE_PROJECT_NAME=mbops-site
export OPS_PORT=18475 CONSOLE_PORT=18479 PROMETHEUS_PORT=18480 GRAFANA_PORT=18481
export OPS_SECRETS="$HOME/.config/motionbrain/$COMPOSE_PROJECT_NAME"
# 최초 설치에서만 실행한다. 이미 존재하는 경로는 거부한다.
python3.12 -m services.ops.bootstrap "$OPS_SECRETS"
ops() { docker compose -p "$COMPOSE_PROJECT_NAME" -f services/ops/compose.yaml -f services/ops/deploy.yaml "$@"; }
ops config --quiet
ops up --build -d --wait --wait-timeout 120
ops ps -a
curl -fsS "http://127.0.0.1:$OPS_PORT/readyz"
curl -fsS "http://127.0.0.1:$CONSOLE_PORT/readyz"
```

설치 설정은 환경 변수로 지정한다. 비밀 파일은 저장소 밖의 전용 디렉터리(0700)에 보관한다. 파일은 컨테이너의 서로 다른 UID가 읽을 수 있어야 하므로 상위 경로의 접근 제한을 유지한다. DB·API 계정과 관리자·운영자 토큰은 중계 서버에 전달하지 않는다. `actors.json`의 viewer와 gateway 항목만 `relay.json`에 복제한다. 기존 구성에서 이 파일이 없으면 같은 두 항목을 비공개로 준비한다. 두 파일은 함께 교체하고 해당 컨테이너를 재생성한다. 비밀을 명령 인수나 로그에 넣지 않는다.

로컬 브라우저에서 [실시간 관제](http://127.0.0.1:18479/#live)와 [인증 모의 조작](http://127.0.0.1:18479/#authorized)을 연다. 원격 Ubuntu는 SSH 로컬 포워딩으로 같은 포트를 연결한다. 조회 화면은 로컬에서 로그인 없이 보이므로 공용 호스트나 외부 네트워크에 공개하지 않는다. 콘솔 포트는 1024 이상으로 지정하고 호스트와 컨테이너에서 동일하게 유지한다.

## 재시작과 장애 대응

- DB가 준비되면 일회성 마이그레이션이 끝난 뒤 API와 콘솔이 기동한다. `migrate`의 종료 코드 0은 정상이다. API의 `/healthz`는 프로세스 응답, `/readyz`는 DB와 필수 기록 권한, 콘솔의 `/readyz`는 조회·기록 계정까지 포함한 준비 상태를 나타낸다.
- 준비 검사 실패 시 새 작업을 중단하고 `ops ps -a`와 해당 서비스의 제한된 로그에서 DB, 마이그레이션, 계정 일치를 확인한다. 상태 검사 실패만으로 컨테이너가 자동 재시작되지는 않는다. 원인 해소 후 `ops up -d --wait`로 확인한다. 단순 재시작은 `ops restart api console` 후 두 준비 검사를 반복한다.
- API 재기동 시 검사 중인 작업은 보류되고 실행 중인 작업은 미해결로 바뀐다. 출력 확인과 종료 근거가 없는 명령을 재전송하지 않는다. 장애 이력을 검토하고 기존 복구 절차를 따른다. 종료는 `ops down`으로 한다. 볼륨은 보존한다.

## 운영 DB 백업과 복원 훈련

업데이트 전과 정기 백업 시 전용 디렉터리에서 실행한다. 아래 백업은 PostgreSQL 16의 `ops` 스키마, 데이터와 권한을 하나의 스냅샷으로 저장한다. 사용자 비밀 파일, PostgreSQL 서버 설정, 모니터링 시계열은 별도 관리한다. 새 파일만 생성하며 아카이브를 끝까지 읽어 확인한 뒤 SHA-256을 출력한다.

```sh
install -d -m 700 "$HOME/.local/share/mbops-backups"
archive="$HOME/.local/share/mbops-backups/$(date -u +%Y%m%dT%H%M%SZ).dump"
python3.12 -m services.ops.recovery backup "$archive"
```

파일과 해당 소스 커밋을 암호화한 별도 저장소에 보관하고 검증값도 신뢰할 수 있는 경로에 따로 보관한다. 백업 이후 변경은 포함되지 않는다. 체크섬으로 출처를 인증할 수 없으며 복원 과정에서 SQL이 실행된다. 신뢰한 자체 백업만 사용한다.

다른 셸에서 동일한 소스 버전과 `ops` 함수를 준비한다. `archive`는 복사한 백업의 경로, `digest`는 따로 보관한 검증값으로 지정한다. 아직 존재하지 않는 비밀 경로와 미사용 포트를 선택한다. 복원 도구가 자격 증명을 새로 생성하며 기존 경로는 거부한다.

```sh
export OPS_SECRETS="$HOME/.config/motionbrain/drill-$(date -u +%Y%m%dT%H%M%SZ)"
export OPS_PORT=18575 CONSOLE_PORT=18579 PROMETHEUS_PORT=18580 GRAFANA_PORT=18581
python3.12 -m services.ops.recovery restore "$archive" "$digest"
```

성공한 경우에만 출력된 `COMPOSE_PROJECT_NAME=mbops-recovery-…`을 복사해 `export`로 설정한다. 도구는 대상 이름을 새로 발급하며 기존 DB를 지우지 않는다. 실패한 대상은 사용하지 않는다. 복원은 새 DB 계정으로 진행하며 원본 인증 토큰을 재사용하지 않는다.

```sh
ops up -d --build --wait --wait-timeout 120
curl -fsS "http://127.0.0.1:$CONSOLE_PORT/readyz"
```

콘솔에서 마지막 작업과 감사 이력, 미해결 명령을 백업 시점과 대조한다. 실제 전환 전에는 원본에 대한 신규 입력을 동결하고 최종 백업 시점부터 누락된 기록을 확인한다. 복원 소요 시간과 누락 구간을 기록하고 단일 설치에만 입력을 허용한다. 문제가 있으면 새 설치를 종료하고 기존 볼륨과 기존 소스 버전으로 돌아간다. 두 DB의 변경을 자동 병합하지 않는다.

## 운영 모니터링

`deploy.yaml`은 [Prometheus](http://127.0.0.1:18480)와 [Grafana 운영 상태](http://127.0.0.1:18481/d/mb-ops)를 함께 기동한다. 기본 루프백 포트는 각각 `PROMETHEUS_PORT`, `GRAFANA_PORT`로 조정한다. 콘솔 내부 수집 포트 9091은 콘솔 화면 포트로 사용할 수 없다. 기존 설치는 시작 전에 `python3.12 -m services.ops.bootstrap --monitor "$OPS_SECRETS"`로 누락된 수집 키와 Grafana 초기 관리자 비밀번호만 생성한다.

- Grafana는 최초 기동 시 `admin`과 비밀 파일 `grafana_password`를 사용한다. 익명 조회는 꺼져 있다. 비밀번호 변경은 Grafana에서 수행한다. 파일을 바꿔도 기존 볼륨의 암호는 바뀌지 않는다.
- Prometheus는 10초마다 API와 콘솔을 수집하고 5초마다 경보 규칙을 평가한다. API 수집에는 별도 인증 키가 필요하다. 시계열에는 작업·장치 ID, 사용자, 명령 본문을 넣지 않는다. 보관 설정은 15일과 1GB 중 먼저 도달하는 기준을 적용한다. WAL과 임시 작업 공간은 추가로 필요하다. Prometheus 자체 UI에는 인증이 없으므로 신뢰된 호스트에서만 사용한다.
- 수집 실패가 30초 지속되면 컨테이너와 키를, 준비 실패가 15초 지속되면 DB·권한과 중계 계정을 확인한다. 열린 장애·미확인 명령이 1분 지속되면 콘솔에서 해당 시도의 기록을 대조한다. 패널의 데이터 부재를 정상이나 0건으로 해석하지 않는다.
- 경보는 Prometheus의 Alerts와 Grafana 패널에 표시한다. 외부 알림 발송과 모니터링 호스트 자체의 장애 감지는 별도 구성이 필요하다. 설정 변경 시 `ops up -d --force-recreate --no-deps --wait prometheus grafana`로 두 서비스만 재생성하고 경보와 대시보드를 확인한다.

## 8시간 모의 운전

**2026년 12월 29일 측정 결과** · 가상 장치 1대와 WebSocket 조회 연결 1개로 약 3시간 55분간 운전한 뒤 요청에 따라 시험을 중단했다. 중단 시점에 작업 472건이 모두 종료됐고 작업 이벤트 3,776건과 명령 472건이 남았다. 명령 472건 모두 모의 출력 기록과 연결됐고 등록된 장애는 0건이었다. 계획한 960주기 중 472주기까지의 기록이며 8시간 연속 운전은 미완료다. 정상 종료 때 산출하는 전체 구간 지연 통계는 보고하지 않는다.

장치와 운영 DB를 사용하지 않는다. 위의 운영 배포를 켜지 않아도 된다. 의존성을 설치한 뒤 저장소 루트에서 실행한다. 호스트 절전과 Docker 재시작이 없는 시간대를 선택한다.

```sh
python3.12 -m venv .local/ops-test
.local/ops-test/bin/python -m pip install -r services/ops/requirements-test.txt
.local/ops-test/bin/python -m services.ops.soak
```

별도 프로젝트에서 가상 장치 한 개와 WebSocket 조회 연결 한 개를 유지한다. 30초마다 작업 등록부터 할당·검사·시작·단계·가상 명령과 출력 기록·종료까지 8개 이벤트를 저장하고 실시간 화면에 공급되는 스냅샷과 대조한다. 모의 출력 OFF는 합성 데이터다. 기계 정지와 장면 안정은 미측정으로 둔다. 브라우저 렌더링이나 실제 장비의 조작 성능은 측정하지 않는다.

기본 28,800초 동안 960주기를 확인해야 한다. 수신 공백 또는 주기 확인이 5초를 넘거나, 서버 교체·연결 단절·기록 불일치·상태 점검 실패가 있으면 중단한다. 실패한 쓰기를 재전송하지 않는다. 처음과 매 120주기에 진행 상황을 출력한다. 정상 종료 시 해당 임시 프로젝트와 볼륨을 정리한 뒤 경과 시간, 확인 주기 수, 수신 메시지 수, 최대 공백과 작업 등록 요청부터 종료 스냅샷 수신까지 걸린 시간의 p95를 출력한다. CI의 `--seconds 60`은 두 주기의 경로 검사로만 사용한다. 강제 종료 등으로 정리가 중단되면 시작 시 출력된 프로젝트 이름과 소유 범위를 확인하고 해당 임시 자원만 정리한다.

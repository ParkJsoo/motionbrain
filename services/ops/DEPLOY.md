# 관제 플랫폼 배포와 복구

## 단일 호스트 설치

Ubuntu 24.04, Docker Engine 28 이상과 Compose v2.30 이상, Python 3.12를 기준으로 한다. 저장소 루트에서 실행한다. Docker 접근 권한이 있는 신뢰된 전용 사용자와 로컬 파일 시스템을 사용한다. 포트와 프로젝트 이름은 다른 설치와 겹치지 않게 정한다. 운영 DB와 모의 조작은 한 설치에 API 한 개, 중계 서버 한 개를 사용한다. 카메라와 하드웨어 장치를 연결하지 않는다.

```sh
export COMPOSE_PROJECT_NAME=mbops-site
export OPS_PORT=18475 CONSOLE_PORT=18479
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

# 로봇팔 관제

외부 카메라와 집게 위 카메라를 보며 5축을 한 축씩 조작한다. 상단에서 제어기 상태와 출력, M4 어깨각을 확인하고 영상 아래에서 최근 장애와 명령별 응답을 확인한다.

## 현장 설정

제어기에 직접 연결되는 신뢰된 Mac에서 실행한다. Node.js 24, npm, Python 3.12, Docker Compose v2와 Xcode 명령줄 도구가 필요하다. 명령은 저장소 루트에서 실행한다.

제어기에는 V2 기반의 `esp32dev_ops_manual` 펌웨어가 필요하다. 빌드 명령은 `pio run -e esp32dev_ops_manual`이다. 설치와 부팅 확인은 [장치 운영 절차](../../OPERATIONS.md)를 따른다.

인증 서버는 운영자와 관리자의 토큰을 확인한다. 새로 설치할 때만 아래 명령으로 인증 파일을 만든다. 기존 설치에서는 해당 비공개 디렉터리를 `OPS_SECRETS`로 지정하고 기존 Compose 프로젝트와 DB 볼륨을 유지한다.

```sh
export OPS_SECRETS="$PWD/.local/ops-secrets"
python3.12 -m services.ops.bootstrap "$OPS_SECRETS"
```

해당 컴퓨터의 비공개 `OPS_SECRETS` 디렉터리에 `manual.json`을 소유자만 읽도록 저장한다. JSON 객체의 필드는 `host`(사설 IPv4 주소), `token`(제어기 명령 토큰), `bootId`(설치 후 해당 장치의 `/manual_leases`에서 확인한 32자리 소문자 16진수)다. 재부팅 시 대상과 부팅을 다시 확인하고 설정을 갱신한다.

## 카메라 설정

Python 환경에 NumPy, OpenCV, Pillow를 설치한다. USB 연결에는 pyserial도 필요하다. 아래 명령으로 영상 수신 프로그램을 빌드한다.

```sh
mkdir -p .local/bin
bash tools/macos/build_camera_probe.sh .local/bin/mac-camera-preview --preview
export OPS_PYTHON="$(command -v python3.12)"
export OPS_CAMERAS="$PWD/.local/ops-cameras.json"
```

`OPS_CAMERAS`는 로컬 전용 JSON 파일이다. `external`은 같은 구도에서 검증한 외부 프레임 메타데이터의 여섯 필드를 사용한다. 아래 해시·식별자·장면 설명과 수치는 예시이므로 현재 장치와 일치하는 값으로 채운다. 집게 USB를 쓰려면 `gripperUrl`을 지우고 `"gripperSerial": {"port": "<직렬 포트>", "hardwareMac": "<소문자 16진수 12자리>"}`를 넣는다. 두 연결 방식 모두 현재 카메라 부팅 ID가 필요하다.

```json
{
  "helper": ".local/bin/mac-camera-preview",
  "external": {
    "deviceUniqueId": "<외부 장치 식별자>",
    "configurationSha256": "<촬영 설정 해시>",
    "width": 640, "height": 480,
    "videoMirrored": false, "videoRotationAngle": 0
  },
  "gripperBootId": "<소문자 16진수 32자리>",
  "gripperUrl": "http://<집게 카메라 주소>",
  "scene": {
    "physicalView": "<촬영 구도>", "object": "<대상>",
    "poseRegime": "<시작 자세>", "landmarks": "<관측점 식별자>"
  }
}
```

## 실행과 종료

한 장치에는 중계 서버 하나만 연결한다. 인증 서버는 기본 포트 18475, 관제 화면은 18479를 사용하며 모두 로컬에서만 접근할 수 있다.

```sh
docker compose -f services/ops/compose.yaml up --build --wait -d
cd web/ops
npm ci
npm run build
npm start
```

`npm start`는 `manual.json`을 읽지 못하거나 내용이 잘못되면 시작을 거부한다. 장치 연결을 열지 않고 화면만 확인할 때는 `npm start` 대신 `node --experimental-strip-types gateway.mjs`로 실행한다. 이 경우 영상과 조작이 잠기고 운영 토큰을 받지 않는다.

1. [로봇팔 관제](http://127.0.0.1:18479/)에서 `actors.json`에 등록된 본인의 운영자 또는 관리자 토큰으로 연결한다. 제어기 토큰은 중계 서버에서만 사용한다. 로그인 전에는 장치를 조회하지 않는다.
2. 현장 감독과 촬영 허용, 두 카메라의 점유 상태를 확인한 뒤 **두 카메라 시작**을 누른다. 이때 외부 카메라와 설정한 집게 카메라에 연결한다. USB를 선택하면 해당 직렬 포트를 연다. 이전 ARM이 감지되면 먼저 STOP으로 종료를 확인한다.
3. 두 화면의 현재 구도와 이동 여유, IDLE과 5축 OFF를 확인한다. 구동 허용 범위에서 ARM을 누른 뒤 한 축의 방향 버튼을 누르거나 조이스틱을 움직인다. 버튼 출력은 1~100%로 설정하고 조이스틱은 중심에서 떨어진 거리에 따라 조절한다. 손을 떼거나 조이스틱이 중립을 지나면 해당 축을 정지한다. 반대쪽으로 움직이려면 새로 누른다.
4. 전체 정지는 STOP 또는 Esc를 사용한다. 정상 종료 시 DISARM을 누르고 IDLE과 5축 OFF를 확인한 뒤 **연결 종료**로 영상을 닫는다. 화면 이탈·포커스 상실·유지 신호 만료 시 중계 서버가 자신이 요청한 ARM의 해제를 시도한다. 상태 미확인이나 응답 유실 후 동작을 재전송하지 않는다.

## 표시 시각과 장애 확인

카메라별로 최대 초당 5장을 요청한다. 외부는 프레임 원시각, 집게는 요청 시작을 기준으로 수신까지 걸린 시간과 현재까지의 경과 시간을 표시한다. 두 카메라의 노출은 동기화되지 않는다. 브라우저는 JPEG를 해독하고 캔버스에 그린 뒤 각 프레임 키를 돌려준다. 이 확인은 실제 화면의 물리적 표시 시각이나 사람의 확인을 보증하지 않는다. 영상은 제어 WebSocket과 별도 경로로 조회한다. 집게 원본은 검증용 임시 폴더에 최대 100장 단위로 보관하고 교체·정상 종료 시 삭제한다.

두 영상 모두 690ms 미만일 때만 ARM과 구동을 허용한다. 첫 영상이 10초 안에 오지 않거나 원본 갱신이 끊기면 영상 세션을 중단한다. ARM 이후 한쪽 영상이라도 만료되거나 해독 확인이 끊기면 중계 서버가 DISARM을 요청한다. 영상이 없어도 연결 중 STOP을 요청할 수 있다. 장애 원인을 해결한 뒤 다시 연결하고 촬영을 명시적으로 시작한다. 자동 재구동은 없다.

**명령 이력**에는 중계 서버의 전송 요청, 제어기 응답 번호, 출력 확인, 장애를 각각 기록한다. 시각은 브라우저의 현지 시각으로 표시한다. 같은 서버 프로세스의 최근 이벤트 100건은 재접속해도 조회할 수 있다. 재시작하면 사라진다. **장애만 보기**로 영상 지연, 권한·응답 오류와 출력 확인 실패를 찾을 수 있다. 통신 오류나 응답 유실만으로 실제 실행 여부를 판단할 수 없다.

제어기는 자신의 시계에서 조회 후 350ms 이상 지난 수동 ARM·시작·유지를 거부한다. 수동 출력은 갱신 없이 750ms에 만료된다. 화면의 5축 OFF는 속도·활성 상태·PWM 레지스터·방향 비트를 조회한 결과다. 기계 정지와 장면 안정은 현장에서 별도로 확인한다. 자율 전환에는 [V2 수동 구간 대조](../../OPERATIONS.md)가 필요하다.

## 검증 범위

`web/ops`에서 `npm test`, `npm run build`, `npm run test:browser` 순서로 실행한다. Chrome에서 두 영상 표시, 버튼·조이스틱 입력, 영상 정체·해독 실패와 DISARM 이력을 검사한다. 인증 서버 검사는 저장소 루트에서 `python3.12 -m unittest services.ops.test_access`로 실행한다. 별도 Compose 프로젝트와 임시 DB를 사용한다. 두 실물 카메라와 제어기를 함께 연결한 구동 및 정지 시간은 미검증이다.

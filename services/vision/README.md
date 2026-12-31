# MotionBrain 단일 프레임 추론 API

외부 카메라의 저장 프레임 또는 관제가 보낸 미리보기에서 분홍 기둥과 집게를 검출한다. 기존 YOLO의 전처리·NMS와 OpenCV 색상 검사를 사용한다. 서버는 카메라, 모터, 학습기, 프레임 간 추적 상태에 접근하지 않는다. 결과는 관측 전용이며 항상 `controlEligible=false`다.

## 로컬 실행

저장소 루트에서 Python 3.12와 신뢰하는 동일 학습 실행의 `model.onnx`, `trained.json`을 준비한다. SHA-256 대조는 두 파일의 일관성만 확인한다. 이 서비스에는 인증이나 TLS가 없으므로 신뢰하는 로컬 환경에서만 사용한다.

```sh
python3.12 -m venv .local/vision-venv
source .local/vision-venv/bin/activate
python -m pip install -r services/vision/requirements-test.txt
python -m unittest services.vision.test_api
export VISION_MODEL_DIR=/absolute/path/to/fit
export VISION_ENGINE=ort-cpu
python -m uvicorn services.vision.api:app --host 127.0.0.1 --port 18473 --workers 1 --no-access-log --no-proxy-headers
```

Mac에서 Core ML을 쓰려면 시작 전에 `VISION_ENGINE=coreml`로 설정한다. 시작할 때 클래스·학습 설정·모델 해시를 대조하고 지정한 실행기로 한 번 예열한다. 모델 변경이나 추론 장애 후에는 원인을 확인한 뒤 프로세스를 다시 시작한다. 단일 요청 제한은 프로세스 단위이므로 워커는 1개만 사용한다.

## 요청과 응답

```sh
curl -fsS http://127.0.0.1:18473/healthz
curl -fsS http://127.0.0.1:18473/readyz
curl -fsS http://127.0.0.1:18473/v1/model
curl -fsS -H 'X-Frame-Id: saved-001' -H 'Content-Type: image/png' \
  --data-binary @frame.png http://127.0.0.1:18473/v1/detect
```

- `/healthz`는 프로세스 응답 여부, `/readyz`는 모델 준비와 점유 여부, `/v1/model`은 원본 및 실행 그래프 해시, 실행기, 라이브러리 버전, 좌표 기준을 제공한다. OpenAPI 명세는 `/openapi.json`에 있다.
- 본문은 RGB 단일 PNG 또는 JPEG 원문이다. 기본 요청은 회전 없는 1920×1080 원본 또는 기존 영역을 축소한 640×640 입력만 받는다. 최대 8 MiB, 본문 수신 제한 5초다. 프레임 ID는 영문자·숫자·밑줄·콜론·하이픈 1~120자로 지정한다.
- 관제용 외부 영상은 `X-Frame-Profile: external-preview-v1`을 지정하고 640×480으로 전송한다. 이 모드에서는 위아래에 각각 80픽셀을 채우고, 응답에서 여백을 제외해 원래 영상 좌표로 돌려준다. 여백에만 걸친 후보는 제외한다. 원본 상하단에 닿은 기둥은 후보로만 표시한다. `/v1/model`의 `previewSize`로 지원 여부를 확인한다. 미리보기의 구도·물체 크기·압축 조건은 아래 저장 영상 평가와 다르며 별도 정확도 검증이 필요하다.
- 원본은 좌상단 (420, 90)에서 우하단 (1380, 1050) 직전까지 잘라 640×640으로 축소한다. `boxes`는 점수 0.65 이상 후보이며 `xywh`는 **보낸 이미지**의 좌상단 기준 픽셀 좌표와 너비·높이다. `pillar`는 색상 검사 뒤 선택된 결과다. 누락·모호한 경우에는 null과 `pillarSource`를 확인한다. 집게 후보에는 시계열 검증을 적용하지 않는다.
- `sourceFrameId`, `detectionSourceFrameId`, `imageSha256`(전송 바이트), `modelSha256`을 요청 측 기록과 대조한다. `cropSha256`은 추론에 사용한 BGR 픽셀의 해시다. `timingMs`는 서버 내부 전처리·추론·후처리 시간이다. 통신 시간과 촬영 시점은 포함하지 않는다. 원본 시각과 관측 유효성은 호출 측에서 별도로 확인해야 한다.
- 여백을 제외한 검출 후보가 64개를 넘으면 그 프레임만 422(`too_many_detections`)로 거부한다. 일부 후보만 골라서 응답하지 않는다. 다음 프레임은 정상적으로 처리한다.
- 잘못된 입력은 400·408·413·415·422, 점유 중에는 429, 모델 미준비·추론 실패는 503이다. 오류·시간 초과·식별자 불일치·오래된 관측에서는 관련 판단을 보류한다. 이전 검출을 재사용하거나 같은 프레임을 자동 재전송하지 않는다.

## 코드 구조

- `api.py`는 HTTP 헤더와 본문 크기·수신 시간을 검사하고, `contracts.py`의 Pydantic 모델로 응답 형식과 좌표 범위를 검증한다.
- `runtime.py`는 한 번에 한 요청만 허용하고 점유·취소·장애를 관리한다. `engine.py`는 한 프레임의 처리 순서와 구간별 시간 측정을 담당한다.
- `model.py`는 모델 파일과 실행기를 검증하고 예열한다. `pipeline.py`는 이미지 변환과 검출 후처리를 담당한다. Core ML 비교도 같은 후처리를 쓰며, 오프라인 평가는 관제의 응답 개수 제한 없이 전체 후보를 채점한다.

## 점유와 장애 처리

본문을 받기 전부터 추론이 끝날 때까지 한 요청만 허용한다. 업로드 중 연결이 끊기면 즉시 점유를 해제한다. 이미 추론 중이면 클라이언트가 요청을 취소해도 실행이 끝날 때까지 다른 요청은 429로 거부한다.

`/readyz`가 503이면 응답의 `reason`을 확인한다. `startup_failed`는 시작 시 모델을 불러오거나 예열하지 못한 경우이고, `inference_failed`는 실행 중 엔진에 장애가 발생한 경우다. 두 경우 모두 새 요청을 차단한다. 모델 파일과 실행기, 로그를 점검한 뒤 프로세스를 다시 시작한다. 정상 준비 상태에서 `busy=true`는 처리 중이라는 뜻이다.

## 관제 연동 회귀 검사

저장소 루트에서 위 Python 환경과 Node.js 24를 사용한다. 합성 ONNX 모델과 JPEG로 임시 루프백 서버를 띄워 실제 관제 클라이언트의 원본·미리보기 요청, 후보 64개 수용과 65개 거부를 확인한다. 장비와 운영 모델은 사용하지 않는다.

```sh
python -m unittest discover -v -s services/vision
npm ci --prefix web/ops
python -m services.vision.console_contract
```

## Docker Compose로 실행

저장소 루트에서 Docker Compose v2를 사용한다. Ubuntu 24.04 이미지에는 CPU 추론에 필요한 소스와 의존성만 복사한다. 모델과 학습 설정은 실행할 때 파일 두 개만 읽기 전용으로 연결한다. 컨테이너는 일반 사용자로 실행하며 호스트의 루프백 주소에만 포트를 공개한다.

기본 프로젝트 이름은 `motionbrain-vision`이다. 여러 워크트리에서 동시에 실행한다면 시작 전에 워크트리마다 `COMPOSE_PROJECT_NAME`과 `VISION_PORT`를 모두 다르게 지정한다. 예를 들어 두 번째 작업은 `export COMPOSE_PROJECT_NAME=motionbrain-vision-b VISION_PORT=18475`를 사용하고 아래 포트 설정을 생략한다. 종료할 때도 같은 프로젝트 이름을 유지한다.

```sh
export VISION_MODEL_DIR=/absolute/path/to/fit
export VISION_PORT=18473
docker compose -f services/vision/compose.yaml up --build -d --wait
curl -fsS "http://127.0.0.1:$VISION_PORT/v1/model"
docker compose -f services/vision/compose.yaml ps
```

실행 중이던 추론 컨테이너는 Docker가 다시 시작되면 자동으로 올라온다(`restart: unless-stopped`). 직접 `stop`으로 멈추거나 `down`으로 삭제했다면 위의 `up` 명령으로 다시 시작한다. 프로세스가 살아 있는 동안에는 준비 검사에 실패해도 이 정책이 컨테이너를 재시작하지 않는다.

두 파일이 없으면 마운트가 실패하고, 해시·계약이 다르면 준비 검사에 실패한다. 실패 원인은 `docker compose -f services/vision/compose.yaml logs vision`으로 확인한다. 모델 교체 시 파일 마운트를 갱신하려면 `up -d --force-recreate --wait`를 사용한다. 종료할 때는 같은 환경 변수로 다음 명령을 실행한다.

```sh
docker compose -f services/vision/compose.yaml down
```

## 같은 프레임으로 실행기 비교

Docker를 18473에서 실행하고 위의 Python 환경을 활성화한다. Mac 터미널에서 동일한 모델 디렉터리를 지정한 뒤 아래 명령으로 서버를 하나 더 연다. 비교 후 Ctrl+C로 종료한다.

```sh
VISION_ENGINE=coreml python -m uvicorn services.vision.api:app --host 127.0.0.1 --port 18474 --workers 1 --no-access-log --no-proxy-headers
```

다른 터미널에서 같은 Python 환경으로 실행한다. 기존 YOLO 데이터셋의 `manifest.json`, `raw/`, `labels/`가 필요하다. 두 포트는 신뢰하는 로컬 서버여야 한다.

```sh
python -m unittest services.vision.test_api services.vision.test_compare
python -m services.vision.compare /absolute/path/to/dataset --cpu-port 18473 --coreml-port 18474
```

모델·파이프라인과 입력 해시를 확인하고 `test`, `wide`, `december`의 PNG만 순서대로 전송한다. 같은 클래스의 상자를 IoU 0.95 이상으로 일대일 대응시킨다. 기둥은 선택 근거가 같고 좌표가 같은 기준을 충족하거나 양쪽 모두 같은 사유로 미선택일 때 일치로 센다. `missing`은 해당 클래스의 후보가 없는 프레임 수다. HTTP 오류나 데이터 불일치가 있으면 비교를 중단한다.

### 저장 프레임 비교 결과

Apple M3 Pro에서 YOLO v4 학습 결과(모델 해시 앞 12자리 `109a6d44c4c2`)와 기존 개발 자료(목록 해시 앞 12자리 `6a7b535da675`)를 사용했다. 각 구간 16장씩 총 48장의 640×640 PNG를 예열 후 각 서버에 한 번씩 번갈아 요청하는 비교를 두 차례 진행했다. 표에는 첫 측정을 기록했다. 시간 단위는 ms이며 각 칸은 중앙값 / 95백분위다.

| 환경 | 전처리 | 추론 | 후처리 | HTTP 왕복 | 초당 요청 수 | 종료 전 RSS |
|---|---:|---:|---:|---:|---:|---:|
| Docker Desktop Ubuntu, ONNX Runtime CPU 1스레드 | 7.9 / 8.7 | 174.5 / 181.1 | 1.0 / 1.1 | 189.0 / 196.5 | 5.23 | 248 MiB |
| macOS, ONNX Runtime Core ML | 11.8 / 13.4 | 11.9 / 15.9 | 1.9 / 2.5 | 28.3 / 33.7 | 35.31 | 367 MiB |

두 환경의 후보 상자와 기둥 선택은 각각 48/48장에서 일치했다. 두 환경 모두 기둥 미검출은 0/48장, 집게 미검출은 1/48장이었다. 초당 요청 수는 각 서버의 요청 수를 해당 HTTP 왕복 시간 합으로 나눈 값이다. RSS는 비교 직후 Linux 컨테이너의 `/proc/1/status`와 Mac의 `ps`에서 읽은 서버 프로세스 상주 메모리다. 운영체제별 집계 방식이 다르며 VM 전체나 가속기 메모리는 포함하지 않았다.

두 번째 측정에서도 48/48장의 결과가 같은 기준으로 일치했고 두 환경 모두 집게 후보가 한 장에서 없었다. HTTP 왕복 중앙값과 95백분위는 Docker CPU 190.2 / 208.8 ms, Mac Core ML 28.1 / 32.5 ms였다. 별도로 첫 측정과 같은 48장에서 기존 `Detector.detect`에 동일한 점수 기준을 적용해 Docker API와 비교했을 때 후보 상자 95개가 모두 대응했다.

기존 자료에서 실행기 간 일관성을 확인했다. 독립 정확도, 카메라 입력부터 제어까지의 지연, 지속 부하 처리량은 평가하지 않았다. 모델과 원본 프레임은 저장소에 포함하지 않는다.

### GPU와 Neural Engine을 허용하면 얼마나 빨라지는가

같은 M3 Pro에서 위의 v4 모델과 48장을 사용했다. **기존 검출과 기둥 선택을 모두 유지한 조건 중 FP16·CPU+GPU가 가장 빨랐다.** 추론 중앙값은 기존 서비스의 모델 호출 5.70ms에서 4.99ms로 줄었다. FP16·CPU+Neural Engine은 2.87ms까지 줄었지만 집게를 한 장 더 놓쳤다. 이 결과로 서버 기본값이나 로봇의 판단 기준을 바꾸지 않았다.

[오프라인 비교 도구](benchmark_coreml.py)는 고정한 ONNX 모델의 연산과 가중치를 Core ML의 중간 표현(MIL)으로 옮긴다. 재학습 없이 FP32와 FP16으로 각각 변환하고 입출력은 FP32로 유지한다. [장치 허용 설정](https://onnxruntime.ai/docs/execution-providers/CoreML-ExecutionProvider.html)과 [Core ML의 연산 배치 계획](https://developer.apple.com/documentation/coreml/mlcomputeplan)을 구분했다. 아래 연산 수는 변환한 모델의 상수를 제외한 연산별 선호 장치다. 이 수치로 실제 하드웨어 점유율이나 연산별 실행 시간을 알 수는 없다. Apple Neural Engine(ANE)은 이 기기의 신경망 처리 장치(NPU)다.

| 모델과 허용 장치 | 연산 배치 계획 | 1차 중앙값 / 95백분위(ms) | 역순 중앙값 / 95백분위(ms) | 기존 상자 일치 | 기존 기둥 선택 일치 | 정답 두 개 모두 검출, 오탐 없음 |
|---|---|---:|---:|---:|---:|---:|
| 기존 ONNX Runtime Core ML, ALL | 비교 기준 | 5.70 / 5.96 | 5.52 / 5.89 | 기준 | 기준 | 44/48 |
| FP32, CPU | CPU 180 | 28.95 / 30.36 | 29.09 / 31.62 | 48/48 | 48/48 | 44/48 |
| FP32, CPU+GPU | GPU 180 | 5.57 / 5.96 | 5.54 / 6.02 | 48/48 | 48/48 | 44/48 |
| FP32, CPU+ANE | CPU 180 | 28.94 / 29.69 | 28.79 / 29.68 | 48/48 | 48/48 | 44/48 |
| FP32, ALL | GPU 180 | 5.56 / 5.91 | 5.55 / 5.92 | 48/48 | 48/48 | 44/48 |
| FP16, CPU | CPU 181 | 17.13 / 17.70 | 17.11 / 17.72 | 46/48 | 46/48 | 44/48 |
| FP16, CPU+GPU | GPU 181 | 4.99 / 5.37 | 4.97 / 5.68 | 48/48 | 48/48 | 44/48 |
| FP16, CPU+ANE | ANE 179, CPU 2 | 2.87 / 3.39 | 2.78 / 3.31 | 42/48 | 47/48 | 43/48 |
| FP16, ALL | ANE 179, CPU 2 | 2.79 / 3.19 | 2.87 / 3.48 | 42/48 | 47/48 | 43/48 |

각 조건에서 첫 장으로 한 번 예열한 뒤 동일한 순서로 48장을 한 장씩 처리했다. 두 번째에는 조건의 순서만 뒤집었다. 두 차례의 일치·검출 건수는 같았다. 입력 텐서 준비 후 동기 호출로 출력 배열을 받을 때까지 측정했다. 변환·컴파일·예열·영상 해석·NMS·색상 검사·HTTP는 제외했다. 위의 별도 HTTP 비교와 실행 환경 및 요청 간격이 달라 절대 시간을 직접 비교하기 어렵다.

- 기존 결과와의 일치는 위와 같은 IoU 0.95 기준이다. FP16·CPU+GPU에서도 대응 상자의 점수 차이는 최대 0.00144였다. 정답은 라벨과 같은 클래스, IoU 0.5 이상으로 따로 대조했다. 기존 결과에서 기둥 후보는 모든 장면에 있었지만 라벨과 일치한 것은 45/48장이었다.
- FP16·CPU+ANE에서 기존 상자와 달라진 6장 중 한 장은 기본 구도의 집게 후보가 사라졌다. 기존 점수는 0.662, 통과 기준은 0.65였다. 필터 전 점수를 기록하지 않아 누락 원인은 확인하지 못했다. 나머지 5장은 두 클래스가 모두 남아도 좌표 일치 기준을 충족하지 못했다. 집게 정답 검출은 47/48에서 46/48로 줄었다. 임계값은 그대로 두었다.
- 이미 개발에 사용한 구도와 라벨이다. 새 구도에서의 정확도, 장시간 처리량, 전력과 실제 제어 지연은 평가하지 않았다.

macOS 15 이상에서 위의 Python 3.12 테스트 환경에 변환 도구를 추가한다. 원본 모델 해시가 다르면 변환을 중단한다. 서버와 Docker는 이 패키지를 사용하지 않는다. 명령은 저장소 루트에서 실행하고 기존 결과와 겹치지 않는 출력 경로를 지정한다.

```sh
python -m pip install coremltools==9.0
python -m unittest services.vision.test_benchmark_coreml services.vision.test_api services.vision.test_compare
python -m services.vision.benchmark_coreml "$VISION_MODEL_DIR" /absolute/path/to/dataset .local/coreml.json
```

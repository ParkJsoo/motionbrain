# MotionBrain 단일 프레임 추론 API

외부 카메라의 저장 프레임에서 분홍 기둥과 집게를 검출한다. 기존 YOLO의 전처리·NMS와 OpenCV 색상 검사를 사용한다. 서버는 카메라, 모터, 학습기, 프레임 간 추적 상태에 접근하지 않는다. 결과는 관측 전용이며 항상 `controlEligible=false`다.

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
- 본문은 RGB 단일 PNG 또는 JPEG 원문이다. 회전 없는 1920×1080 원본 또는 기존 영역을 축소한 640×640 입력만 받는다. 최대 8 MiB, 본문 수신 제한 5초다. 프레임 ID는 영문자·숫자·밑줄·콜론·하이픈 1~120자로 지정한다.
- 원본은 좌상단 (420, 90)에서 우하단 (1380, 1050) 직전까지 잘라 640×640으로 축소한다. `boxes`는 점수 0.65 이상 후보이며 `xywh`는 **보낸 이미지**의 좌상단 기준 픽셀 좌표와 너비·높이다. `pillar`는 색상 검사 뒤 선택된 결과다. 누락·모호한 경우에는 null과 `pillarSource`를 확인한다. 집게 후보에는 시계열 검증을 적용하지 않는다.
- `sourceFrameId`, `detectionSourceFrameId`, `imageSha256`(전송 바이트), `modelSha256`을 요청 측 기록과 대조한다. `cropSha256`은 추론에 사용한 BGR 픽셀의 해시다. `timingMs`는 서버 내부 전처리·추론·후처리 시간이다. 통신 시간과 촬영 시점은 포함하지 않는다. 원본 시각과 관측 유효성은 호출 측에서 별도로 확인해야 한다.
- 잘못된 입력은 400·408·413·415·422, 점유 중에는 429, 모델 미준비·추론 실패는 503이다. 오류·시간 초과·식별자 불일치·오래된 관측에서는 관련 판단을 보류한다. 이전 검출을 재사용하거나 같은 프레임을 자동 재전송하지 않는다.

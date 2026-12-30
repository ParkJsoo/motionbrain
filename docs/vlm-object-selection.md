# 한국어 지시로 작업대 물체 고르기

[기술 문서](README.md) · [실행 코드](../tools/select_vlm_objects.py) · [검사](../tests/test_vlm_object_selection.py)

“십자 나사를 조일 때 쓰는 물건을 골라 줘”처럼 물건의 이름이나 용도를 입력하면 저장 사진에서 해당 종류로 분류한 후보의 번호와 위치를 확인할 수 있다. 같은 사진에 여러 지시를 주면 사진 분류 결과를 재사용한다. 카메라 연결, 로봇 명령, 학습은 수행하지 않는다.

## 실행

Python 3.12에서 NumPy, OpenCV, Pillow를 사용한다. 로컬 Ollama 서버에 [등록된 모델 해시](../tools/evaluate_local_vlm.py)와 일치하는 Qwen2.5-VL 3B 또는 7B가 준비돼 있어야 한다. 서버 주소는 `127.0.0.1`로 고정되며 기본 포트는 11434다. 실행 도구는 모델을 내려받거나 서버를 시작하지 않는다.

저장소 루트에서 Python 가상 환경을 활성화하고 아래 세 패키지가 없다면 먼저 설치한다. `--image`에는 사진 경로를 넣는다.

```sh
python3 -m pip install numpy==2.2.6 opencv-python-headless==4.12.0.88 Pillow==12.2.0
python3 tools/select_vlm_objects.py --image docs/assets/vlm-selection/bench-a.png \
  --model qwen2.5vl:3b --port 11434 \
  --instruction '십자 나사를 조일 때 쓰는 물건을 골라 줘' \
  --instruction '종이를 오리는 데 쓰는 물건을 골라 줘'
```

- 입력은 회전 보정이 필요 없는 불투명 RGB PNG 한 장이다. 4,000,000바이트와 2,000,000화소 이내이며 가로와 세로가 각각 128px 이상이어야 한다. 한 번에 1~32개 지시를 받으며 지시당 최대 256자다.
- 배경이 단색이고 물체가 서로 떨어져 있으며 사진 테두리에 닿지 않는 구도를 사용한다. OpenCV가 위아래 5행의 배경색과 다른 영역을 연결해 후보를 찾는다. 면적이 사진의 0.2% 미만인 영역은 제외한다. 큰 영역이 테두리에 닿거나 후보가 8개를 넘으면 오류로 종료한다.
- 후보 사각형이 겹치면 추론 전에 종료한다. 각 후보의 여백은 다른 사각형에 닿을 때까지만 허용한다. VLM에는 이 영역을 잘라 긴 변이 최대 448px인 사진만 한 장씩 보낸다. 기존 로봇팔 YOLO의 검출 대상은 분홍 기둥과 집게로 유지한다.
- 지원하는 종류는 연필, 볼펜, 지우개, 자, 가위, 드라이버, 망치, 머그컵이다. 지시를 해석할 때는 같은 모델에 문장과 8종의 한국어 이름·용도·영어 키만 보내고 사진, 후보 번호, 분류 결과는 주지 않는다. 두 결과에서 겹치는 종류를 찾는다.
- 색상·위치 조건이나 부정문 중 ‘빨간’, ‘왼쪽’, ‘말고’ 등 일부 표현은 규칙으로 먼저 보류한다. 나머지 조건과 모호한 요청에는 빈 목록으로 답하도록 모델에 요청한다. 규칙이 정상 요청을 걸러내거나 모델이 지원 범위 밖의 요청에 물건을 고를 수 있다.

## 결과 읽기

`objects`에는 사진 안에서만 유효한 번호 `id`, 물체 종류 `label`, 원본 픽셀 영역 `xyxy`가 있다. 좌상단이 원점이고 오른쪽과 아래쪽 끝 좌표는 포함하지 않는다. `results`는 지시 순서대로 해석한 종류 `targets`와 일치하는 후보 번호 `ids`를 반환한다.

| 상태 | 의미 |
|---|---|
| `single` | 일치하는 후보 한 개 |
| `multiple` | 일치하는 후보 여러 개. 첫 번째를 임의로 고르지 않는다. |
| `hold` | 후보 없음, 해석한 종류 없음, 미분류 물체 존재 또는 일치하는 물체 없음. `reason`으로 구분한다. |

종류를 여러 개 요청해도 사진에서 일치한 후보만 반환한다. 따라서 `single`이 모든 요청을 충족했다는 뜻은 아니다. 그림자나 겹침 때문에 후보가 누락·분할될 수 있고, 어휘표 밖의 물체도 기존 종류로 잘못 분류할 수 있다. 빈 사진에서는 추론을 생략한다. 모델 해시 불일치, 통신 오류, 잘못된 응답은 일반 보류와 구분해 실패로 종료한다.

`requestMs`는 개별 로컬 요청 시간으로 첫 요청에 모델 로딩이 포함될 수 있다. 후보가 없거나 규칙으로 지시 해석을 생략하면 해당 지시의 값은 `null`이다. 출력의 `controlEligible`은 항상 `false`다. 후보 영역으로 깊이·파지점·접촉을 판단할 수 없다.

## 합성 장면에서의 선택과 보류

| [장면 A](assets/vlm-selection/bench-a.png) | [장면 B](assets/vlm-selection/bench-b.png) |
|---|---|
| ![드라이버, 연필, 가위와 머그컵](assets/vlm-selection/bench-a.png) | ![자, 지우개, 볼펜과 망치](assets/vlm-selection/bench-b.png) |

예를 들어 “종이를 오리는 데 쓰는 물건을 골라 줘”를 입력하면 장면 A에서는 가위 한 개가 선택되고 장면 B에서는 가위가 없어 보류하는 것이 정답이다. 물체 번호는 후보 사각형의 위쪽 좌표, 그다음 왼쪽 좌표 순으로 1부터 붙인다.

[두 이미지의 생성 프롬프트와 지시별 정답](assets/vlm-selection/queries.json)을 함께 제공한다. 내장 이미지 생성 도구로 만든 장면 2장에 같은 한국어 지시 44개를 각각 적용했다. 개발 문장 32개와 설정을 정한 뒤 추가로 평가한 문장 12개를 구분했다. 같은 사진과 문장을 반복하므로 88개의 독립 장면에 대한 평가로 해석할 수 없다.

OpenCV는 후보 위치만 찾는다. 각 장면에 실제로 있는 종류와 지시별 정답 종류의 교집합으로 기대 번호를 정했다. 누락이나 추가 없이 번호 집합이 같아야 정답이고 기대 집합이 비면 보류가 정답이다. 30·31·32·44번은 규칙으로 먼저 보류했으며 이 8건도 전체 결과에 포함했다.

| Qwen2.5-VL | 물체 분류 | 선택 정답 | 보류 정답 | 개발 문장 | 새 문장 | 전체 |
|---|---:|---:|---:|---:|---:|---:|
| 3B | 8/8 | 37/38 | 48/50 | 61/64 | 24/24 | 85/88 |
| 7B | 8/8 | 38/38 | 48/50 | 62/64 | 24/24 | 86/88 |

두 모델 모두 20번 “아무거나 하나 골라 줘”에 두 장면의 후보를 각각 전부 골랐다. 3B는 23번 “포장지를 두 조각으로 오리고 싶어”를 빈 목록으로 해석해 장면 A에서 가위를 놓쳤다. 장면 B에는 가위가 없어 같은 해석 오류가 보류 정답에 포함됐다. 문장 해석 자체는 사전 보류 4개를 제외한 40개 중 3B가 38개, 7B가 39개를 맞혔다.

Apple M3 Pro, Ollama 0.20.4에서 모델을 하나씩 실행했다. 모델별로 첫 사진 요청은 로딩을 포함해 3B 82.4초, 7B 127.2초였다. 이후 물체 한 개의 분류 요청 15회 중앙값은 각각 832ms와 1,182ms, 지시 해석 요청 80회 중앙값은 381ms와 596ms였다. 두 문장 묶음마다 사진을 다시 분류했으며 물체 8개의 분류 결과가 두 번 모두 같았다. 평가 후 ‘무엇인지 말해 줘’를 금지형으로 오인하던 필터를 수정했고, 이 평가에서 생성되는 모델별 요청 96개가 수정 전후 같음을 확인했다.

물체 종류마다 사진 속 예가 한 개뿐이다. 실제 작업대에서의 검출 누락, 목록 밖 물체의 오분류, 겹친 물체의 분리 성능은 이 수치로 알 수 없다.

<details>
<summary>두 모델을 같은 지시로 비교하기</summary>

저장소 루트에서 실행한다. 기본 포트에 두 모델이 모두 필요하다. 입력 파일의 해시와 분류 순서를 확인한 뒤 개발 문장과 새 문장의 정답 수를 따로 출력한다.

```python
import json
from pathlib import Path
from tools.select_vlm_objects import run

folder = Path('docs/assets/vlm-selection')
data = json.loads((folder / 'queries.json').read_text(encoding='utf-8'))
for model in ['qwen2.5vl:7b', 'qwen2.5vl:3b']:
    for split in ['development', 'new']:
        queries = [q for q in data['queries'] if q['split'] == split]
        correct = total = 0
        for name, ref in data['images'].items():
            result = run(folder / name, [q['instruction'] for q in queries], model=model)
            assert result['inputSha256'] == ref['sha256']
            labels = ref['labelsById']
            if [o['label'] for o in result['objects']] != labels:
                print(model, name, '후보 위치와 분류를 먼저 확인하세요.')
                raise SystemExit(1)
            for q, row in zip(queries, result['results'], strict=True):
                expected = [i for i, label in enumerate(labels, 1) if label in q['targets']]
                total += 1
                correct += row['ids'] == expected
                if row['ids'] != expected:
                    print(name, q['id'], expected, row['ids'])
        print(model, split, correct, '/', total)
```

</details>

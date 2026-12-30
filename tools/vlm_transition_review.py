"""저장한 로봇 전후 영상의 변화만 대조한다. 제어 입력이나 고장 진단에 쓰지 않는다."""
from io import BytesIO

from PIL import Image, ImageDraw

from tools import evaluate_local_vlm as vlm


MODEL = 'qwen2.5vl:7b'
PROMPT = """Two columns show the same robot scene BEFORE (left) and AFTER (right), separated by a black line. The bottom row is a fixed side camera. If present, the top row looks down from the gripper. Compare the two columns, not the two cameras. Do not assume a successful action. Use only visible evidence.
tip: did the end of the black gripper move up or down in the side view? Use still for negligible vertical change.
pillar: compare the bottom of the pink pillar. Use rose, lowered, stayed, fell_over (upright to lying flat), stood_up (lying to upright), absent (missing in both), or unclear. Rotation into a horizontal position takes priority.
jaws: from the top row, did the black fingers close together, spread apart, or keep the same opening? If there is no top row answer unclear.
evidence: one short English sentence describing the observed change or failure, with no unseen causes or instructions. Return JSON."""
FIELDS = {
    'tip': ['up', 'down', 'still', 'unclear'],
    'pillar': ['rose', 'lowered', 'stayed', 'fell_over', 'stood_up', 'absent', 'unclear'],
    'jaws': ['closed', 'opened', 'same', 'unclear'],
}
TARGET_PROMPT = """The same robot is seen before (left column) and at the highest recorded position (right column). Top cameras look down, bottom row is a fixed side camera. There are cyan target ticks on both sides of the object in each side view. Did the bottom edge of the pink pillar move upward? At the right, is the bottom of the pillar as high as or higher than the cyan ticks? Compare the base, not the top or the gripper. Use only visual evidence and give one short sentence describing any shortfall. JSON only."""
TARGET_FIELDS = {key: ['yes', 'no', 'unclear'] for key in ('rose', 'reached')}
REVERSE = {
    'up': 'down', 'down': 'up', 'rose': 'lowered', 'lowered': 'rose',
    'closed': 'opened', 'opened': 'closed', 'fell_over': 'stood_up', 'stood_up': 'fell_over',
}


def schema(fields):
    properties = {k: {'type': 'string', 'enum': v} for k, v in fields.items()}
    properties['evidence'] = {'type': 'string'}
    return {'type': 'object', 'properties': properties, 'required': list(properties),
            'additionalProperties': False}


def panel(side, top=None, *, target_y=None):
    """같은 구도의 전후 RGB 사진 두 장씩을 시간순으로 넣는다. 시각 대응은 호출자가 확인한다.

    target_y는 480×640 들기 시험에서 외부 영상 상단 기준 목표 행이다.
    별도 표시가 없으면 전후 변화 판독용이다.
    """
    if len(side) != 2 or side[0].size != side[1].size:
        raise ValueError('expected two matching side views')
    w, h = side[0].size
    offset = 256 if top is not None else 0
    if w < 320 or h < 1 or (2*w + 16) * (h + offset) > 2_000_000 or any(im.mode != 'RGB' for im in side):
        raise ValueError('invalid side views')
    if top is not None and (len(top) != 2 or any(
            im.mode != 'RGB' or im.size != (320, 240) for im in top)):
        raise ValueError('expected two RGB gripper views')
    if target_y is not None and ((w, h) != (480, 640) or type(target_y) is not int
                                 or not 2 <= target_y < h - 2 or top is None):
        raise ValueError('invalid target layout')
    out = Image.new('RGB', (2*w + 16, h + offset))
    for i, im in enumerate(side):
        x = i * (w + 16)
        out.paste(im, (x, offset))
        if top is not None:
            out.paste(top[i], (x + (w - 320)//2, 0))
        if target_y is not None:
            y = offset + target_y
            for left, right in ((5, 172), (313, 474)):
                ImageDraw.Draw(out).rectangle((x + left, y - 2, x + right, y + 2), fill=(0, 255, 255))
    buf = BytesIO()
    out.save(buf, format='PNG')
    return buf.getvalue()


def validate(answer, fields):
    if (not isinstance(answer, dict) or answer.keys() != set(fields) | {'evidence'}
            or any(answer[k] not in options for k, options in fields.items())
            or not isinstance(answer['evidence'], str) or not answer['evidence'].strip()):
        raise ValueError('invalid transition response')


def review(port, side, top=None, *, target_y=None, model=MODEL):
    """로컬 모델에 한 번 묻는다. evidence는 검수 전 모델 원문이다."""
    raw = panel(side, top, target_y=target_y)
    question, fields = (PROMPT, FIELDS) if target_y is None else (TARGET_PROMPT, TARGET_FIELDS)
    vlm.check_model(port, model)
    answer, _, ms = vlm.structured_chat(port, raw, question, model=model,
                                        schema=schema(fields), timeout=120)
    vlm.check_model(port, model)
    validate(answer, fields)
    return answer, ms


def consistent_changes(forward, backward):
    """순서를 바꿔도 모순 없는 항목만 남긴다. 일관성이 정답을 보장하지는 않는다."""
    for answer in (forward, backward):
        validate(answer, FIELDS)
    changes = {}
    for key in FIELDS:
        value = forward[key]
        changes[key] = value if backward[key] == REVERSE.get(value, value) else 'unclear'
    return changes

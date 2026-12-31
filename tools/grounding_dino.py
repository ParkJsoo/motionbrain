"""Local-only Grounding DINO Tiny inference for saved tabletop photos."""
import hashlib
import math

from tools.select_vlm_objects import CLASSES

SCREEN_PROMPT = 'computer monitor. laptop. phone screen. television.'
CUP_SCREEN_PROMPT = SCREEN_PROMPT + ' mug.'
REVISION = 'a2bb814dd30d776dcf7e30523b00659f4f141c71'
WEIGHTS_SHA = '1a2412ef99bd74bcd3c2a246fa1e48581f8889a1300c9051974741314fc042f3'
CONFIG_FILES = ('added_tokens.json', 'config.json', 'preprocessor_config.json', 'special_tokens_map.json',
                'tokenizer.json', 'tokenizer_config.json', 'vocab.txt')
CONFIG_SHA = 'b5ac611fcb9c32102d2486b23975dd7888935c223d7992567cd5a9c77a4dbc8c'
PROMPT = '. '.join(CLASSES) + '.'
SETTINGS = {'dino': (.25, .25), 'dino_card': (.40, .30)}


def iou(a, b):
    def area(r):
        return (r[2] - r[0]) * (r[3] - r[1])
    w = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    return w * h / (area(a) + area(b) - w * h)


def reduce_boxes(result, size, *, suppress=True):
    """Clip to image, apply score-ordered NMS across phrases, then round outwards."""
    width, height = size
    rows = []
    for box, score_value, phrase in zip(result['boxes'], result['scores'], result['text_labels'], strict=True):
        x, y, r, b = map(float, box)
        value = float(score_value)
        if not all(map(math.isfinite, [x, y, r, b, value])) or not 0 <= value <= 1:
            raise ValueError('invalid detector output')
        coords = [max(0, x), max(0, y), min(width, r), min(height, b)]
        if coords[0] < coords[2] and coords[1] < coords[3]:
            label = phrase.strip().lower()
            rows.append(dict(xyxy=coords, label=label if label in CLASSES else None,
                             phrase=phrase, score=value))
    kept = []
    for obj in sorted(rows, key=lambda o: -o['score']):
        if not suppress or all(iou(obj['xyxy'], other['xyxy']) <= .45 for other in kept):
            kept.append(obj)
    for obj in kept:
        x, y, r, b = obj['xyxy']
        obj['xyxy'] = [math.floor(x), math.floor(y), math.ceil(r), math.ceil(b)]
    return kept


def verify_dino(folder):
    h = hashlib.sha256()
    for filename in CONFIG_FILES:
        h.update(hashlib.sha256((folder / filename).read_bytes()).digest())
    if h.hexdigest() != CONFIG_SHA:
        raise ValueError('unexpected Grounding DINO Tiny configuration')
    with (folder / 'model.safetensors').open('rb') as f:
        if hashlib.file_digest(f, 'sha256').hexdigest() != WEIGHTS_SHA:
            raise ValueError('unexpected Grounding DINO Tiny weights')


def load_components(folder):
    verify_dino(folder)
    import torch
    from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor
    torch.set_num_threads(2)
    processor = AutoProcessor.from_pretrained(folder, local_files_only=True, use_fast=False)
    model = AutoModelForZeroShotObjectDetection.from_pretrained(
        folder, local_files_only=True, use_safetensors=True, trust_remote_code=False).eval()

    return processor, model


def load_dino(folder):
    import torch
    processor, model = load_components(folder)

    @torch.inference_mode()
    def detect(image, *, screens=False, cup_check=False):
        prompt = CUP_SCREEN_PROMPT if cup_check else SCREEN_PROMPT if screens else PROMPT
        inputs = processor(images=image, text=prompt, return_tensors='pt')
        output = model(**inputs)
        if screens or cup_check:
            # Keep every screen mask, including ones a higher-scoring box would suppress.
            row, = processor.post_process_grounded_object_detection(
                output, inputs.input_ids, threshold=.40, text_threshold=.30,
                target_sizes=[(image.height, image.width)])
            boxes = reduce_boxes(row, image.size, suppress=False)
            return boxes if cup_check else [o['xyxy'] for o in boxes]
        results = {}
        for key, (box, text) in SETTINGS.items():
            row, = processor.post_process_grounded_object_detection(
                output, inputs.input_ids, threshold=box, text_threshold=text,
                target_sizes=[(image.height, image.width)])
            results[key] = reduce_boxes(row, image.size)
        return results

    return detect
